//! Exact carriers for Bezier split parameters.
//!
//! Bezier arrangements eventually need split points whose parameters are not
//! represented by the scalar `Real` API yet. This module gives those parameters
//! a first-class exact carrier instead of forcing an approximate collapse: an
//! exact parameter is either a represented [`Real`] or an algebraic root
//! described by a power-basis polynomial and an isolating interval. Public
//! segment parameters remain in `[0, 1]`; retained corner-extension work may
//! carry a finite root on either incident exterior ray without demoting it.
//! That is the representation boundary the exactness model prescribes for exact geometric
//! computation: construct exact objects first, then branch only through exact
//! predicates or explicit uncertainty.
//!
//! The root-count validation below uses Sturm sequences. Hypercurve stores the
//! validated interval with the
//! parameter so later Bezier boolean and offset APIs can carry a certificate
//! rather than re-solving the root from scratch.
//! Linear defining polynomials are additionally recoverable as represented
//! [`Real`] values when the exact quotient is certified to be the singleton
//! root. That is the first narrow "true algebraic root materialization" bridge:
//! it keeps the exactness model's construction/decision separation, but it avoids retaining an
//! algebraic wrapper when the exact root already lives in the scalar tower.

use std::cmp::Ordering;
use std::ops::Neg;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering as AtomicOrdering};
use std::sync::{Mutex, OnceLock};

use hyperreal::{CertifiedRealSign, Rational as HyperRational, Real, RealSign};
use hypersolve::{
    AlgebraicRootComparisonStatus, AlgebraicRootRefinementComparisonConfig,
    AlgebraicRootRepresentation, UnivariateSturmPoint as SturmPointEvidence,
    UnivariateSturmSequence, compare_algebraic_root_representations_by_difference,
    compose_univariate_polynomial_linear_fractional,
    greatest_common_divisor_univariate_polynomials_exact,
};
use num::{BigInt, BigRational, BigUint, Integer, One, ToPrimitive, Zero};

use crate::classify::{
    classified_real_sign, compare_reals, in_closed_unit_interval, is_zero, real_sign,
};
use crate::{Classification, CurveContext, CurveError, CurveResult, UncertaintyReason};
use hypersolve::exact_factor::polynomial_restrict_to_interval;
use hypersolve::exact_factor::quadratic_bernstein_to_power;
use hypersolve::exact_factor::write_linear_quotient;
use hypersolve::represented_root::scalar_in_open_interval;
use hypersolve::work_budget::{self, WorkKind};

mod represented_roots;
use represented_roots::exact_low_degree_root_candidates;
pub(crate) use represented_roots::selected_quadratic_scalar;

/// Remove one certified linear factor from an ascending polynomial.
/// The caller retains the root or contact evidence. A constant has no
/// factor to remove. Reserve the complete quotient before doing arithmetic
/// and poll for cancelled work before publishing it. This reservation
/// covers the coefficient slots, excluding scalar internals.
pub(crate) fn deflate_at_root(coefficients: &[Real], root: &Real) -> Classification<Vec<Real>> {
    crate::policy::classify_with_work(|| {
        if coefficients.len() < 2 {
            return Classification::Uncertain(UncertaintyReason::Boundary);
        }
        let degree = coefficients.len() - 1;
        let mut quotient = decided!(crate::storage::workspace(degree));
        decided!(crate::policy::decided_after_work(()));
        quotient.resize(degree, Real::zero());
        write_linear_quotient(coefficients, root, &mut quotient)
            .expect("one quotient slot per nonconstant coefficient");
        Classification::Decided(quotient)
    })
}

/// Power-basis polynomial used to define an algebraic Bezier parameter.
///
/// Coefficients are stored from low to high degree, so `coefficients()[0]` is
/// the constant term. Public constructors remove trailing coefficients
/// proved zero under the active policy. Empty input and an identically
/// zero polynomial are invalid. An unresolved leading coefficient blocks
/// construction because the degree would be ambiguous.
#[derive(Clone, Debug, PartialEq)]
pub struct BezierParameterPolynomial {
    /// Normalized ascending powers ending with a nonzero coefficient.
    coefficients: Vec<Real>,
}

/// Operation counts for certified root isolation in the Bezier unit interval.
///
/// These counters expose algorithmic work without introducing timing or a
/// primitive-float observation boundary.
#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct BezierRootIsolationTrace2 {
    /// Sturm chains built during this isolation query.
    sturm_sequence_builds: usize,
    /// Certified root-count queries over subintervals.
    interval_root_counts: usize,
    /// Interval splits made by the isolator.
    bisections: usize,
    /// Refinements spent checking whether a root has a rational representative.
    rational_reconstruction_refinements: usize,
    /// Deepest unit-interval subdivision visited by the isolator.
    maximum_depth: usize,
}

/// Certified unit-interval roots together with their isolation trace.
#[derive(Clone, Debug, PartialEq)]
pub struct BezierRootIsolationResult2 {
    /// Distinct roots in increasing order, including admitted endpoints.
    roots: Vec<BezierParameter2>,
    /// Work counters for this isolation, independent of wall-clock timing.
    trace: BezierRootIsolationTrace2,
}

/// Closed isolating interval for a Bezier parameter root.
///
/// Construction certifies `start <= end` for arbitrary finite exact bounds.
/// The owning curve operation separately validates its parameter domain.
/// `BezierAlgebraicParameter2`
/// additionally requires the defining polynomial to have no endpoint root and
/// exactly one distinct root in this interval under Sturm validation.
#[derive(Clone, Debug, PartialEq)]
pub struct BezierParameterInterval {
    /// Inclusive lower bound in the owning parameter chart.
    start: Real,
    /// Inclusive upper bound, equal to the lower bound for a singleton.
    end: Real,
}

/// Algebraic Bezier parameter represented by a polynomial and isolating interval.
///
/// This is the minimum certificate needed by native Bezier boolean/offset
/// materialization: consumers can retain the exact defining equation, carry
/// the bracket through API boundaries, and ask for ordering only when interval
/// separation proves it. The `root_count` is stored explicitly so downstream
/// code can assert that the object was validated as a singleton isolator.
#[derive(Clone, Debug)]
pub struct BezierAlgebraicParameter2 {
    /// Shared definition, isolator and evidence for this selected real root.
    data: Arc<BezierAlgebraicParameterData>,
}

#[derive(Debug)]
/// Immutable view of one root selection. Refinement can replace the
/// interval while retaining the same witnesses and source chart.
struct BezierAlgebraicParameterData {
    /// Power polynomial whose real root is selected by the interval.
    polynomial: BezierParameterPolynomial,
    /// Current isolating bounds, possibly tighter than another handle’s.
    interval: BezierParameterInterval,
    /// Certified number of distinct selected roots, one for a singleton.
    root_count: usize,
    /// Scalar witnesses, isolation evidence and projected images shared across refinements.
    shared: Arc<BezierAlgebraicParameterSharedData>,
    /// Composed source map for a projective image, absent for an original selection.
    projective_source: Option<Arc<BezierAlgebraicParameterProjectiveSource>>,
}

/// A composed chart over one original selected root. Refinement shares this
/// evidence; further chart changes compose four coefficients, never a history
/// of transformed roots.
#[derive(Debug)]
struct BezierAlgebraicParameterProjectiveSource {
    /// Original selected root before the sequence of chart changes.
    root: BezierAlgebraicParameter2,
    /// Constant and linear coefficients above the fraction bar.
    numerator: [Real; 2],
    /// Constant and linear coefficients of the denominator, which must be nonzero at the selection.
    denominator: [Real; 2],
}

/// Divide both rows by the first stored nonzero rational scale, searching
/// the denominator first. Leave the chart untouched if no such scale is
/// available. This limits common factors without changing the pole set.
pub(crate) fn normalized_projective_chart(
    mut numerator: [Real; 2],
    mut denominator: [Real; 2],
) -> ([Real; 2], [Real; 2]) {
    // Remove a known rational common scale without requiring rational
    // coefficients. Repeated inverse charts must not accumulate powers of
    // their determinant in otherwise unchanged homogeneous coordinates.
    let scale = denominator.iter().chain(&numerator).find(|coefficient| {
        coefficient
            .exact_rational_ref()
            .is_some_and(|value| value != &hyperreal::Rational::zero())
    });
    if let Some(scale) = scale.cloned().filter(|scale| scale != &Real::one()) {
        for coefficient in numerator.iter_mut().chain(&mut denominator) {
            *coefficient = (&*coefficient / &scale)
                .expect("a known nonzero rational chart scale is invertible");
        }
    }
    (numerator, denominator)
}

#[derive(Debug, Default)]
/// Evidence reusable by handles selecting the same algebraic value.
/// A projective change of value starts a fresh set of caches.
struct BezierAlgebraicParameterSharedData {
    /// A certified exact scalar for this selection, including a witness learned after reconstruction.
    represented_exact_point: OnceLock<Real>,
    /// A completed optional reconstruction found no scalar. An undecided
    /// attempt leaves this flag clear and a later witness takes precedence.
    point_reconstruction_exhausted: AtomicBool,
    /// Sturm chain shared when interval refinement needs root counts.
    sturm_sequence: OnceLock<Arc<UnivariateSturmSequence>>,
    /// A multiplicity certificate when available. A singleton can still be a multiple root.
    simple_root: OnceLock<bool>,
    /// Projected point and derivative prefixes keyed by curve and representation.
    rational_images: Mutex<Vec<RetainedRationalBezierAlgebraicImages>>,
}

#[derive(Debug)]
/// Completed coordinate projections for one curve at this selection.
/// Retained expressions would refer back to the parameter and form a cycle.
struct RetainedRationalBezierAlgebraicImages {
    /// Curve whose local parameter is interpreted by the enclosing selection.
    curve: RetainedRationalBezierAlgebraicImageCurve,
    /// Projected point when known. A derivative request need not compute it.
    point: Option<crate::RationalBezierAlgebraicPointImage2>,
    /// Longest stored sequence starting at order one. Shorter requests copy a prefix.
    derivatives: Box<[crate::RationalBezierAlgebraicTangentImage2]>,
}

#[derive(Debug)]
/// Separate conic and general rational cache keys, even for equal images.
enum RetainedRationalBezierAlgebraicImageCurve {
    /// General homogeneous control net in the evaluation chart.
    Rational(
        /// Source span used for general rational projection.
        crate::RationalBezier2,
    ),
    /// Specialized weighted quadratic in the evaluation chart.
    RationalQuadratic(
        /// Conic whose specialized projection supplied the images.
        crate::RationalQuadraticBezier2,
    ),
}

impl PartialEq for BezierAlgebraicParameter2 {
    /// Compare shared definitions or the polynomial, bracket and root count.
    /// Different brackets can still select the same scalar value.
    fn eq(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.data, &other.data)
            || (self.data.polynomial == other.data.polynomial
                && self.data.interval == other.data.interval
                && self.data.root_count == other.data.root_count)
    }
}

/// Exact Bezier parameter carrier.
///
/// Operations validate this value against their source domain; the carrier
/// itself does not impose the authored unit interval.
///
/// Equality compares matching variants by representation. An isolated
/// root and its directly represented scalar remain unequal even after a
/// clone learns that scalar. Use [`Self::cmp_by_refinement`] to compare
/// parameter values and propagate any unresolved ordering.
#[allow(clippy::large_enum_variant)]
#[derive(Clone, Debug, PartialEq)]
pub enum BezierParameter2 {
    /// A parameter represented directly by `Real`.
    Exact(
        /// Directly represented parameter, including nonrational real expressions.
        Real,
    ),
    /// A parameter represented as one isolated algebraic root.
    Algebraic(
        /// Defining polynomial and the interval selecting one of its real roots.
        BezierAlgebraicParameter2,
    ),
}

/// Incremental exact isolator refinement for increasing proof budgets.
///
/// Each target is interpreted relative to the original parameter. Reusing the
/// preceding bracket avoids replaying already-certified bisections when a
/// caller progressively asks for 2, 4, then 8 refinement steps. A smaller
/// later request reuses the available bracket without doing more work.
pub(crate) struct BezierParameterRefinement2<'a> {
    /// Most recent certified representation of the original parameter.
    parameter: BezierParameter2,
    /// Last requested target that yielded a scalar view or changed the bracket.
    completed_steps: usize,
    /// Predicate context shared by all attempts on this bracket.
    policy: &'a CurveContext,
}

/// Oriented positive-length range of exact Bezier source parameters.
///
/// Endpoints retain their exact representation, including isolated algebraic
/// roots. A descending range records reversed traversal; callers do not need
/// to demote algebraic split boundaries merely to express orientation.
///
/// Equality compares both parameter representations in traversal order.
/// To match a [`crate::ParamRange`], both endpoints must be directly represented
/// as [`BezierParameter2::Exact`]. Learning a scalar through a clone of a
/// selected root leaves equality unchanged. Use [`Self::scalar_endpoints`]
/// to inspect stored witnesses or [`BezierParameter2::cmp_by_refinement`]
/// on each pair of endpoints to compare values in a shared chart.
#[derive(Clone, Debug, PartialEq)]
pub struct BezierParameterRange2 {
    /// First parameter in traversal order, possibly the larger endpoint.
    start: BezierParameter2,
    /// Last parameter in traversal order, distinct from the start.
    end: BezierParameter2,
}

/// Direction of an affine parameter ray incident to one finite anchor.
///
/// Roots returned for either direction are ordered away from the anchor. This
/// is the order corner editing consumes and avoids a second algebraic sort for
/// the decreasing ray.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BezierParameterRayDirection2 {
    /// Parameters strictly below the anchor.
    Decreasing,
    /// Parameters strictly above the anchor.
    Increasing,
}

/// One open parameter ray, optionally stopped at an exact excluded boundary.
/// This borrowed domain view retains the caller's barrier/root authority.
#[derive(Clone, Copy, Debug)]
pub(crate) struct BezierParameterRay2<'a> {
    /// Finite parameter from which the open extension departs.
    pub(crate) anchor: &'a Real,
    /// Increasing or decreasing source parameters measured from the anchor.
    pub(crate) direction: BezierParameterRayDirection2,
    /// First excluded endpoint in that direction, or no finite stop.
    pub(crate) barrier: Option<&'a BezierParameter2>,
}

impl BezierParameterRay2<'_> {
    /// The open extension is empty when its excluded barrier is at or behind
    /// the anchor. Compare exact values, retaining an algebraic barrier's
    /// root authority rather than constructing a compact zero-length range.
    pub(crate) fn is_empty(&self, policy: &CurveContext) -> CurveResult<Classification<bool>> {
        let Some(barrier) = self.barrier else {
            return Ok(Classification::Decided(false));
        };
        let strict = policy.strict_counterpart();
        Ok(barrier
            .cmp_by_refinement_with_policy(&BezierParameter2::Exact(self.anchor.clone()), &strict)?
            .map(|order| match self.direction {
                BezierParameterRayDirection2::Increasing => !order.is_gt(),
                BezierParameterRayDirection2::Decreasing => !order.is_lt(),
            }))
    }
}

impl BezierParameterPolynomial {
    /// Constructs a nonzero power-basis polynomial.
    pub fn try_new_power_basis(coefficients: Vec<Real>) -> crate::ExactCurveResult<Self> {
        Self::try_new_power_basis_with_policy(coefficients, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Construction,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided(crate::CurveOperation2::Construction, value)
            })
    }

    /// [`Self::try_new_power_basis`] under an explicit predicate policy.
    pub(crate) fn try_new_power_basis_with_policy(
        coefficients: Vec<Real>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        match Self::power_basis_or_zero(coefficients, policy)? {
            Classification::Decided(Some(polynomial)) => Ok(Classification::Decided(polynomial)),
            Classification::Decided(None) => Err(CurveError::InvalidBezierPolynomial),
            Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
        }
    }

    /// Normalize a nonempty power sequence for incidence. A decided `None`
    /// means every coefficient vanishes under `policy`. Missing input remains
    /// invalid and an undecided leading coefficient keeps its blocker.
    pub(crate) fn power_basis_or_zero(
        coefficients: Vec<Real>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<Self>>> {
        if coefficients.is_empty() {
            return Err(CurveError::InvalidBezierPolynomial);
        }
        Ok(normalize_coefficients(coefficients, policy)?
            .map(|normalized| normalized.map(|coefficients| Self { coefficients })))
    }

    /// Constructs a nonzero polynomial from Bernstein-basis coefficients.
    pub fn try_new_bernstein_basis(coefficients: Vec<Real>) -> crate::ExactCurveResult<Self> {
        Self::try_new_bernstein_basis_with_policy(coefficients, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Construction,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided(crate::CurveOperation2::Construction, value)
            })
    }

    /// [`Self::try_new_bernstein_basis`] under an explicit predicate policy.
    pub(crate) fn try_new_bernstein_basis_with_policy(
        coefficients: Vec<Real>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        let coefficients = bernstein_to_power_coefficients(coefficients)?;
        Self::try_new_power_basis_with_policy(coefficients, policy)
    }

    /// Returns coefficients in low-to-high power-basis order.
    pub fn coefficients(&self) -> &[Real] {
        &self.coefficients
    }

    /// Copy an already normalized polynomial for a new root certificate.
    /// Keep the exact coefficients and their order without another sign
    /// decision. Refused storage or work leaves the source available.
    pub(crate) fn copy_for_root(&self) -> Classification<Self> {
        crate::policy::classify_with_work(|| {
            crate::storage::copy(&self.coefficients).map(|coefficients| Self { coefficients })
        })
    }

    /// Returns the certified degree.
    pub fn degree(&self) -> usize {
        self.coefficients.len() - 1
    }

    /// Evaluates the polynomial through the shared exact-real kernel.
    pub fn evaluate(&self, parameter: &Real) -> Real {
        Real::eval_poly(&self.coefficients, parameter)
    }

    /// Returns the rational root of this square-free rational polynomial in
    /// an isolating interval of one simple root, if that root is rational.
    ///
    /// The polynomial changes sign across the interval, so exact bisection
    /// narrows it below the rational-root denominator bound's separation
    /// without a Sturm sequence; continued fractions then name the only
    /// possible rational candidate.
    pub(crate) fn square_free_rational_root_in_interval(
        &self,
        interval: &BezierParameterInterval,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<Real>>> {
        let Some(denominator_bound) = rational_root_denominator_bound(self) else {
            return Ok(Classification::Decided(None));
        };
        let (Some(mut start), Some(mut end)) = (
            real_as_big_rational(interval.start()),
            real_as_big_rational(interval.end()),
        ) else {
            return Ok(Classification::Decided(None));
        };
        let sign_at = |value: &BigRational| -> CurveResult<Option<RealSign>> {
            Ok(real_sign(
                &self.evaluate(&real_from_big_rational(value)?),
                policy,
            ))
        };
        let Some(start_sign) = sign_at(&start)? else {
            return Ok(Classification::Uncertain(UncertaintyReason::RealSign));
        };
        let two = BigInt::from(2_u8);
        let bound = BigInt::from(denominator_bound);
        let target_width = BigRational::new(BigInt::one(), &two * &bound * &bound);
        while &end - &start >= target_width {
            let midpoint = (&start + &end) / &two;
            match sign_at(&midpoint)? {
                Some(RealSign::Zero) => {
                    return Ok(Classification::Decided(Some(real_from_big_rational(
                        &midpoint,
                    )?)));
                }
                Some(sign) if sign == start_sign => start = midpoint,
                Some(_) => end = midpoint,
                None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
            }
        }
        let narrowed = decided!(
            BezierParameterInterval::try_new_with_policy(
                real_from_big_rational(&start)?,
                real_from_big_rational(&end)?,
                policy,
            )?,
            Ok
        );
        reconstruct_rational_root(self, &narrowed, (&start + &end) / &two, &bound, policy)
    }

    /// Removes every factor at the supplied exact values. Callers retaining a
    /// selected root must certify that these values are excluded from it.
    /// Synthetic division preserves the certified nonzero leading coefficient.
    pub(crate) fn without_roots_at(
        mut self,
        excluded: &[&Real],
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        let strict = policy.strict_counterpart();
        for root in excluded {
            loop {
                match real_sign(&self.evaluate(root), &strict) {
                    Some(RealSign::Zero) if self.degree() > 0 => {
                        self.coefficients = decided!(deflate_at_root(&self.coefficients, root), Ok);
                    }
                    Some(RealSign::Positive | RealSign::Negative) => break,
                    Some(RealSign::Zero) => {
                        return Err(CurveError::InvalidBezierAlgebraicParameter);
                    }
                    None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
                }
            }
        }
        Ok(Classification::Decided(self))
    }

    /// Reduces a power-basis expression modulo this defining polynomial.
    ///
    /// At any root of `self`, the returned remainder has exactly the same
    /// value as the input expression. Algebraic image construction uses this
    /// to avoid rebuilding values already implied by retained root evidence.
    /// A zero remainder needs one slot for its canonical zero coefficient.
    /// Denied work or storage blocks reduction before returning a polynomial.
    pub(crate) fn reduce_power_basis(
        &self,
        coefficients: Vec<Real>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<Real>>> {
        crate::policy::classify_result_with_work(|| {
            match polynomial_remainder(coefficients, &self.coefficients, policy)? {
                Classification::Decided(Some(remainder)) => Ok(Classification::Decided(remainder)),
                Classification::Decided(None) => Ok(crate::storage::singleton(Real::zero())),
                Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
            }
        })
    }

    /// Counts distinct roots in `interval` using a Sturm sequence.
    ///
    /// Either endpoint being a root yields [`CurveError::InvalidBezierAlgebraicParameter`].
    /// Use [`BezierParameter2::Exact`] for a known endpoint split. To select that
    /// root algebraically, supply a bracket that straddles it and excludes every
    /// other root. Curve consumers check the selected parameter's source domain.
    /// Denied work blocks the count even when a Sturm chain is available.
    pub fn root_count_in_interval(
        &self,
        interval: &BezierParameterInterval,
    ) -> crate::ExactCurveResult<usize> {
        self.root_count_in_interval_with_policy(interval, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Classification,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided(crate::CurveOperation2::Classification, value)
            })
    }

    /// [`Self::root_count_in_interval`] under an explicit predicate policy.
    pub(crate) fn root_count_in_interval_with_policy(
        &self,
        interval: &BezierParameterInterval,
        policy: &CurveContext,
    ) -> CurveResult<Classification<usize>> {
        let sequence = decided!(sturm_sequence(&self.coefficients, policy)?, Ok);
        self.root_count_in_interval_with_sequence(interval, &sequence, policy)
    }

    /// Prove that a closed isolator contains no root, including at either bound.
    /// A root at a bound can obstruct a regular bridge even when the selected
    /// parameter inside the isolator is regular.
    pub(crate) fn is_rootless_on_closed_interval(
        &self,
        interval: &BezierParameterInterval,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        Ok(self
            .root_count_off_endpoints(interval, policy)?
            .map(|count| count == Some(0)))
    }

    /// Count interior roots only when both bounds are nonroots. A root
    /// at either bound gives a decided `None`, so a trial bracket can be
    /// tightened without accepting it as a valid isolator. A failed sign
    /// or denied Sturm evaluation remains uncertain.
    fn root_count_off_endpoints(
        &self,
        interval: &BezierParameterInterval,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<usize>>> {
        let sequence = decided!(sturm_sequence(&self.coefficients, policy)?, Ok);
        let variations = |bound| sturm_point_evidence(&sequence, bound, policy);
        let SturmPointEvidence::NonRoot(start) = decided!(variations(interval.start())?, Ok) else {
            return Ok(Classification::Decided(None));
        };
        let SturmPointEvidence::NonRoot(end) = decided!(variations(interval.end())?, Ok) else {
            return Ok(Classification::Decided(None));
        };
        let count = start
            .checked_sub(end)
            .ok_or(CurveError::InvalidBezierAlgebraicParameter)?;
        Ok(Classification::Decided(Some(count)))
    }

    /// Subtracts the end variation count from the start count using the supplied
    /// sequence for this polynomial. Either endpoint being a root invalidates the
    /// bracket. An undecided endpoint sign propagates its uncertainty.
    fn root_count_in_interval_with_sequence(
        &self,
        interval: &BezierParameterInterval,
        sequence: &UnivariateSturmSequence,
        policy: &CurveContext,
    ) -> CurveResult<Classification<usize>> {
        let start_variations = sign_variations_at(sequence, interval.start(), policy)?;
        let end_variations = sign_variations_at(sequence, interval.end(), policy)?;
        match (start_variations, end_variations) {
            (Classification::Decided(start), Classification::Decided(end)) => {
                Ok(Classification::Decided(
                    start
                        .checked_sub(end)
                        .ok_or(CurveError::InvalidBezierAlgebraicParameter)?,
                ))
            }
            (Classification::Uncertain(reason), _) | (_, Classification::Uncertain(reason)) => {
                Ok(Classification::Uncertain(reason))
            }
        }
    }

    /// Return the nonconstant monic common divisor of greatest degree.
    /// Coprime inputs give `Ok(None)`. An unresolved strict proof, a
    /// refused coefficient row or denied work blocks the construction.
    pub fn greatest_common_divisor(&self, other: &Self) -> crate::ExactCurveResult<Option<Self>> {
        self.greatest_common_divisor_with_policy(other, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Construction,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided(crate::CurveOperation2::Construction, value)
            })
    }

    /// [`Self::greatest_common_divisor`] under an explicit predicate policy.
    pub(crate) fn greatest_common_divisor_with_policy(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<Self>>> {
        let proof = policy.strict_predicate_pass(|| {
            greatest_common_divisor_univariate_polynomials_exact(
                &self.coefficients,
                &other.coefficients,
            )
        });
        let coefficients = match proof {
            Ok(Some(row)) => row,
            Ok(None) => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
            Err(error) => return Ok(Classification::Uncertain(error.reason())),
        };
        Ok(Classification::Decided(
            (coefficients.len() > 1).then_some(Self { coefficients }),
        ))
    }

    /// Isolates every distinct root in `[0, 1]` as an exact parameter carrier.
    pub fn isolate_unit_interval_roots(&self) -> crate::ExactCurveResult<Vec<BezierParameter2>> {
        self.isolate_unit_interval_roots_with_policy(&crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Construction,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided(crate::CurveOperation2::Construction, value)
            })
    }

    /// [`Self::isolate_unit_interval_roots`] under an explicit predicate policy.
    pub(crate) fn isolate_unit_interval_roots_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<BezierParameter2>>> {
        Ok(self
            .isolate_unit_interval_roots_with_trace_with_policy(policy)?
            .map(BezierRootIsolationResult2::into_roots))
    }

    /// Isolates every distinct root in one finite represented interval.
    ///
    /// Retains the original polynomial and evaluates its exact boundaries.
    /// Nonrational coefficients first use the shared division-free Bernstein
    /// proof; unresolved cases keep Sturm replay. Rational inputs avoid an
    /// affine composition that could inflate large endpoint coefficients.
    pub(crate) fn isolate_interval_roots(
        &self,
        lower: &Real,
        upper: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<BezierParameter2>>> {
        match compare_reals(lower, upper, policy) {
            Some(Ordering::Less) => {}
            Some(Ordering::Equal | Ordering::Greater) => {
                return Err(CurveError::InvalidBezierRange);
            }
            None => return Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
        }
        Ok(isolate_roots_in_interval(
            decided!(crate::storage::copy(&self.coefficients), Ok),
            lower,
            upper,
            false,
            BezierRootIsolationTrace2::default(),
            policy,
        )?
        .map(BezierRootIsolationResult2::into_roots))
    }

    /// Isolates an exactly square-free rational polynomial on `[0, 1]` with
    /// Bernstein--Descartes subdivision before falling back to Sturm replay.
    ///
    /// Callers own the square-free certificate. One Bernstein sign variation
    /// then certifies one simple root, so recursive exact subdivision has no
    /// historical degree cap. A root on a dyadic split or an undecided sign
    /// uses the general complete isolator instead.
    pub(crate) fn isolate_square_free_unit_interval_roots(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<BezierParameter2>>> {
        let mut trace = BezierRootIsolationTrace2::default();
        if let Some(roots) =
            exact_rational_square_free_bernstein_unit_roots(self, policy, &mut trace)?
        {
            return ordered_root_isolation_result(roots, trace, policy)
                .map(|result| result.map(BezierRootIsolationResult2::into_roots));
        }
        self.isolate_unit_interval_roots_with_policy(policy)
    }

    /// Isolates every distinct root in `[0, 1]` and reports isolation work.
    /// A policy-qualified midpoint is a represented parameter under the
    /// enclosing observation. Its scalar alone cannot certify incidence.
    /// Refusal of the input copy or a deflation buffer blocks isolation
    /// with `StorageUnavailable`, even after earlier roots were found.
    pub fn isolate_unit_interval_roots_with_trace(
        &self,
    ) -> crate::ExactCurveResult<BezierRootIsolationResult2> {
        self.isolate_unit_interval_roots_with_trace_with_policy(&crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Construction,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided(crate::CurveOperation2::Construction, value)
            })
    }

    /// [`Self::isolate_unit_interval_roots_with_trace`] under an explicit predicate policy.
    pub(crate) fn isolate_unit_interval_roots_with_trace_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierRootIsolationResult2>> {
        crate::policy::classify_result_with_work(|| {
            isolate_unit_roots(
                decided!(crate::storage::copy(&self.coefficients), Ok),
                policy,
            )
        })
    }

    /// Isolates every root on one open ray incident to `anchor`.
    ///
    /// The compact chart `u in (0, 1)` uses
    /// `t = anchor +/- u/(1-u)`. Hypersolve performs the exact homogeneous
    /// polynomial composition, the established unit-interval isolator owns all
    /// root finding, and the results run from nearest to farthest. Isolated
    /// roots retain the source polynomial. A directly represented nonrational
    /// value also retains it when a strict singleton bracket can be recovered.
    /// Otherwise the represented scalar is returned, as for rational values.
    /// A denied work scope blocks the whole list, including an empty result.
    /// Refusal to copy an isolated root's defining polynomial also blocks
    /// the list. A represented scalar cannot replace that lost evidence.
    pub fn isolate_incident_ray_roots(
        &self,
        anchor: &Real,
        direction: BezierParameterRayDirection2,
    ) -> crate::ExactCurveResult<Vec<BezierParameter2>> {
        self.isolate_incident_ray_roots_with_policy(
            anchor,
            direction,
            &crate::policy::principal_context(),
        )
        .map_err(|cause| {
            crate::ExactCurveError::invalid_unattributed(
                crate::CurveOperation2::Construction,
                cause,
            )
        })
        .and_then(|value| {
            crate::ExactCurveError::decided(crate::CurveOperation2::Construction, value)
        })
    }

    /// [`Self::isolate_incident_ray_roots`] under an explicit predicate policy.
    pub(crate) fn isolate_incident_ray_roots_with_policy(
        &self,
        anchor: &Real,
        direction: BezierParameterRayDirection2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<BezierParameter2>>> {
        self.isolate_incident_ray_roots_impl(anchor, direction, false, policy)
    }

    /// Isolates an incident-ray chart of a caller-certified square-free
    /// polynomial. An invertible linear-fractional substitution preserves
    /// root multiplicity on the open chart, so the transformed polynomial can
    /// retain the same square-free Bernstein certificate.
    pub(crate) fn isolate_square_free_incident_ray_roots(
        &self,
        anchor: &Real,
        direction: BezierParameterRayDirection2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<BezierParameter2>>> {
        self.isolate_incident_ray_roots_impl(anchor, direction, true, policy)
    }

    /// Compact a ray as `anchor ± u/(1−u)` and isolate the transformed roots.
    /// Keep only `0 < u < 1`, in increasing distance from the anchor. Reuse
    /// a square-free certificate only when the caller supplies one.
    fn isolate_incident_ray_roots_impl(
        &self,
        anchor: &Real,
        direction: BezierParameterRayDirection2,
        square_free: bool,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<BezierParameter2>>> {
        decided!(crate::policy::decided_after_work(()), Ok);
        let signed_unit = match direction {
            BezierParameterRayDirection2::Decreasing => -Real::one(),
            BezierParameterRayDirection2::Increasing => Real::one(),
        };
        let numerator_scale = &signed_unit - anchor;
        let transformed = match compose_univariate_polynomial_linear_fractional(
            &self.coefficients,
            &numerator_scale,
            anchor,
            &-Real::one(),
            &Real::one(),
            policy.predicate_policy(),
        ) {
            Some(transformed) => transformed,
            None => {
                return Ok(crate::policy::classification_after_work(
                    Classification::Uncertain(UncertaintyReason::RealSign),
                ));
            }
        };
        let transformed = decided!(
            Self::try_new_power_basis_with_policy(transformed, policy)?,
            Ok
        );
        let compact_roots = match if square_free {
            transformed.isolate_square_free_unit_interval_roots(policy)?
        } else {
            transformed.isolate_unit_interval_roots_with_policy(policy)?
        } {
            Classification::Decided(roots) => roots,
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let zero = BezierParameter2::Exact(Real::zero());
        let one = BezierParameter2::Exact(Real::one());
        let mut roots = decided!(crate::storage::workspace(compact_roots.len()), Ok);
        for compact in compact_roots {
            let after_zero = decided!(compact.cmp_by_refinement_with_policy(&zero, policy)?, Ok);
            let before_one = decided!(compact.cmp_by_refinement_with_policy(&one, policy)?, Ok);
            if after_zero != Ordering::Greater || before_one != Ordering::Less {
                continue;
            }
            roots.push(map_compact_incident_ray_root(
                self, compact, anchor, direction,
            )?);
        }
        Ok(crate::policy::decided_after_work(roots))
    }

    /// Returns whether this polynomial changes sign at a certified root.
    ///
    /// A sign change is equivalent to odd root multiplicity. Represented roots
    /// are divided out exactly until the first nonzero residual is reached;
    /// isolated algebraic roots use the certified nonroot signs at the two
    /// isolator boundaries. No approximate root value is introduced.
    /// For a represented root, refusal of the coefficient copy or any
    /// quotient buffer blocks the decision with `StorageUnavailable`.
    pub fn changes_sign_at_root(
        &self,
        parameter: &BezierParameter2,
    ) -> crate::ExactCurveResult<bool> {
        self.changes_sign_at_root_with_policy(parameter, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Classification,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided(crate::CurveOperation2::Classification, value)
            })
    }

    /// [`Self::changes_sign_at_root`] under an explicit predicate policy.
    pub(crate) fn changes_sign_at_root_with_policy(
        &self,
        parameter: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        match parameter {
            BezierParameter2::Exact(root) => {
                let mut coefficients = decided!(crate::storage::copy(&self.coefficients), Ok);
                let mut multiplicity = 0_usize;
                while coefficients.len() > 1 {
                    match real_sign(&Real::eval_poly(&coefficients, root), policy) {
                        Some(RealSign::Zero) => {
                            multiplicity += 1;
                            coefficients = decided!(deflate_at_root(&coefficients, root), Ok);
                        }
                        Some(RealSign::Positive | RealSign::Negative) => break,
                        None => {
                            return Ok(Classification::Uncertain(UncertaintyReason::RealSign));
                        }
                    }
                }
                if multiplicity == 0 {
                    return Err(CurveError::InvalidBezierParameter);
                }
                Ok(Classification::Decided(!multiplicity.is_multiple_of(2)))
            }
            BezierParameter2::Algebraic(parameter) => {
                let count = decided!(
                    self.root_count_in_interval_with_policy(parameter.interval(), policy)?,
                    Ok
                );
                if count != 1 {
                    return Err(CurveError::InvalidBezierAlgebraicParameter);
                }
                let start = match real_sign(&self.evaluate(parameter.interval().start()), policy) {
                    Some(RealSign::Positive) => true,
                    Some(RealSign::Negative) => false,
                    Some(RealSign::Zero) => {
                        return Err(CurveError::InvalidBezierAlgebraicParameter);
                    }
                    None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
                };
                let end = match real_sign(&self.evaluate(parameter.interval().end()), policy) {
                    Some(RealSign::Positive) => true,
                    Some(RealSign::Negative) => false,
                    Some(RealSign::Zero) => {
                        return Err(CurveError::InvalidBezierAlgebraicParameter);
                    }
                    None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
                };
                Ok(Classification::Decided(start != end))
            }
        }
    }

    /// Classifies root multiplicity while sharing square-free work across roots.
    ///
    /// Algebraic roots from one isolation pass have the same defining
    /// polynomial. Computing `gcd(P, P')` once proves every root simple when
    /// the GCD is constant; when repeated roots exist, one retained Sturm
    /// sequence classifies all of their disjoint isolating intervals.
    ///
    /// Supply roots from one isolation of this polynomial. Represented
    /// roots are checked against the original equation before the derivative.
    /// A nonzero residual is invalid. An undecided sign blocks only that
    /// root. Denied shared work blocks the batch, even for cached singletons.
    pub(crate) fn simple_root_classifications(
        &self,
        parameters: &[BezierParameter2],
        policy: &CurveContext,
    ) -> CurveResult<Vec<Classification<bool>>> {
        /// Evidence shared by the algebraic parameters still needing a
        /// multiplicity test after represented roots have been deflated.
        enum RepeatedRootEvidence {
            /// The carrier and its derivative are coprime, or every
            /// algebraic root already has its own simplicity certificate.
            SquareFree,
            /// Only isolators containing a root of the GCD select a
            /// repeated root of the carrier.
            Repeated {
                /// Terminal nonconstant polynomial of the carrier's Sturm
                /// sequence, equal to the GCD up to a nonzero factor.
                polynomial: BezierParameterPolynomial,
                /// Count distinct GCD roots in each retained isolator
                /// without rebuilding the remainder chain for each query.
                sturm_sequence: UnivariateSturmSequence,
            },
            /// Leave multiplicity open for roots needing the shared proof.
            Uncertain(
                /// Reason the carrier or GCD sequence could not be built.
                UncertaintyReason,
            ),
        }

        // Report denied work per root. A failed reservation instead
        // prevents building the classification vector itself.
        let mut classifications = match crate::storage::workspace(parameters.len()) {
            Classification::Decided(values) => values,
            Classification::Uncertain(reason) => {
                return Err(CurveError::UncertainFiniteCurveProjection { reason });
            }
        };
        if work_budget::exhaustion().is_some() {
            classifications.resize(
                parameters.len(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted),
            );
            return Ok(classifications);
        }
        let source_derivative_coefficients = derivative_coefficients(&self.coefficients);
        let algebraic_polynomial = parameters.iter().find_map(|parameter| match parameter {
            BezierParameter2::Algebraic(parameter) => Some(parameter.polynomial()),
            BezierParameter2::Exact(_) => None,
        });
        let algebraic_needing_classification =
            parameters.iter().find_map(|parameter| match parameter {
                BezierParameter2::Algebraic(parameter)
                    if parameter.data.shared.simple_root.get() != Some(&true) =>
                {
                    Some(parameter)
                }
                BezierParameter2::Exact(_) | BezierParameter2::Algebraic(_) => None,
            });
        // Unit-interval isolation exactly deflates represented rational roots,
        // including endpoints, before isolating the remaining algebraic roots.
        // Their retained carrier can therefore differ from `self`, while
        // preserving the multiplicity of every root that remains on it.
        if let Some(polynomial) = algebraic_polynomial
            && polynomial != self
        {
            match polynomial_remainder(
                self.coefficients.clone(),
                polynomial.coefficients(),
                policy,
            )? {
                Classification::Decided(None) => {}
                Classification::Decided(Some(_)) => {
                    return Err(CurveError::InvalidBezierAlgebraicParameter);
                }
                Classification::Uncertain(reason) => {
                    classifications.resize(
                        parameters.len(),
                        crate::policy::classification_after_work(Classification::Uncertain(reason)),
                    );
                    return Ok(classifications);
                }
            }
        }
        let repeated_evidence = if let Some(algebraic) = algebraic_needing_classification {
            match algebraic.retained_sturm_sequence(policy)? {
                Classification::Decided(sequence) => {
                    let gcd_coefficients = sequence.terminal_polynomial();
                    if gcd_coefficients.len() == 1 {
                        RepeatedRootEvidence::SquareFree
                    } else {
                        let polynomial = BezierParameterPolynomial {
                            coefficients: gcd_coefficients.to_vec(),
                        };
                        match sturm_sequence(polynomial.coefficients(), policy)? {
                            Classification::Decided(sturm_sequence) => {
                                RepeatedRootEvidence::Repeated {
                                    polynomial,
                                    sturm_sequence,
                                }
                            }
                            Classification::Uncertain(reason) => {
                                RepeatedRootEvidence::Uncertain(reason)
                            }
                        }
                    }
                }
                Classification::Uncertain(reason) => RepeatedRootEvidence::Uncertain(reason),
            }
        } else {
            RepeatedRootEvidence::SquareFree
        };

        for parameter in parameters {
            if work_budget::exhaustion().is_some() {
                break;
            }
            let classification = match parameter {
                BezierParameter2::Exact(root) => {
                    match classified_real_sign(&self.evaluate(root), policy) {
                        Classification::Decided(RealSign::Zero) => classified_real_sign(
                            &Real::eval_poly(&source_derivative_coefficients, root),
                            policy,
                        )
                        .map(|sign| sign != RealSign::Zero),
                        Classification::Decided(RealSign::Positive | RealSign::Negative) => {
                            return Err(CurveError::InvalidBezierParameter);
                        }
                        Classification::Uncertain(reason) => Classification::Uncertain(reason),
                    }
                }
                BezierParameter2::Algebraic(parameter) => {
                    if Some(parameter.polynomial()) != algebraic_polynomial {
                        return Err(CurveError::InvalidBezierAlgebraicParameter);
                    }
                    if parameter.data.shared.simple_root.get() == Some(&true) {
                        classifications.push(Classification::Decided(true));
                        continue;
                    }
                    match &repeated_evidence {
                        RepeatedRootEvidence::SquareFree => Classification::Decided(true),
                        RepeatedRootEvidence::Repeated {
                            polynomial,
                            sturm_sequence,
                        } => polynomial
                            .root_count_in_interval_with_sequence(
                                parameter.interval(),
                                sturm_sequence,
                                policy,
                            )?
                            .map(|count| count == 0),
                        RepeatedRootEvidence::Uncertain(reason) => {
                            Classification::Uncertain(*reason)
                        }
                    }
                }
            };
            classifications.push(classification);
        }
        if work_budget::exhaustion().is_some() {
            classifications.clear();
            classifications.resize(
                parameters.len(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted),
            );
        }
        Ok(classifications)
    }

    /// Returns the sign immediately after an odd-multiplicity root.
    ///
    /// `None` denotes an even-multiplicity non-crossing root. Represented roots
    /// are divided out exactly; algebraic roots use the certified signs at the
    /// isolating interval boundaries.
    pub(crate) fn sign_after_crossing_root(
        &self,
        parameter: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<RealSign>>> {
        match parameter {
            BezierParameter2::Exact(root) => {
                let mut coefficients = decided!(crate::storage::copy(&self.coefficients), Ok);
                let mut multiplicity = 0_usize;
                let residual_sign = loop {
                    match real_sign(&Real::eval_poly(&coefficients, root), policy) {
                        Some(RealSign::Zero) if coefficients.len() > 1 => {
                            multiplicity += 1;
                            coefficients = decided!(deflate_at_root(&coefficients, root), Ok);
                        }
                        Some(sign @ (RealSign::Positive | RealSign::Negative)) => break sign,
                        Some(RealSign::Zero) => {
                            return Err(CurveError::InvalidBezierParameter);
                        }
                        None => {
                            return Ok(Classification::Uncertain(UncertaintyReason::RealSign));
                        }
                    }
                };
                if multiplicity == 0 {
                    return Err(CurveError::InvalidBezierParameter);
                }
                Ok(Classification::Decided(
                    (!multiplicity.is_multiple_of(2)).then_some(residual_sign),
                ))
            }
            BezierParameter2::Algebraic(parameter) => {
                let count = decided!(
                    self.root_count_in_interval_with_policy(parameter.interval(), policy)?,
                    Ok
                );
                if count != 1 {
                    return Err(CurveError::InvalidBezierAlgebraicParameter);
                }
                let start = match real_sign(&self.evaluate(parameter.interval().start()), policy) {
                    Some(sign @ (RealSign::Positive | RealSign::Negative)) => sign,
                    Some(RealSign::Zero) => {
                        return Err(CurveError::InvalidBezierAlgebraicParameter);
                    }
                    None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
                };
                let end = match real_sign(&self.evaluate(parameter.interval().end()), policy) {
                    Some(sign @ (RealSign::Positive | RealSign::Negative)) => sign,
                    Some(RealSign::Zero) => {
                        return Err(CurveError::InvalidBezierAlgebraicParameter);
                    }
                    None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
                };
                Ok(Classification::Decided((start != end).then_some(end)))
            }
        }
    }
}

/// Transport an interior compact root back to the incident polynomial.
/// Map an isolator with its projective source, reversing bounds on a
/// decreasing ray. For a direct nonrational value, try to retain a source
/// singleton with that scalar witness. A neighboring root on a trial
/// bound requires a finer bracket. If none of the six enclosures through
/// 2⁻⁵¹² succeeds, keep the scalar. Work refusal blocks both outcomes.
/// Refusal to retain the source equation propagates through the required
/// projection. The chart pole cannot be divided out.
fn map_compact_incident_ray_root(
    source: &BezierParameterPolynomial,
    compact: BezierParameter2,
    anchor: &Real,
    direction: BezierParameterRayDirection2,
) -> CurveResult<BezierParameter2> {
    use crate::policy::{
        check_curve_work, optional_predicate, optional_specialization, require_projection,
    };
    check_curve_work()?;
    let map = |parameter: &Real| -> CurveResult<Real> {
        let distance = (parameter / (Real::one() - parameter))?;
        Ok(match direction {
            BezierParameterRayDirection2::Decreasing => anchor - distance,
            BezierParameterRayDirection2::Increasing => anchor + distance,
        })
    };
    match compact {
        BezierParameter2::Exact(parameter) => {
            let mapped = map(&parameter)?;
            if mapped.exact_rational_ref().is_some() {
                return Ok(BezierParameter2::Exact(mapped));
            }
            // The mapped value can be a canonical low-degree `Real`, but the
            // incident source polynomial remains the authoritative carrier
            // used by later root-count and sign predicates. Retain that
            // isolator and cache the already-proved point instead of replacing
            // it with an unrelated scalar-only parameter.
            let strict = CurveContext::STRICT;
            for precision in [-16, -32, -64, -128, -256, -512] {
                check_curve_work()?;
                let Some([lower, upper]) = mapped.certified_rational_interval(precision) else {
                    break;
                };
                if lower == upper {
                    break;
                }
                let trial = BezierParameterInterval::try_new_with_policy(
                    Real::new(lower),
                    Real::new(upper),
                    &strict,
                )?;
                let Some(interval) = require_projection(optional_predicate(trial))? else {
                    continue;
                };
                let count = source.root_count_off_endpoints(&interval, &strict)?;
                if require_projection(optional_specialization(count))? != Some(1) {
                    continue;
                }
                let retained = BezierAlgebraicParameter2::from_certified_singleton(
                    require_projection(source.copy_for_root())?,
                    interval,
                );
                let _ = retained.data.shared.represented_exact_point.set(mapped);
                return Ok(BezierParameter2::Algebraic(retained));
            }
            Ok(BezierParameter2::Exact(mapped))
        }
        BezierParameter2::Algebraic(parameter) => {
            let first = map(parameter.interval().start())?;
            let second = map(parameter.interval().end())?;
            let interval = match direction {
                BezierParameterRayDirection2::Decreasing => BezierParameterInterval {
                    start: second,
                    end: first,
                },
                BezierParameterRayDirection2::Increasing => BezierParameterInterval {
                    start: first,
                    end: second,
                },
            };
            let direction_sign = match direction {
                BezierParameterRayDirection2::Decreasing => -Real::one(),
                BezierParameterRayDirection2::Increasing => Real::one(),
            };
            let mapped = BezierAlgebraicParameter2::from_certified_projective_image(
                require_projection(source.copy_for_root())?,
                interval,
                &parameter,
                [anchor.clone(), direction_sign - anchor],
                [Real::one(), -Real::one()],
            );
            Ok(BezierParameter2::Algebraic(mapped))
        }
    }
}

impl BezierRootIsolationTrace2 {
    /// Number of Sturm sequences constructed during the complete query.
    pub const fn sturm_sequence_builds(&self) -> usize {
        self.sturm_sequence_builds
    }

    /// Number of certified interval root-count queries.
    pub const fn interval_root_counts(&self) -> usize {
        self.interval_root_counts
    }

    /// Number of interval bisections performed by root isolation.
    pub const fn bisections(&self) -> usize {
        self.bisections
    }

    /// Number of refinements used while testing rational reconstruction.
    pub const fn rational_reconstruction_refinements(&self) -> usize {
        self.rational_reconstruction_refinements
    }

    /// Deepest pending unit-interval subdivision visited.
    pub const fn maximum_depth(&self) -> usize {
        self.maximum_depth
    }
}

impl BezierRootIsolationResult2 {
    /// Returns the ordered distinct roots in `[0, 1]`.
    pub fn roots(&self) -> &[BezierParameter2] {
        &self.roots
    }

    /// Consumes the result and returns its ordered roots.
    pub fn into_roots(self) -> Vec<BezierParameter2> {
        self.roots
    }

    /// Returns the algorithmic work trace.
    pub const fn trace(&self) -> &BezierRootIsolationTrace2 {
        &self.trace
    }
}

impl BezierParameterInterval {
    /// Certifies ordered exact bounds for a closed finite parameter interval.
    ///
    /// Curve operations enforce their own source domains; this interval can
    /// also retain roots on an exterior continuation of an authored segment.
    pub fn try_new(start: Real, end: Real) -> crate::ExactCurveResult<Self> {
        Self::try_new_with_policy(start, end, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Construction,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided(crate::CurveOperation2::Construction, value)
            })
    }

    /// [`Self::try_new`] under an explicit predicate policy.
    pub(crate) fn try_new_with_policy(
        start: Real,
        end: Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        match compare_reals(&start, &end, policy) {
            Some(Ordering::Greater) => Err(CurveError::InvalidBezierRange),
            Some(_) => Ok(Classification::Decided(Self { start, end })),
            None => Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
        }
    }

    /// Returns the interval start.
    pub const fn start(&self) -> &Real {
        &self.start
    }

    /// Returns the interval end.
    pub const fn end(&self) -> &Real {
        &self.end
    }

    /// Map the closed isolator through t ↦ 1 − t. The upper bound maps to the new lower bound.
    pub(crate) fn unit_complement(&self) -> Self {
        Self {
            start: Real::one() - &self.end,
            end: Real::one() - &self.start,
        }
    }
}

impl BezierAlgebraicParameter2 {
    /// Borrows the original selected root and its flattened projective chart.
    ///
    /// The image is `(numerator[0] + numerator[1] * root) /
    /// (denominator[0] + denominator[1] * root)`. The source has no further
    /// chart. This is construction evidence, independent of refinement caches;
    /// archive readers must validate the root and reapply the chart.
    pub fn source_chart(&self) -> Option<(&Self, &[Real; 2], &[Real; 2])> {
        self.data
            .projective_source
            .as_ref()
            .map(|chart| (&chart.root, &chart.numerator, &chart.denominator))
    }

    /// Selects the unique distinct root of `polynomial` strictly between the two
    /// bounds. A repeated root counts once. An endpoint root or a decided count
    /// other than one yields [`CurveError::InvalidBezierAlgebraicParameter`].
    /// A blocked root count propagates its reason. The result retains the defining
    /// polynomial and interval for subsequent ordering and evaluation.
    pub fn try_isolate(
        polynomial: BezierParameterPolynomial,
        interval: BezierParameterInterval,
    ) -> crate::ExactCurveResult<Self> {
        Self::try_isolate_with_policy(polynomial, interval, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Construction,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided(crate::CurveOperation2::Construction, value)
            })
    }

    /// [`Self::try_isolate`] under an explicit predicate policy.
    pub(crate) fn try_isolate_with_policy(
        polynomial: BezierParameterPolynomial,
        interval: BezierParameterInterval,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        let count = decided!(
            polynomial.root_count_in_interval_with_policy(&interval, policy)?,
            Ok
        );
        if count != 1 {
            return Err(CurveError::InvalidBezierAlgebraicParameter);
        }

        Ok(Classification::Decided(Self {
            data: Arc::new(BezierAlgebraicParameterData {
                polynomial,
                interval,
                root_count: count,
                shared: Arc::new(BezierAlgebraicParameterSharedData::default()),
                projective_source: None,
            }),
        }))
    }

    /// The caller certifies one distinct root and non-root interval endpoints.
    pub(crate) fn from_certified_singleton(
        polynomial: BezierParameterPolynomial,
        interval: BezierParameterInterval,
    ) -> Self {
        Self {
            data: Arc::new(BezierAlgebraicParameterData {
                polynomial,
                interval,
                root_count: 1,
                shared: Arc::new(BezierAlgebraicParameterSharedData::default()),
                projective_source: None,
            }),
        }
    }

    /// The caller certifies a nonzero determinant and denominator at the
    /// selected source root before transporting its singleton interval.
    fn from_certified_projective_image(
        polynomial: BezierParameterPolynomial,
        interval: BezierParameterInterval,
        source: &Self,
        numerator: [Real; 2],
        denominator: [Real; 2],
    ) -> Self {
        let exact_point = source.scalar().and_then(|value| {
            (Real::eval_poly(&numerator, value) / Real::eval_poly(&denominator, value)).ok()
        });
        let (root, numerator, denominator) = match &source.data.projective_source {
            Some(chart) => {
                let compose = |row: &[Real; 2]| {
                    std::array::from_fn(|i| {
                        &row[0] * &chart.denominator[i] + &row[1] * &chart.numerator[i]
                    })
                };
                (
                    chart.root.clone(),
                    compose(&numerator),
                    compose(&denominator),
                )
            }
            None => (source.clone(), numerator, denominator),
        };
        let (numerator, denominator) = normalized_projective_chart(numerator, denominator);
        let parameter = Self {
            data: Arc::new(BezierAlgebraicParameterData {
                polynomial,
                interval,
                root_count: 1,
                shared: Arc::new(BezierAlgebraicParameterSharedData::default()),
                projective_source: Some(Arc::new(BezierAlgebraicParameterProjectiveSource {
                    root,
                    numerator,
                    denominator,
                })),
            }),
        };
        if source.data.shared.simple_root.get() == Some(&true) {
            let _ = parameter.data.shared.simple_root.set(true);
        }
        if let Some(point) = exact_point {
            let _ = parameter.data.shared.represented_exact_point.set(point);
        }
        parameter
    }

    /// Whether both values name the same selected root by construction: one
    /// shared refinement authority, or the same polynomial, isolating
    /// interval and root count. `false` makes no claim about their values.
    pub(crate) fn shares_root_identity(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.data, &other.data)
            || Arc::ptr_eq(&self.data.shared, &other.data.shared)
            || self == other
    }

    /// Returns the certified chart `self = N(other) / D(other)` when both
    /// roots descend from the same selected root. Shared refinement authority
    /// proves identity even when their current isolating intervals differ.
    pub(crate) fn projective_map_from(&self, other: &Self) -> Option<([Real; 2], [Real; 2])> {
        let same_root = |first: &Self, second: &Self| {
            if Arc::ptr_eq(&first.data.shared, &second.data.shared) || first == second {
                return true;
            }
            if first.polynomial() != second.polynomial() {
                return false;
            }
            // Independently issued singleton certificates can select the
            // same root with different brackets. Strict containment proves
            // identity without changing half-open endpoint ownership. Mere
            // overlap does not: two brackets can overlap between two roots.
            let inside = |inner: &Self, outer: &Self| {
                compare_reals(
                    outer.interval().start(),
                    inner.interval().start(),
                    &CurveContext::STRICT,
                ) == Some(Ordering::Less)
                    && compare_reals(
                        inner.interval().end(),
                        outer.interval().end(),
                        &CurveContext::STRICT,
                    ) == Some(Ordering::Less)
            };
            inside(first, second) || inside(second, first)
        };
        let identity = || ([Real::zero(), Real::one()], [Real::one(), Real::zero()]);
        if same_root(self, other) {
            return Some(identity());
        }
        let chart = |parameter: &Self| match &parameter.data.projective_source {
            Some(chart) => (
                chart.root.clone(),
                chart.numerator.clone(),
                chart.denominator.clone(),
            ),
            None => {
                let (numerator, denominator) = identity();
                (parameter.clone(), numerator, denominator)
            }
        };
        let (first_root, first_n, first_d) = chart(self);
        let (second_root, second_n, second_d) = chart(other);
        if !same_root(&first_root, &second_root) {
            return None;
        }
        // Compose this chart with the inverse of the other's chart.
        Some(normalized_projective_chart(
            [
                &first_n[0] * &second_n[1] - &first_n[1] * &second_n[0],
                &first_n[1] * &second_d[0] - &first_n[0] * &second_d[1],
            ],
            [
                &first_d[0] * &second_n[1] - &first_d[1] * &second_n[0],
                &first_d[1] * &second_d[0] - &first_d[0] * &second_d[1],
            ],
        ))
    }

    /// Record the caller’s singleton and simple-root certificates together,
    /// allowing later multiplicity checks to reuse the latter.
    fn from_certified_simple_singleton(
        polynomial: BezierParameterPolynomial,
        interval: BezierParameterInterval,
    ) -> Self {
        let parameter = Self::from_certified_singleton(polynomial, interval);
        let _ = parameter.data.shared.simple_root.set(true);
        parameter
    }

    /// Constructs a simple singleton whose local root count was certified by
    /// an equivalent exact eliminant (for example, one Bernstein sign
    /// variation on this interval).
    ///
    /// Only structurally explicit trailing zeros are removed here. The caller's
    /// local certificate proves that the retained leading coefficient is
    /// nonzero and that the polynomial has exactly one simple root, so no
    /// second global degree/sign pass is needed.
    pub(crate) fn from_certified_simple_power_basis(
        mut coefficients: Vec<Real>,
        interval: BezierParameterInterval,
    ) -> Option<Self> {
        while coefficients.len() > 1 && coefficients.last().is_some_and(Real::definitely_zero) {
            coefficients.pop();
        }
        (coefficients.len() > 1).then(|| {
            Self::from_certified_simple_singleton(
                BezierParameterPolynomial { coefficients },
                interval,
            )
        })
    }

    /// Attach the Sturm sequence that established this singleton for later refinement.
    fn from_certified_singleton_with_sturm_sequence(
        polynomial: BezierParameterPolynomial,
        interval: BezierParameterInterval,
        sturm_sequence: Arc<UnivariateSturmSequence>,
    ) -> Self {
        let parameter = Self::from_certified_singleton(polynomial, interval);
        let _ = parameter.data.shared.sturm_sequence.set(sturm_sequence);
        parameter
    }

    /// Replace the bracket with a certified isolator for the same root.
    /// Keep shared witnesses and the original projective chart.
    fn with_certified_interval(&self, interval: BezierParameterInterval) -> Self {
        Self {
            data: Arc::new(BezierAlgebraicParameterData {
                polynomial: self.data.polynomial.clone(),
                interval,
                root_count: self.data.root_count,
                shared: Arc::clone(&self.data.shared),
                projective_source: self.data.projective_source.clone(),
            }),
        }
    }

    /// Returns the defining polynomial.
    pub fn polynomial(&self) -> &BezierParameterPolynomial {
        &self.data.polynomial
    }

    /// Returns the certified isolating interval.
    pub fn interval(&self) -> &BezierParameterInterval {
        &self.data.interval
    }

    /// Returns the certified distinct-root count for the interval.
    pub fn root_count(&self) -> usize {
        self.data.root_count
    }

    /// Reuse a stored chain or compute it from the defining polynomial.
    /// A failed or uncertain construction leaves the slot open for retry.
    /// A denied lookup leaves an existing chain available to later queries.
    fn retained_sturm_sequence(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Arc<UnivariateSturmSequence>>> {
        if let Some(sequence) = self.data.shared.sturm_sequence.get() {
            return Ok(crate::policy::decided_after_work(Arc::clone(sequence)));
        }
        let sequence = match sturm_sequence(self.polynomial().coefficients(), policy)? {
            Classification::Decided(sequence) => Arc::new(sequence),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let _ = self.data.shared.sturm_sequence.set(Arc::clone(&sequence));
        Ok(Classification::Decided(
            self.data
                .shared
                .sturm_sequence
                .get()
                .map_or(sequence, Arc::clone),
        ))
    }

    /// Borrow the general rational curve’s projected point by cloning its
    /// shared image handle. A miss leaves evaluation to the caller.
    pub(crate) fn cached_rational_bezier_point_image(
        &self,
        curve: &crate::RationalBezier2,
    ) -> Option<crate::RationalBezierAlgebraicPointImage2> {
        self.data
            .shared
            .rational_images
            .lock()
            .expect("algebraic parameter image cache mutex poisoned")
            .iter()
            .find(|images| {
                matches!(
                    &images.curve,
                    RetainedRationalBezierAlgebraicImageCurve::Rational(cached)
                        if cached == curve
                )
            })
            .and_then(|images| images.point.clone())
    }

    /// Publish a projected point under its general rational curve, preserving
    /// any derivative prefix. Report refused storage before inserting a new key.
    pub(crate) fn retain_rational_bezier_point_image(
        &self,
        curve: &crate::RationalBezier2,
        image: crate::RationalBezierAlgebraicPointImage2,
    ) -> Classification<()> {
        let mut cache = self
            .data
            .shared
            .rational_images
            .lock()
            .expect("algebraic parameter image cache mutex poisoned");
        if let Some(images) = cache.iter_mut().find(|images| {
            matches!(
                &images.curve,
                RetainedRationalBezierAlgebraicImageCurve::Rational(cached)
                    if cached == curve
            )
        }) {
            images.point = Some(image);
            return Classification::Decided(());
        }
        if cache.try_reserve(1).is_err() {
            return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
        }
        cache.push(RetainedRationalBezierAlgebraicImages {
            curve: RetainedRationalBezierAlgebraicImageCurve::Rational(curve.clone()),
            point: Some(image),
            derivatives: Box::default(),
        });
        Classification::Decided(())
    }

    /// Copy the requested general rational derivative prefix only when complete.
    /// A miss permits computation. A failed reservation blocks the request.
    pub(crate) fn cached_rational_bezier_derivative_images(
        &self,
        curve: &crate::RationalBezier2,
        max_order: usize,
    ) -> Classification<Option<Vec<crate::RationalBezierAlgebraicTangentImage2>>> {
        self.data
            .shared
            .rational_images
            .lock()
            .expect("algebraic parameter image cache mutex poisoned")
            .iter()
            .find(|images| {
                matches!(
                    &images.curve,
                    RetainedRationalBezierAlgebraicImageCurve::Rational(cached)
                        if cached == curve
                ) && images.derivatives.len() >= max_order
            })
            .map_or(Classification::Decided(None), |images| {
                crate::storage::copy(&images.derivatives[..max_order]).map(Some)
            })
    }

    /// Keep the longer general rational derivative sequence, preserving any
    /// point image. Refused key storage leaves prior entries unchanged.
    pub(crate) fn retain_rational_bezier_derivative_images(
        &self,
        curve: &crate::RationalBezier2,
        images: Vec<crate::RationalBezierAlgebraicTangentImage2>,
    ) -> Classification<()> {
        let mut cache = self
            .data
            .shared
            .rational_images
            .lock()
            .expect("algebraic parameter image cache mutex poisoned");
        if let Some(cached) = cache.iter_mut().find(|cached| {
            matches!(
                &cached.curve,
                RetainedRationalBezierAlgebraicImageCurve::Rational(cached_curve)
                    if cached_curve == curve
            )
        }) {
            if cached.derivatives.len() < images.len() {
                cached.derivatives = images.into_boxed_slice();
            }
            return Classification::Decided(());
        }
        if cache.try_reserve(1).is_err() {
            return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
        }
        cache.push(RetainedRationalBezierAlgebraicImages {
            curve: RetainedRationalBezierAlgebraicImageCurve::Rational(curve.clone()),
            point: None,
            derivatives: images.into_boxed_slice(),
        });
        Classification::Decided(())
    }

    /// Clone the projected image handle only for a matching conic cache key.
    pub(crate) fn cached_rational_quadratic_point_image(
        &self,
        curve: &crate::RationalQuadraticBezier2,
    ) -> Option<crate::RationalBezierAlgebraicPointImage2> {
        self.data
            .shared
            .rational_images
            .lock()
            .expect("algebraic parameter image cache mutex poisoned")
            .iter()
            .find(|images| {
                matches!(
                    &images.curve,
                    RetainedRationalBezierAlgebraicImageCurve::RationalQuadratic(cached)
                        if cached == curve
                )
            })
            .and_then(|images| images.point.clone())
    }

    /// Attach a conic point without replacing its derivative sequence.
    /// An unavailable new entry is a storage refusal.
    pub(crate) fn retain_rational_quadratic_point_image(
        &self,
        curve: &crate::RationalQuadraticBezier2,
        image: crate::RationalBezierAlgebraicPointImage2,
    ) -> Classification<()> {
        let mut cache = self
            .data
            .shared
            .rational_images
            .lock()
            .expect("algebraic parameter image cache mutex poisoned");
        if let Some(images) = cache.iter_mut().find(|images| {
            matches!(
                &images.curve,
                RetainedRationalBezierAlgebraicImageCurve::RationalQuadratic(cached)
                    if cached == curve
            )
        }) {
            images.point = Some(image);
            return Classification::Decided(());
        }
        if cache.try_reserve(1).is_err() {
            return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
        }
        cache.push(RetainedRationalBezierAlgebraicImages {
            curve: RetainedRationalBezierAlgebraicImageCurve::RationalQuadratic(curve.clone()),
            point: Some(image),
            derivatives: Box::default(),
        });
        Classification::Decided(())
    }

    /// Read a complete prefix for the specialized conic. Distinguish an absent
    /// order from a failed reservation when copying the prefix.
    pub(crate) fn cached_rational_quadratic_derivative_images(
        &self,
        curve: &crate::RationalQuadraticBezier2,
        max_order: usize,
    ) -> Classification<Option<Vec<crate::RationalBezierAlgebraicTangentImage2>>> {
        self.data
            .shared
            .rational_images
            .lock()
            .expect("algebraic parameter image cache mutex poisoned")
            .iter()
            .find(|images| {
                matches!(
                    &images.curve,
                    RetainedRationalBezierAlgebraicImageCurve::RationalQuadratic(cached)
                        if cached == curve
                ) && images.derivatives.len() >= max_order
            })
            .map_or(Classification::Decided(None), |images| {
                crate::storage::copy(&images.derivatives[..max_order]).map(Some)
            })
    }

    /// Store the conic sequence only if it extends existing evidence. A failed
    /// reservation leaves the cache available to a later request.
    pub(crate) fn retain_rational_quadratic_derivative_images(
        &self,
        curve: &crate::RationalQuadraticBezier2,
        images: Vec<crate::RationalBezierAlgebraicTangentImage2>,
    ) -> Classification<()> {
        let mut cache = self
            .data
            .shared
            .rational_images
            .lock()
            .expect("algebraic parameter image cache mutex poisoned");
        if let Some(cached) = cache.iter_mut().find(|cached| {
            matches!(
                &cached.curve,
                RetainedRationalBezierAlgebraicImageCurve::RationalQuadratic(cached_curve)
                    if cached_curve == curve
            )
        }) {
            if cached.derivatives.len() < images.len() {
                cached.derivatives = images.into_boxed_slice();
            }
            return Classification::Decided(());
        }
        if cache.try_reserve(1).is_err() {
            return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
        }
        cache.push(RetainedRationalBezierAlgebraicImages {
            curve: RetainedRationalBezierAlgebraicImageCurve::RationalQuadratic(curve.clone()),
            point: None,
            derivatives: images.into_boxed_slice(),
        });
        Classification::Decided(())
    }

    /// Returns the represented root when this isolator can materialize an exact scalar value.
    ///
    /// A linear polynomial may return its exact scalar-tower quotient. For
    /// higher degrees, the rational reconstruction path requires coefficients
    /// and both bracket endpoints in represented rational form. It clears the
    /// coefficients to a primitive integer polynomial. A rootless reduction
    /// modulo a suitable small prime rules out every rational root.
    /// Otherwise the rational-root theorem
    /// bounds the reduced denominator by the leading coefficient, and the
    /// retained Sturm isolator is refined until rational reconstruction is
    /// unique under that bound. Continued-fraction candidates are accepted
    /// only after exact polynomial replay. A strict scalar witness already
    /// learned from another query takes precedence over this optional search,
    /// including for irrational and non-rational-coefficient roots. An
    /// unsuccessful search returns `None` without demoting the carrier or
    /// preventing a later query from supplying a witness. Clones share both
    /// the completed search and any learned scalar. A denied operation
    /// blocks even a cache hit and cannot publish a new search result.
    #[inline]
    pub fn represented_exact_point(&self) -> crate::ExactCurveResult<Option<Real>> {
        self.represented_exact_point_with_policy(&crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Evaluation,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided(crate::CurveOperation2::Evaluation, value)
            })
    }

    /// [`Self::represented_exact_point`] under an explicit predicate policy.
    pub(crate) fn represented_exact_point_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<Real>>> {
        decided!(crate::policy::decided_after_work(()), Ok);
        if let Some(root) = self.scalar() {
            return Ok(Classification::Decided(Some(root.clone())));
        }
        if self
            .data
            .shared
            .point_reconstruction_exhausted
            .load(AtomicOrdering::Relaxed)
        {
            return Ok(Classification::Decided(None));
        }
        self.compute_represented_exact_point(&policy.strict_counterpart())
    }

    /// Returns only an already certified scalar witness, without reconstruction.
    pub(crate) fn scalar(&self) -> Option<&Real> {
        self.data.shared.represented_exact_point.get()
    }

    /// Searches for a scalar witness under strict predicates after a cache miss.
    /// Linear selections use division. Higher degrees use a rational denominator
    /// bound and the retained Sturm sequence when available.
    fn compute_represented_exact_point(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<Real>>> {
        let result = if self.data.polynomial.degree() == 1 {
            self.represented_linear_root(policy)?
        } else {
            let Some(denominator_bound) = rational_root_denominator_bound(&self.data.polynomial)
            else {
                return self.cache_decided_represented_exact_point(Classification::Decided(None));
            };
            let sequence = decided!(self.retained_sturm_sequence(policy)?, Ok);
            self.represented_rational_root_with_sequence(
                policy,
                denominator_bound,
                &sequence,
                None,
            )?
        };
        self.cache_decided_represented_exact_point(result)
    }

    /// Refines the selected bracket to width below 1/(2B²) for denominator bound B.
    /// A rational midpoint root returns immediately. Each bisection that retains
    /// an interval contributes to the optional reconstruction trace.
    fn represented_rational_root_with_sequence(
        &self,
        policy: &CurveContext,
        denominator_bound: BigUint,
        sequence: &Arc<UnivariateSturmSequence>,
        mut trace: Option<&mut BezierRootIsolationTrace2>,
    ) -> CurveResult<Classification<Option<Real>>> {
        let two = BigInt::from(2_u8);
        let bound = BigInt::from(denominator_bound);
        let target_width = BigRational::new(BigInt::one(), &two * &bound * &bound);
        let mut refined = RefinedParameter::Algebraic {
            parameter: self,
            interval: self.data.interval.clone(),
            sturm_sequence: Some(Arc::clone(sequence)),
            start_variations: None,
        };
        loop {
            let interval = match &refined {
                RefinedParameter::Exact(root) => {
                    return Ok(Classification::Decided(Some(root.clone())));
                }
                RefinedParameter::Algebraic { interval, .. } => interval,
            };
            let Some(start) = real_as_big_rational(interval.start()) else {
                return Ok(Classification::Decided(None));
            };
            let Some(end) = real_as_big_rational(interval.end()) else {
                return Ok(Classification::Decided(None));
            };
            if &end - &start < target_width {
                return reconstruct_rational_root(
                    &self.data.polynomial,
                    interval,
                    (&start + &end) / &two,
                    &bound,
                    policy,
                );
            }

            if let Classification::Uncertain(reason) = refined.refine_once(policy)? {
                return Ok(Classification::Uncertain(reason));
            }
            if matches!(refined, RefinedParameter::Algebraic { .. })
                && let Some(trace) = trace.as_deref_mut()
            {
                trace.interval_root_counts += 1;
                trace.rational_reconstruction_refinements += 1;
            }
        }
    }

    /// Optional isolation fast path. A large rational-root denominator bound
    /// can demand hundreds of extra Sturm bisections after isolation is done.
    /// Keep that root in its exact algebraic carrier and leave complete
    /// reconstruction to `represented_exact_point`; a skipped attempt must
    /// not populate its negative-result cache. Work refusal blocks both
    /// the lookup and publication of a completed search.
    fn represented_exact_point_during_isolation(
        &self,
        policy: &CurveContext,
        denominator_bound: Option<&BigUint>,
        sequence: &Arc<UnivariateSturmSequence>,
        trace: Option<&mut BezierRootIsolationTrace2>,
    ) -> CurveResult<Classification<Option<Real>>> {
        decided!(crate::policy::decided_after_work(()), Ok);
        if let Some(root) = self.scalar() {
            return Ok(Classification::Decided(Some(root.clone())));
        }
        if self
            .data
            .shared
            .point_reconstruction_exhausted
            .load(AtomicOrdering::Relaxed)
        {
            return Ok(Classification::Decided(None));
        }
        let strict = policy.strict_counterpart();
        if self.data.polynomial.degree() == 1 {
            let result = self.represented_linear_root(&strict)?;
            return self.cache_decided_represented_exact_point(result);
        }
        let Some(denominator_bound) = denominator_bound else {
            return self.cache_decided_represented_exact_point(Classification::Decided(None));
        };
        if denominator_bound.bits() > u64::BITS.into() {
            return Ok(Classification::Decided(None));
        }
        let result = self.represented_rational_root_with_sequence(
            &strict,
            denominator_bound.clone(),
            sequence,
            trace,
        )?;
        self.cache_decided_represented_exact_point(result)
    }

    /// Shares a proved scalar or records a completed optional search on the selection.
    /// Check work before either write. Uncertainty leaves both caches open.
    /// A later certified scalar takes precedence over a completed miss.
    fn cache_decided_represented_exact_point(
        &self,
        result: Classification<Option<Real>>,
    ) -> CurveResult<Classification<Option<Real>>> {
        let result = crate::policy::classification_after_work(result);
        match &result {
            Classification::Decided(Some(root)) => {
                let _ = self.data.shared.represented_exact_point.set(root.clone());
            }
            Classification::Decided(None) => {
                // Exhaustion of this optional search does not disprove the
                // existence of an arbitrary Real witness learned later.
                self.data
                    .shared
                    .point_reconstruction_exhausted
                    .store(true, AtomicOrdering::Relaxed);
            }
            Classification::Uncertain(_) => {}
        }
        Ok(result)
    }

    /// Forms −constant/slope and checks the candidate against both interval bounds
    /// and the defining equation. Undecided signs or ordering block this proof.
    fn represented_linear_root(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<Real>>> {
        let constant = &self.data.polynomial.coefficients()[0];
        let slope = &self.data.polynomial.coefficients()[1];
        if is_zero(slope, policy) != Some(false) {
            return Ok(Classification::Uncertain(UncertaintyReason::RealSign));
        }
        let root = ((Real::zero() - constant) / slope.clone())?;
        match (
            compare_reals(self.data.interval.start(), &root, policy),
            compare_reals(&root, self.data.interval.end(), policy),
        ) {
            (Some(Ordering::Greater), _) | (_, Some(Ordering::Greater)) => {
                return Ok(Classification::Decided(None));
            }
            (Some(_), Some(_)) => {}
            _ => return Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
        }
        match real_sign(&self.data.polynomial.evaluate(&root), policy) {
            Some(RealSign::Zero) => Ok(Classification::Decided(Some(root))),
            Some(_) => Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
            None => Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        }
    }
}

impl BezierParameter2 {
    /// Returns a stored `Real` view without reconstructing a selected root.
    /// A selected parameter remains exact when this view is absent.
    pub fn scalar(&self) -> Option<&Real> {
        match self {
            Self::Exact(value) => Some(value),
            Self::Algebraic(parameter) => parameter.scalar(),
        }
    }

    /// Map the selected parameter through t ↦ 1 − t, including outside the unit interval.
    /// An isolated root keeps its transformed polynomial, isolator and projective source relation.
    /// A refused coefficient row blocks the reversal before any shared
    /// root state is built. Scalar payloads and owners allocate separately.
    pub(crate) fn unit_complement(&self) -> CurveResult<Self> {
        Ok(match self {
            Self::Exact(value) => Self::Exact(Real::one() - value),
            Self::Algebraic(parameter) => {
                // Horner composition with `(1 - t)` preserves the leading
                // coefficient structurally while avoiding a second temporary
                // coefficient basis. The affine bijection preserves the
                // certified singleton root and reverses its isolating interval.
                let polynomial = parameter.polynomial();
                let polynomial = BezierParameterPolynomial {
                    coefficients: unit_complement_power_coefficients(polynomial.coefficients())?,
                };
                let interval = BezierParameterInterval {
                    start: Real::one() - parameter.interval().end(),
                    end: Real::one() - parameter.interval().start(),
                };
                let complemented = BezierAlgebraicParameter2::from_certified_projective_image(
                    polynomial,
                    interval,
                    parameter,
                    [Real::one(), -Real::one()],
                    [Real::one(), Real::zero()],
                );
                Self::Algebraic(complemented)
            }
        })
    }

    /// Maps this parameter through the affine chart `scale * parameter + offset`.
    ///
    /// The image may lie outside the unit interval. A selected root retains
    /// its defining relation, isolator and source identity without requiring
    /// a stored scalar. Negative scales reverse the isolator endpoints.
    /// The scale must be certified nonzero under strict predicates, even in
    /// a provisional evaluation scope; zero or unresolved scales return an
    /// error. This is chart transport, not a constant-map evaluator.
    pub fn affine_image(&self, scale: &Real, offset: &Real) -> crate::ExactCurveResult<Self> {
        self.affine_image_unbounded(scale, offset, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Evaluation,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided(crate::CurveOperation2::Evaluation, value)
            })
    }

    /// Applies `scale * parameter + offset` while retaining an exact algebraic
    /// root carrier on any finite affine interval.
    pub(crate) fn affine_image_unbounded(
        &self,
        scale: &Real,
        offset: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        // An affine chart is retained construction evidence. Even when the
        // caller permits terminal 512-bit equality, its orientation and
        // transformed polynomial must be selected under STRICT.
        let strict = policy.strict_counterpart();
        let scale_sign = match real_sign(scale, &strict) {
            Some(sign @ (RealSign::Positive | RealSign::Negative)) => sign,
            Some(RealSign::Zero) => return Err(CurveError::InvalidBezierRange),
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        };
        if scale == &Real::one() && offset.zero_status() == hyperreal::ZeroKnowledge::Zero {
            return Ok(Classification::Decided(self.clone()));
        }
        let parameter = match self {
            Self::Exact(parameter) => {
                return Ok(Classification::Decided(Self::Exact(
                    scale * parameter + offset,
                )));
            }
            Self::Algebraic(parameter) => parameter,
        };
        let coefficients = match compose_univariate_polynomial_linear_fractional(
            parameter.polynomial().coefficients(),
            &Real::one(),
            &-offset.clone(),
            &Real::zero(),
            scale,
            strict.predicate_policy(),
        ) {
            Some(coefficients) => coefficients,
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        };
        let polynomial = decided!(
            BezierParameterPolynomial::try_new_power_basis_with_policy(coefficients, &strict,)?,
            Ok
        );
        let first = scale * parameter.interval().start() + offset;
        let second = scale * parameter.interval().end() + offset;
        let interval = match scale_sign {
            RealSign::Positive => BezierParameterInterval {
                start: first,
                end: second,
            },
            RealSign::Negative => BezierParameterInterval {
                start: second,
                end: first,
            },
            RealSign::Zero => unreachable!(),
        };
        let mapped = BezierAlgebraicParameter2::from_certified_projective_image(
            polynomial,
            interval,
            parameter,
            [offset.clone(), scale.clone()],
            [Real::one(), Real::zero()],
        );
        Ok(Classification::Decided(Self::Algebraic(mapped)))
    }

    /// Applies a finite projective image while retaining selected-root evidence.
    ///
    /// Coefficients are in ascending power order. The denominator must be
    /// certified nonzero at this parameter; a pole or unresolved proof returns
    /// a typed error. This check also applies to constant ratios. Each midpoint
    /// used to separate a coprime denominator from the selected root consumes
    /// a shared root refinement. A denied refinement blocks the image.
    /// A constant image may return an exact scalar. No cached root-count or
    /// sign claim supplied by a caller is accepted.
    pub fn projective_image(
        &self,
        numerator: &[Real; 2],
        denominator: &[Real; 2],
    ) -> crate::ExactCurveResult<Self> {
        self.projective_image_unbounded(numerator, denominator, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Evaluation,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided(crate::CurveOperation2::Evaluation, value)
            })
    }

    /// Transports a finite scalar through a projective chart. The original
    /// singleton selects the image; refining away a chart pole and composing
    /// its polynomial preserves that identity without isolating all images.
    pub(crate) fn projective_image_unbounded(
        &self,
        numerator: &[Real; 2],
        denominator: &[Real; 2],
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        policy.strict_predicate_pass(|| {
            match signed_coefficients_at_parameter(denominator, self, policy)? {
                Classification::Decided(RealSign::Zero) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                Classification::Decided(_) => {}
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
            let map = |value: &Real| -> CurveResult<Real> {
                ((&numerator[0] + &numerator[1] * value)
                    / (&denominator[0] + &denominator[1] * value))
                    .map_err(CurveError::from)
            };
            if let Self::Exact(value) = self {
                return Ok(Classification::Decided(Self::Exact(map(value)?)));
            }
            let determinant = &numerator[1] * &denominator[0] - &numerator[0] * &denominator[1];
            let orientation = match real_sign(&determinant, policy) {
                Some(RealSign::Zero) => {
                    for index in [0, 1] {
                        if matches!(
                            real_sign(&denominator[index], policy),
                            Some(RealSign::Positive | RealSign::Negative)
                        ) {
                            return Ok(Classification::Decided(Self::Exact(
                                (&numerator[index] / &denominator[index])?,
                            )));
                        }
                    }
                    return Ok(Classification::Uncertain(UncertaintyReason::RealSign));
                }
                Some(sign) => sign,
                None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
            };
            if denominator[1].zero_status() == hyperreal::ZeroKnowledge::Zero {
                return self.affine_image_unbounded(
                    &(&numerator[1] / &denominator[0])?,
                    &(&numerator[0] / &denominator[0])?,
                    policy,
                );
            }
            let mut refined = self.clone();
            let parameter = loop {
                let Self::Algebraic(parameter) = &refined else {
                    let Self::Exact(value) = &refined else {
                        unreachable!()
                    };
                    return Ok(Classification::Decided(Self::Exact(map(value)?)));
                };
                let lower = real_sign(
                    &Real::eval_poly(denominator, parameter.interval().start()),
                    policy,
                );
                let upper = real_sign(
                    &Real::eval_poly(denominator, parameter.interval().end()),
                    policy,
                );
                if matches!(lower, Some(RealSign::Positive | RealSign::Negative)) && lower == upper
                {
                    break parameter;
                }
                let next = decided!(refined.clone().refined_isolating_interval(1, policy)?, Ok);
                if next == refined {
                    return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
                }
                refined = next;
            };
            let Some(coefficients) = compose_univariate_polynomial_linear_fractional(
                parameter.polynomial().coefficients(),
                &-denominator[0].clone(),
                &numerator[0],
                &denominator[1],
                &-numerator[1].clone(),
                policy.predicate_policy(),
            ) else {
                return Ok(Classification::Uncertain(UncertaintyReason::RealSign));
            };
            let polynomial = decided!(
                BezierParameterPolynomial::try_new_power_basis_with_policy(coefficients, policy,)?,
                Ok
            );
            let first = map(parameter.interval().start())?;
            let second = map(parameter.interval().end())?;
            let (start, end) = if orientation == RealSign::Positive {
                (first, second)
            } else {
                (second, first)
            };
            let mapped = BezierAlgebraicParameter2::from_certified_projective_image(
                polynomial,
                BezierParameterInterval { start, end },
                parameter,
                numerator.clone(),
                denominator.clone(),
            );
            Ok(Classification::Decided(Self::Algebraic(mapped)))
        })
    }

    /// Maps an exterior parameter on the ray incident to `anchor` back into
    /// the compact coordinate used by [`BezierParameterPolynomial::isolate_incident_ray_roots`].
    ///
    /// For `direction_sign = +/-1`, the exact inverse of
    /// `t = anchor + direction_sign*x/(1-x)` is
    /// `x = (t-anchor)/(t-anchor+direction_sign)`. The input is already
    /// certified to lie on that open ray, so its denominator cannot vanish.
    /// Algebraic inputs retain an exact transformed polynomial and isolator;
    /// no floating approximation becomes construction evidence.
    pub(crate) fn incident_ray_compact_parameter(
        &self,
        anchor: &Real,
        direction: BezierParameterRayDirection2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        let direction_sign = match direction {
            BezierParameterRayDirection2::Decreasing => -Real::one(),
            BezierParameterRayDirection2::Increasing => Real::one(),
        };
        let mapped = decided!(
            self.projective_image_unbounded(
                &[-anchor.clone(), Real::one()],
                &[direction_sign - anchor, Real::one()],
                policy,
            )?,
            Ok
        );
        for (bound, outside) in [
            (Real::zero(), Ordering::Less),
            (Real::one(), Ordering::Greater),
        ] {
            match mapped.cmp_by_refinement_with_policy(&Self::Exact(bound), policy)? {
                Classification::Decided(order) if order == outside => {
                    return Err(CurveError::InvalidBezierParameter);
                }
                Classification::Decided(_) => {}
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
        }
        Ok(Classification::Decided(mapped))
    }

    /// Maps a compact incident-ray coordinate back to its original affine
    /// parameter while retaining exact algebraic evidence.
    pub(crate) fn incident_ray_parameter(
        &self,
        anchor: &Real,
        direction: BezierParameterRayDirection2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        let direction_sign = match direction {
            BezierParameterRayDirection2::Decreasing => -Real::one(),
            BezierParameterRayDirection2::Increasing => Real::one(),
        };
        self.projective_image_unbounded(
            &[anchor.clone(), direction_sign - anchor],
            &[Real::one(), -Real::one()],
            policy,
        )
    }

    /// Promotes an algebraic parameter that has a represented exact scalar value.
    ///
    /// Linear exact-`Real` quotients and reconstructed rational roots are
    /// promoted only after exact polynomial replay. Other roots whose exact
    /// value is not materialized remain algebraic. Shared work refusal
    /// also blocks promotion of a directly represented parameter.
    pub fn promote_represented_exact_point(self) -> crate::ExactCurveResult<Self> {
        self.promote_represented_exact_point_with_policy(&crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Construction,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided(crate::CurveOperation2::Construction, value)
            })
    }

    /// [`Self::promote_represented_exact_point`] under an explicit predicate policy.
    pub(crate) fn promote_represented_exact_point_with_policy(
        self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        match self {
            Self::Exact(_) => Ok(crate::policy::decided_after_work(self)),
            Self::Algebraic(parameter) => {
                match parameter.represented_exact_point_with_policy(policy)? {
                    Classification::Decided(Some(root)) => {
                        Ok(Classification::Decided(Self::Exact(root)))
                    }
                    Classification::Decided(None) => {
                        Ok(Classification::Decided(Self::Algebraic(parameter)))
                    }
                    Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
                }
            }
        }
    }

    /// Return the retained isolator or a singleton at a known scalar.
    /// This includes finite exterior values. Denied work blocks either view.
    pub fn known_interval(&self) -> crate::ExactCurveResult<BezierParameterInterval> {
        self.known_interval_with_policy(&crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Evaluation,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided(crate::CurveOperation2::Evaluation, value)
            })
    }

    /// [`Self::known_interval`] under an explicit predicate policy.
    pub(crate) fn known_interval_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierParameterInterval>> {
        crate::policy::classify_result_with_work(|| {
            // Internal incident charts may carry finite values outside [0, 1].
            // An enclosure query preserves them without reapplying the authored
            // domain, and an already proved scalar needs no further isolation.
            if let Some(value) = self.scalar() {
                return BezierParameterInterval::try_new_with_policy(
                    value.clone(),
                    value.clone(),
                    policy,
                );
            }
            let Self::Algebraic(value) = self else {
                unreachable!("an exact parameter always has a scalar view");
            };
            Ok(Classification::Decided(value.interval().clone()))
        })
    }

    /// Constructs an exact scalar strictly between these parameters.
    /// The scalar need not have a rational payload.
    pub(crate) fn strict_scalar_between(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Real>> {
        let left = decided!(self.known_interval_with_policy(policy)?, Ok);
        let right = decided!(other.known_interval_with_policy(policy)?, Ok);
        if compare_reals(left.end(), right.start(), policy) == Some(Ordering::Less) {
            return Ok(Classification::Decided(scalar_in_open_interval(
                left.end(),
                right.start(),
            )));
        }
        match self.cmp_by_refinement_with_policy(other, policy)? {
            Classification::Decided(Ordering::Less) => {}
            Classification::Decided(Ordering::Equal | Ordering::Greater) => {
                return Err(CurveError::InvalidBezierRange);
            }
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
        strict_scalar_between_known_order(self, other, policy)
    }

    /// Constructs an exact scalar between parameters already known to be
    /// strictly ordered, retaining their root owners during refinement.
    pub(crate) fn strict_scalar_between_ordered(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Real>> {
        let left = decided!(self.known_interval_with_policy(policy)?, Ok);
        let right = decided!(other.known_interval_with_policy(policy)?, Ok);
        if compare_reals(left.end(), right.start(), policy) == Some(Ordering::Less) {
            return Ok(Classification::Decided(scalar_in_open_interval(
                left.end(),
                right.start(),
            )));
        }
        let mut left_refinement = BezierParameterRefinement2::new(self, policy);
        let mut right_refinement = BezierParameterRefinement2::new(other, policy);
        for refinement_steps in [1, 2, 4, 8] {
            let refined_left = decided!(left_refinement.refine_to(refinement_steps)?, Ok);
            decided!(crate::policy::decided_after_work(()), Ok);
            let refined_right = decided!(right_refinement.refine_to(refinement_steps)?, Ok);
            let Some(left) = decided!(
                crate::policy::optional_predicate(refined_left.known_interval_with_policy(policy)?),
                Ok
            ) else {
                continue;
            };
            let Some(right) = decided!(
                crate::policy::optional_predicate(
                    refined_right.known_interval_with_policy(policy)?
                ),
                Ok
            ) else {
                continue;
            };
            if compare_reals(left.end(), right.start(), policy) == Some(Ordering::Less) {
                return Ok(Classification::Decided(scalar_in_open_interval(
                    left.end(),
                    right.start(),
                )));
            }
        }
        strict_scalar_between_known_order(
            &left_refinement.parameter,
            &right_refinement.parameter,
            policy,
        )
    }
}

/// Form the ascending powers of `p(1−t)` by Horner substitution. The
/// source polynomial must be nonempty. Preserve all coefficient slots.
/// Reserve the final row once before the first Horner step.
fn unit_complement_power_coefficients(coefficients: &[Real]) -> CurveResult<Vec<Real>> {
    let mut transformed =
        crate::storage::require_slots(crate::storage::workspace(coefficients.len()))?;
    transformed.push(
        coefficients
            .last()
            .expect("a Bezier parameter polynomial is nonempty")
            .clone(),
    );
    for coefficient in coefficients[..coefficients.len() - 1].iter().rev() {
        let previous_len = transformed.len();
        transformed.push(-transformed[previous_len - 1].clone());
        for power in (1..previous_len).rev() {
            transformed[power] = &transformed[power] - &transformed[power - 1];
        }
        transformed[0] += coefficient;
    }
    Ok(transformed)
}

/// Separate two strictly ordered parameters using the inner ends of their
/// brackets. Progress by either owner can suffice. Stop on resource refusal
/// or when neither owner can refine further.
fn strict_scalar_between_known_order(
    left_parameter: &BezierParameter2,
    right_parameter: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<Real>> {
    let mut left = RefinedParameter::from_parameter(left_parameter);
    let mut right = RefinedParameter::from_parameter(right_parameter);
    loop {
        decided!(crate::policy::decided_after_work(()), Ok);
        let (_, left_end) = left.bounds();
        let (right_start, _) = right.bounds();
        if compare_reals(left_end, right_start, policy) == Some(Ordering::Less) {
            return Ok(Classification::Decided(scalar_in_open_interval(
                left_end,
                right_start,
            )));
        }
        // Overlapping isolators do not make either original bound an
        // interior point. Refine both owners, retaining any usable progress
        // even when the other owner's next proof is unavailable.
        let mut progressed = false;
        let mut uncertainty = UncertaintyReason::Ordering;
        for parameter in [&mut left, &mut right] {
            match crate::policy::classification_after_work(parameter.refine_once(policy)?) {
                Classification::Decided(refined) => progressed |= refined,
                Classification::Uncertain(reason) if reason.is_resource_failure() => {
                    return Ok(Classification::Uncertain(reason));
                }
                Classification::Uncertain(reason) => uncertainty = reason,
            }
        }
        if !progressed {
            return Ok(Classification::Uncertain(uncertainty));
        }
    }
}

impl BezierParameter2 {
    /// Import a solver-selected root as a parameter on the closed unit segment.
    /// A point is admitted by its exact value. A wider isolator retains its
    /// polynomial after removing factors at the partition’s excluded lower end.
    pub(crate) fn from_algebraic_root_representation(
        representation: &AlgebraicRootRepresentation,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        Self::from_algebraic_root_representation_with_domain(representation, true, policy)
    }

    /// Retains a finite algebraic parameter without imposing the authored
    /// Bezier segment domain. Incident-cell corner operations use this after a
    /// separate exact pole/regularity certificate has selected the affine
    /// continuation containing the authored endpoint.
    pub(crate) fn from_algebraic_root_representation_unbounded(
        representation: &AlgebraicRootRepresentation,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        Self::from_algebraic_root_representation_with_domain(representation, false, policy)
    }

    /// Replay local source evidence before publishing a point or transporting
    /// a singleton isolator. A collapsed, upstream-isolated interval selects
    /// its endpoint. Solver replay rejects a contradictory point equation.
    /// The bounded import also checks membership in the authored unit domain.
    fn from_algebraic_root_representation_with_domain(
        representation: &AlgebraicRootRepresentation,
        unit_domain: bool,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        let admit_exact = |value: Real, policy: &CurveContext| {
            if unit_domain {
                match in_closed_unit_interval(&value, policy) {
                    Some(true) => {}
                    Some(false) => return Err(CurveError::InvalidBezierParameter),
                    None => return Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
                }
            }
            Ok(Classification::Decided(Self::Exact(value)))
        };
        if !representation.has_valid_local_evidence() {
            return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
        }
        if let Some(exact) = representation.exact_point_witness() {
            return admit_exact(exact.clone(), policy);
        }
        if representation.interval.lower == representation.interval.upper {
            return admit_exact(representation.interval.lower.clone(), policy);
        }
        // Solver intervals own (lower, upper], while native isolators keep
        // endpoint roots separate from their defining polynomial. Preserve an
        // owned upper endpoint directly; remove only certified factors at the
        // excluded lower endpoint. The selected root and its coefficient
        // field are unchanged, and decreasing charts can then transport the
        // endpoint-free isolator without reversing an ownership convention.
        let strict = policy.strict_counterpart();
        let coefficients = representation.polynomial_coefficients.clone();
        match real_sign(
            &Real::eval_poly(&coefficients, &representation.interval.upper),
            &strict,
        ) {
            Some(RealSign::Zero) => {
                let exact = representation.interval.upper.clone();
                return admit_exact(exact, &strict);
            }
            Some(RealSign::Positive | RealSign::Negative) => {}
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        }
        let polynomial = decided!(
            BezierParameterPolynomial::try_new_power_basis_with_policy(coefficients, &strict,)?,
            Ok
        );
        let polynomial = decided!(
            polynomial.without_roots_at(&[&representation.interval.lower], &strict)?,
            Ok
        );
        if let [constant, slope] = polynomial.coefficients() {
            // The retained singleton and nonzero leading coefficient already
            // identify this unique quotient, over any exact Real field.
            let exact = (-constant / slope)?;
            return admit_exact(exact, &strict);
        }
        if unit_domain {
            let in_start = in_closed_unit_interval(&representation.interval.lower, policy);
            let in_end = in_closed_unit_interval(&representation.interval.upper, policy);
            match (in_start, in_end) {
                (Some(false), _) | (_, Some(false)) => {
                    return Err(CurveError::InvalidBezierParameter);
                }
                (Some(true), Some(true)) => {}
                _ => return Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
            }
        }
        let interval = decided!(
            BezierParameterInterval::try_new_with_policy(
                representation.interval.lower.clone(),
                representation.interval.upper.clone(),
                policy,
            )?,
            Ok
        );
        Ok(Classification::Decided(Self::Algebraic(
            BezierAlgebraicParameter2::from_certified_singleton(polynomial, interval),
        )))
    }

    /// Bisect a native singleton, retaining its defining relation until a
    /// midpoint proves the root exactly. A learned scalar does not replace
    /// the isolator. Zero steps and exact inputs need no subdivisions.
    ///
    /// Denied work or storage stops the attempt, including on a warm chain.
    /// An undecided step returns its reason and inconsistent isolator
    /// evidence returns an error. No partial bracket is published.
    pub(crate) fn refined_isolating_interval(
        self,
        max_refinement_steps: usize,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        crate::policy::classify_result_with_work(|| {
            if max_refinement_steps == 0 {
                return Ok(Classification::Decided(self));
            }
            let Self::Algebraic(algebraic) = self else {
                return Ok(Classification::Decided(self));
            };
            let shortcut = refine_algebraic_sign_change(&algebraic, max_refinement_steps, policy);
            decided!(crate::policy::decided_after_work(()), Ok);
            if let Some(refined) = shortcut {
                return Ok(Classification::Decided(refined));
            }
            let mut refined = RefinedParameter::Algebraic {
                parameter: &algebraic,
                interval: algebraic.interval().clone(),
                sturm_sequence: algebraic.data.shared.sturm_sequence.get().map(Arc::clone),
                start_variations: None,
            };
            for _ in 0..max_refinement_steps {
                decided!(refined.refine_once(policy)?, Ok);
                if matches!(refined, RefinedParameter::Exact(_)) {
                    break;
                }
            }
            Ok(Classification::Decided(match refined {
                RefinedParameter::Exact(exact) => Self::Exact(exact),
                RefinedParameter::Algebraic { interval, .. } => {
                    Self::Algebraic(algebraic.with_certified_interval(interval))
                }
            }))
        })
    }

    /// Compares available scalar values, then retained bounds. Overlapping bounds
    /// can still prove equality by replaying a candidate in its defining polynomial
    /// or checking a common polynomial root. If distinct roots remain unordered,
    /// this query returns an ordering blocker.
    ///
    /// Algebraic isolators certify that their endpoints are not roots, so two
    /// intervals that only share one endpoint still certify a strict order.
    /// A refused work scope blocks even a structural equality proof.
    pub fn cmp_by_interval(&self, other: &Self) -> crate::ExactCurveResult<Ordering> {
        self.cmp_by_interval_with_policy(other, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Classification,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided(crate::CurveOperation2::Classification, value)
            })
    }

    /// [`Self::cmp_by_interval`] under an explicit predicate policy.
    pub(crate) fn cmp_by_interval_with_policy(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Ordering>> {
        crate::policy::classify_result_with_work(|| {
            if self == other {
                return Ok(Classification::Decided(Ordering::Equal));
            }
            if let (Some(left), Some(right)) = (self.scalar(), other.scalar())
                && let Some(ordering) = compare_reals(left, right, policy)
            {
                return Ok(Classification::Decided(ordering));
            }

            let left = decided!(self.known_interval_with_policy(policy)?, Ok);
            let right = decided!(other.known_interval_with_policy(policy)?, Ok);

            if let Some(ordering) = parameter_interval_order(&left, &right, policy) {
                return Ok(Classification::Decided(ordering));
            }

            match self.same_value(other, policy)? {
                Classification::Decided(true) => {
                    return Ok(Classification::Decided(Ordering::Equal));
                }
                Classification::Decided(false) => {}
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }

            Ok(Classification::Uncertain(UncertaintyReason::Ordering))
        })
    }

    /// Compares parameters by refining overlapping algebraic isolators as needed.
    ///
    /// This first uses the retained intervals and exact equality evidence. When
    /// distinct parameters still have overlapping bounds, it bisects their
    /// singleton isolators. Strict comparison can also certify their difference
    /// or locate a represented scalar inside a refined isolator by Sturm count.
    /// A remaining strict ambiguity returns an ordering blocker. The approximate
    /// policy may consume its 512-step equality terminal. A resource refusal
    /// blocks either policy, including when the order is already known. An
    /// intact budget of zero units can still serve a comparison that needs no charge.
    pub fn cmp_by_refinement(&self, other: &Self) -> crate::ExactCurveResult<Ordering> {
        self.cmp_by_refinement_with_policy(other, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Classification,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided(crate::CurveOperation2::Classification, value)
            })
    }

    /// Compare under an explicit policy. Check the work scope before reusing a scalar
    /// or identity proof. A resource refusal from the strict pass ends the query.
    pub(crate) fn cmp_by_refinement_with_policy(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Ordering>> {
        use crate::policy::{classification_after_work, decided_after_work};
        decided!(decided_after_work(()), Ok);
        let compare = |attempt: &CurveContext| {
            self.cmp_by_refinement_once(other, attempt)
                .map(classification_after_work)
        };
        if policy.permits_approximate_512() {
            let strict = compare(&policy.strict_counterpart())?;
            if strict.is_decided() || strict.is_resource_failure() {
                return Ok(strict);
            }
        }
        compare(policy)
    }

    /// Attempt one policy pass, preferring scalar and disjoint-interval proofs
    /// before common-root tests and the more expensive distinct-root ordering.
    fn cmp_by_refinement_once(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Ordering>> {
        use crate::policy::{classification_after_work, optional_predicate};
        if self == other {
            return Ok(Classification::Decided(Ordering::Equal));
        }
        if let (Some(left), Some(right)) = (self.scalar(), other.scalar())
            && let Some(ordering) = compare_reals(left, right, policy)
        {
            return Ok(Classification::Decided(ordering));
        }
        let left = decided!(self.known_interval_with_policy(policy)?, Ok);
        let right = decided!(other.known_interval_with_policy(policy)?, Ok);
        if let Some(ordering) = parameter_interval_order(&left, &right, policy) {
            return Ok(Classification::Decided(ordering));
        }

        // Distinct construction roots are much more common than equal values
        // represented by different polynomials. First bisect simple
        // sign-changing isolators without constructing either polynomial's
        // Sturm sequence or their GCD; retain the equality machinery below as
        // the authoritative fallback when intervals continue to overlap.
        let mut left_refinement = BezierParameterRefinement2::new(self, policy);
        let mut right_refinement = BezierParameterRefinement2::new(other, policy);
        for steps in [1, 3, 7, 15, 31] {
            let refined_left = decided!(left_refinement.refine_to(steps)?, Ok);
            let refined_right = decided!(right_refinement.refine_to(steps)?, Ok);
            if hypersolve::work_budget::exhaustion().is_some() {
                return Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted,
                ));
            }
            if let (Some(left), Some(right)) = (refined_left.scalar(), refined_right.scalar())
                && let Some(ordering) = compare_reals(left, right, policy)
            {
                return Ok(Classification::Decided(ordering));
            }
            let Some(left) = decided!(
                optional_predicate(refined_left.known_interval_with_policy(policy)?),
                Ok
            ) else {
                continue;
            };
            let Some(right) = decided!(
                optional_predicate(refined_right.known_interval_with_policy(policy)?),
                Ok
            ) else {
                continue;
            };
            if let Some(ordering) = parameter_interval_order(&left, &right, policy) {
                return Ok(Classification::Decided(ordering));
            }
        }
        match classification_after_work(self.same_value(other, policy)?) {
            Classification::Decided(true) => Ok(Classification::Decided(Ordering::Equal)),
            Classification::Decided(false) => compare_distinct_parameters(self, other, policy),
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                Ok(Classification::Uncertain(reason))
            }
            Classification::Uncertain(reason) => {
                if let Some(ordering) = decided!(
                    compare_parameters_by_exact_difference(self, other, None, None, policy),
                    Ok
                ) {
                    Ok(Classification::Decided(ordering))
                } else {
                    Ok(Classification::Uncertain(reason))
                }
            }
        }
    }

    /// Decide parameter equality from shared ownership, scalar comparisons,
    /// polynomial incidence or a common root in the overlapping brackets.
    /// A certified scalar witness is retained on its algebraic owner.
    pub(crate) fn same_value(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        use crate::policy::{classification_after_work, decided_after_work};
        decided!(decided_after_work(()), Ok);
        self.same_value_in_scope(other, policy)
            .map(classification_after_work)
    }

    /// Compare selected values within an admitted scope. Only strict equality
    /// of an exact scalar with the selected polynomial root can install its witness.
    fn same_value_in_scope(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        if matches!(
            (self, other),
            (Self::Algebraic(left), Self::Algebraic(right))
                if Arc::ptr_eq(&left.data.shared, &right.data.shared)
        ) || self == other
        {
            return Ok(Classification::Decided(true));
        }
        if let (Some(left), Some(right)) = (self.scalar(), other.scalar())
            && let Some(ordering) = compare_reals(left, right, policy)
        {
            return Ok(Classification::Decided(ordering.is_eq()));
        }
        match (self, other) {
            (Self::Exact(left), Self::Exact(right)) => compare_reals(left, right, policy)
                .map(|ordering| Classification::Decided(ordering.is_eq()))
                .map(Ok)
                .unwrap_or_else(|| Ok(Classification::Uncertain(UncertaintyReason::Ordering))),
            (Self::Exact(exact), Self::Algebraic(algebraic))
            | (Self::Algebraic(algebraic), Self::Exact(exact)) => {
                let compare = |attempt: &CurveContext| {
                    let interval = algebraic.interval();
                    let lower = compare_reals(exact, interval.start(), attempt);
                    let upper = compare_reals(exact, interval.end(), attempt);
                    match (lower, upper) {
                        (Some(Ordering::Less), _) | (_, Some(Ordering::Greater)) => {
                            Classification::Decided(false)
                        }
                        (Some(_), Some(_)) => {
                            match real_sign(&algebraic.polynomial().evaluate(exact), attempt) {
                                Some(RealSign::Zero) => Classification::Decided(true),
                                Some(_) => Classification::Decided(false),
                                None => Classification::Uncertain(UncertaintyReason::RealSign),
                            }
                        }
                        _ => Classification::Uncertain(UncertaintyReason::Ordering),
                    }
                };
                let certified =
                    crate::policy::classification_after_work(compare(&policy.strict_counterpart()));
                if certified == Classification::Decided(true) {
                    let _ = algebraic
                        .data
                        .shared
                        .represented_exact_point
                        .set(exact.clone());
                }
                if certified.is_decided()
                    || certified.is_resource_failure()
                    || !policy.permits_approximate_512()
                {
                    Ok(certified)
                } else {
                    Ok(compare(policy))
                }
            }
            (Self::Algebraic(left), Self::Algebraic(right)) => {
                let start = match compare_reals(
                    left.interval().start(),
                    right.interval().start(),
                    policy,
                ) {
                    Some(Ordering::Less) => right.interval().start().clone(),
                    Some(_) => left.interval().start().clone(),
                    None => return Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
                };
                let end = match compare_reals(left.interval().end(), right.interval().end(), policy)
                {
                    Some(Ordering::Greater) => right.interval().end().clone(),
                    Some(_) => left.interval().end().clone(),
                    None => return Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
                };
                match compare_reals(&start, &end, policy) {
                    Some(Ordering::Greater | Ordering::Equal) => {
                        return Ok(Classification::Decided(false));
                    }
                    Some(Ordering::Less) => {}
                    None => return Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
                }
                let gcd = match left
                    .polynomial()
                    .greatest_common_divisor_with_policy(right.polynomial(), policy)?
                {
                    Classification::Decided(Some(gcd)) => gcd,
                    Classification::Decided(None) => {
                        return Ok(Classification::Decided(false));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                };
                let interval = decided!(
                    BezierParameterInterval::try_new_with_policy(start, end, policy)?,
                    Ok
                );
                match gcd.root_count_in_interval_with_policy(&interval, policy)? {
                    Classification::Decided(0) => Ok(Classification::Decided(false)),
                    Classification::Decided(1) => Ok(Classification::Decided(true)),
                    Classification::Decided(_) => {
                        Ok(Classification::Uncertain(UncertaintyReason::Ordering))
                    }
                    Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
                }
            }
        }
    }
}

/// Compare two point witnesses directly or order selected roots by separated
/// brackets. A proper isolator selects an interior root, so a shared bracket
/// endpoint also suffices when at least one bracket is proper. Overlap or an
/// unresolved bound comparison can leave the order unknown.
fn parameter_interval_order(
    left: &BezierParameterInterval,
    right: &BezierParameterInterval,
    policy: &CurveContext,
) -> Option<Ordering> {
    // A retained scalar witness collapses its enclosure to one point. Two
    // such enclosures can coincide, including if another query learned the
    // witness after a caller's earlier scalar-view check.
    if left.start() == left.end() && right.start() == right.end() {
        return compare_reals(left.start(), right.start(), policy);
    }
    if matches!(
        compare_reals(left.end(), right.start(), policy),
        Some(Ordering::Less | Ordering::Equal)
    ) {
        return Some(Ordering::Less);
    }
    matches!(
        compare_reals(right.end(), left.start(), policy),
        Some(Ordering::Less | Ordering::Equal)
    )
    .then_some(Ordering::Greater)
}

impl<'a> BezierParameterRefinement2<'a> {
    /// Retain the initial bracket for the first request without performing refinement.
    pub(crate) fn new(parameter: &BezierParameter2, policy: &'a CurveContext) -> Self {
        Self {
            parameter: parameter.clone(),
            completed_steps: 0,
            policy,
        }
    }

    /// Advance to a cumulative depth and borrow the committed selection.
    /// A smaller request reuses it. An invalid or undecided step leaves
    /// the prior bracket and completed depth available for a fresh retry.
    /// A denied scope cannot consume even a cached result.
    pub(crate) fn refine_to(
        &mut self,
        target_steps: usize,
    ) -> CurveResult<Classification<&BezierParameter2>> {
        decided!(crate::policy::decided_after_work(()), Ok);
        let additional_steps = target_steps.saturating_sub(self.completed_steps);
        if additional_steps != 0 {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "bezier-parameter-refinement",
                "advance",
            );
            let refined = decided!(
                self.parameter
                    .clone()
                    .refined_isolating_interval(additional_steps, self.policy)?,
                Ok
            );
            let progressed = refined.scalar().is_some() || refined != self.parameter;
            decided!(crate::policy::decided_after_work(()), Ok);
            self.parameter = refined;
            if progressed {
                self.completed_steps = target_steps;
            }
        }
        Ok(Classification::Decided(&self.parameter))
    }
}

/// Signs a Real-coefficient power-basis polynomial at one retained parameter.
///
/// A strict sign on the retained interval precedes algebraic normalization
/// and selected-root replay. Difficult signs and equality retain their exact
/// algebraic authority; progressive interval refinement is a fallback. All
/// exact paths run before an `APPROXIMATE_512` terminal is permitted. An empty
/// slice denotes the zero polynomial. An enclosing work denial is terminal,
/// including when the retained interval already establishes a sign.
pub(crate) fn signed_coefficients_at_parameter(
    coefficients: &[Real],
    parameter: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    if work_budget::exhaustion().is_some() {
        return Ok(Classification::Uncertain(
            UncertaintyReason::BudgetExhausted,
        ));
    }
    let strict_policy = policy.strict_counterpart();
    if let Some(sign) =
        strict_coefficients_sign_on_parameter_interval(coefficients, parameter, &strict_policy)?
    {
        if sign == RealSign::Zero {
            retain_linear_zero_witness(coefficients, parameter, &strict_policy);
        }
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "algebraic-parameter-sign",
            "retained-interval-sign",
        );
        return Ok(Classification::Decided(sign));
    }
    let direct = crate::policy::classification_after_work(polynomial_sign_by_algebraic_replay(
        coefficients,
        parameter,
        &strict_policy,
    )?);
    if direct.is_decided() || direct.is_resource_failure() {
        if direct == Classification::Decided(RealSign::Zero) {
            retain_linear_zero_witness(coefficients, parameter, &strict_policy);
        }
        return Ok(direct);
    }
    if let Some(sign) = decided!(
        strict_polynomial_sign_on_refined_parameter_interval(
            coefficients,
            parameter,
            &strict_policy
        )?,
        Ok
    ) {
        if sign == RealSign::Zero {
            retain_linear_zero_witness(coefficients, parameter, &strict_policy);
        }
        return Ok(Classification::Decided(sign));
    }
    if policy.permits_approximate_512() {
        let approximate = crate::policy::classification_after_work(
            polynomial_sign_by_algebraic_replay(coefficients, parameter, policy)?,
        );
        if approximate.is_decided() || approximate.is_resource_failure() {
            return Ok(approximate);
        }
        if let Some(sign) = decided!(
            strict_polynomial_sign_on_refined_parameter_interval(coefficients, parameter, policy)?,
            Ok
        ) {
            return Ok(Classification::Decided(sign));
        }
        return Ok(approximate);
    }
    Ok(direct)
}

/// The caller has proved this query zero under STRICT. Only a genuinely
/// linear equation supplies a scalar witness; approximate trailing zeros
/// cannot change its degree. Failure to construct the optional quotient does
/// not invalidate the existing zero certificate.
fn retain_linear_zero_witness(
    coefficients: &[Real],
    parameter: &BezierParameter2,
    strict: &CurveContext,
) {
    let BezierParameter2::Algebraic(parameter) = parameter else {
        return;
    };
    if parameter.scalar().is_some() {
        return;
    }
    let [constant, slope, higher @ ..] = coefficients else {
        return;
    };
    if !higher.iter().all(Real::definitely_zero)
        || !matches!(
            real_sign(slope, strict),
            Some(RealSign::Positive | RealSign::Negative)
        )
    {
        return;
    }
    if let Ok(root) = -constant / slope {
        let _ = parameter.data.shared.represented_exact_point.set(root);
    }
}

/// Defining-polynomial degree from which rational filter signs try the
/// modular coprimality certificate before the Sturm-Tarski chain.
const MODULAR_FIRST_DEFINING_DEGREE: usize = 16;

/// Bisection steps spent separating a filter certified coprime to the
/// selected parameter's defining polynomial before the Sturm-Tarski chain.
const COPRIME_FILTER_REFINEMENT_STEPS: usize = 4096;

/// Signs a filter certified nonzero at a selected root by bisecting a local
/// copy of the root's isolator on the defining polynomial's sign change and
/// enclosing the filter over each bracket. The retained parameter is not
/// refined, so it builds no Sturm sequence of its own. `None` when the
/// isolator lacks a strict sign change or the local search reaches its cap.
/// Each midpoint costs one shared refinement. Its refusal stops sign replay.
fn coprime_filter_sign_by_bisection(
    coefficients: &[Real],
    defining: &[Real],
    interval: &BezierParameterInterval,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<RealSign>>> {
    let sign_at = |point: &Real| real_sign(&Real::eval_poly(defining, point), policy);
    let mut lower = interval.start().clone();
    let mut upper = interval.end().clone();
    let (Some(lower_sign), Some(upper_sign)) = (sign_at(&lower), sign_at(&upper)) else {
        return Ok(Classification::Decided(None));
    };
    if lower_sign == RealSign::Zero || upper_sign == RealSign::Zero || lower_sign == upper_sign {
        return Ok(Classification::Decided(None));
    }
    let enclosure_sign = |lower: &Real, upper: &Real| -> CurveResult<Option<RealSign>> {
        if let Some(sign) = rational_horner_interval_strict_sign(coefficients, lower, upper) {
            return Ok(Some(sign));
        }
        interval_strict_bernstein_sign(coefficients, lower, upper, policy)
    };
    let mut completed = 0_usize;
    let mut target = 8_usize;
    while target <= COPRIME_FILTER_REFINEMENT_STEPS {
        while completed < target {
            if work_budget::consume(WorkKind::RootRefinement, 1).is_err() {
                return Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted,
                ));
            }
            let midpoint = Real::average_pair(&lower, &upper);
            match sign_at(&midpoint) {
                Some(RealSign::Zero) => {
                    return Ok(Classification::Decided(real_sign(
                        &Real::eval_poly(coefficients, &midpoint),
                        policy,
                    )));
                }
                Some(sign) if sign == lower_sign => lower = midpoint,
                Some(_) => upper = midpoint,
                None => return Ok(Classification::Decided(None)),
            }
            completed += 1;
        }
        if let Some(sign) = enclosure_sign(&lower, &upper)? {
            return Ok(Classification::Decided(Some(sign)));
        }
        target *= 2;
    }
    Ok(Classification::Decided(None))
}

/// Sign the query in the retained root’s algebraic field. Rational coprimality can
/// justify sign separation by bisection. A common root requires an exact zero
/// proof. The isolating bracket identifies which root participates in either test.
/// A refused modular row stops before either fallback.
fn polynomial_sign_by_algebraic_replay(
    coefficients: &[Real],
    parameter: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    let filter = match BezierParameterPolynomial::try_new_power_basis_with_policy(
        decided!(crate::storage::copy(coefficients), Ok),
        policy,
    ) {
        Ok(Classification::Decided(polynomial)) => polynomial,
        Err(CurveError::InvalidBezierPolynomial) => {
            return Ok(Classification::Decided(RealSign::Zero));
        }
        Ok(Classification::Uncertain(reason)) => {
            return Ok(Classification::Uncertain(reason));
        }
        Err(error) => return Err(error),
    };
    let algebraic = match parameter {
        BezierParameter2::Exact(parameter) => {
            return match real_sign(&filter.evaluate(parameter), policy) {
                Some(sign) => Ok(Classification::Decided(sign)),
                None => Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
            };
        }
        BezierParameter2::Algebraic(parameter) => parameter,
    };
    // A rational square root keeps its nested quadratic coefficients in the
    // scalar tower. That decides exact cancellations before a new Sturm
    // sequence treats an expanded zero as an undecided coefficient sign.
    if let Some(sign) = rational_square_root_polynomial_sign(coefficients, algebraic) {
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "algebraic-parameter-sign",
            "rational-square-root-tower",
        );
        return Ok(Classification::Decided(sign));
    }
    // The parameter already owns a singleton certificate. Sign its image
    // through Hypersolve before isolating the roots of a new filter: nearby
    // filter roots need not force refinement of this selected parameter.
    let interval = algebraic.interval();
    // A Sturm-Tarski chain over the parameter's defining polynomial grows
    // with that polynomial's degree. When it is much larger than the filter,
    // the common-divisor zero test and the filter's own Sturm exclusion
    // below are the cheaper exact route.
    let defining_dominates =
        algebraic.polynomial().coefficients().len() > 2 * filter.coefficients().len();
    // Exact rational inputs admit a modular coprimality certificate. A filter
    // coprime to the defining polynomial is nonzero at the selected root, so
    // refining the root until a retained-interval enclosure separates must
    // succeed; this replaces a Sturm-Tarski chain whose remainders grow with
    // both degrees. A likely common factor goes to the exact GCD first.
    // Small chains are already cheap; the certificate and bisection only
    // pay for themselves once the defining polynomial is large.
    let rational_inputs = algebraic.polynomial().coefficients().len()
        > MODULAR_FIRST_DEFINING_DEGREE
        && algebraic
            .polynomial()
            .coefficients()
            .iter()
            .chain(filter.coefficients())
            .all(|coefficient| coefficient.exact_rational_ref().is_some());
    let modular = rational_inputs.then(|| {
        hypersolve::modular_gcd::univariate_polynomials_modular_coprimality(
            algebraic.polynomial().coefficients(),
            filter.coefficients(),
        )
    });
    if modular == Some(hypersolve::ModularCoprimality::StorageUnavailable) {
        return Ok(Classification::Uncertain(
            UncertaintyReason::StorageUnavailable,
        ));
    }
    if modular == Some(hypersolve::modular_gcd::ModularCoprimality::Coprime)
        && let Some(sign) = decided!(
            coprime_filter_sign_by_bisection(
                coefficients,
                algebraic.polynomial().coefficients(),
                algebraic.interval(),
                &policy.strict_counterpart(),
            )?,
            Ok
        )
    {
        return Ok(Classification::Decided(sign));
    }
    if !defining_dominates
        && modular != Some(hypersolve::modular_gcd::ModularCoprimality::CommonFactorLikely)
        && let Some(sign) = hypersolve::sign_at_selected_root(
            algebraic.polynomial().coefficients(),
            filter.coefficients(),
            &hypersolve::IsolatedRootInterval {
                lower: interval.start().clone(),
                upper: interval.end().clone(),
                exact_root: None,
                distinct_root_count: 1,
            },
        )
    {
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "algebraic-parameter-sign",
            "retained-singleton-query",
        );
        return Ok(Classification::Decided(match sign {
            Ordering::Less => RealSign::Negative,
            Ordering::Equal => RealSign::Zero,
            Ordering::Greater => RealSign::Positive,
        }));
    }
    match algebraic
        .polynomial()
        .greatest_common_divisor_with_policy(&filter, policy)?
    {
        Classification::Decided(Some(common)) => {
            match common.root_count_in_interval_with_policy(algebraic.interval(), policy)? {
                Classification::Decided(0) => {}
                Classification::Decided(1) => {
                    return Ok(Classification::Decided(RealSign::Zero));
                }
                Classification::Decided(_) => {
                    return Err(CurveError::InvalidBezierAlgebraicParameter);
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
        Classification::Decided(None) => {}
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    }

    let filter_sequence = decided!(sturm_sequence(filter.coefficients(), policy)?, Ok);
    let mut refined = RefinedParameter::from_parameter(parameter);
    loop {
        let interval = match &refined {
            RefinedParameter::Exact(root) => {
                return Ok(real_sign(&filter.evaluate(root), policy)
                    .map(Classification::Decided)
                    .unwrap_or(Classification::Uncertain(UncertaintyReason::RealSign)));
            }
            RefinedParameter::Algebraic { interval, .. } => interval,
        };
        match filter.root_count_in_interval_with_sequence(interval, &filter_sequence, policy) {
            Ok(Classification::Decided(0)) => {
                return match real_sign(&filter.evaluate(interval.start()), policy) {
                    Some(sign @ (RealSign::Positive | RealSign::Negative)) => {
                        Ok(Classification::Decided(sign))
                    }
                    Some(RealSign::Zero) => Err(CurveError::InvalidBezierAlgebraicParameter),
                    None => Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
                };
            }
            Ok(Classification::Decided(_)) | Err(CurveError::InvalidBezierAlgebraicParameter) => {}
            Ok(Classification::Uncertain(reason)) => {
                return Ok(Classification::Uncertain(reason));
            }
            Err(error) => return Err(error),
        }

        if let Classification::Uncertain(reason) = refined.refine_once(policy)? {
            return Ok(Classification::Uncertain(reason));
        }
    }
}

/// Evaluate the query at the selected root of a rational quadratic with zero
/// linear term. The retained interval selects the sign of the square root.
/// Return no proof when the quadratic, branch or evaluation is unsuitable.
fn rational_square_root_polynomial_sign(
    coefficients: &[Real],
    algebraic: &BezierAlgebraicParameter2,
) -> Option<RealSign> {
    let [constant, linear, leading] = algebraic.polynomial().coefficients() else {
        return None;
    };
    let linear = linear.exact_rational()?;
    if linear.sign() != num::bigint::Sign::NoSign {
        return None;
    }
    let constant = constant.exact_rational()?;
    let leading = leading.exact_rational()?;
    if leading.sign() == num::bigint::Sign::NoSign {
        return None;
    }
    let square = constant.neg() * leading.inverse().ok()?;
    if square.sign() == num::bigint::Sign::Minus {
        return None;
    }
    let positive = rational_square_root_is_positive(algebraic.interval())?;
    Real::sign_polynomial_at_rational_square_root(coefficients, &square, positive)
}

/// Select the nonnegative or negative radical from known endpoint signs.
/// A zero singleton selects the nonnegative radical. A bracket crossing zero
/// leaves the branch unresolved.
fn rational_square_root_is_positive(interval: &BezierParameterInterval) -> Option<bool> {
    match (
        endpoint_real_sign(interval.start())?,
        endpoint_real_sign(interval.end())?,
    ) {
        (RealSign::Positive | RealSign::Zero, RealSign::Positive)
        | (RealSign::Zero, RealSign::Zero) => Some(true),
        (RealSign::Negative, RealSign::Negative | RealSign::Zero) => Some(false),
        _ => None,
    }
}

/// Read the exact rational sign or an existing structural sign of an endpoint.
fn endpoint_real_sign(value: &Real) -> Option<RealSign> {
    if let Some(rational) = value.exact_rational() {
        return Some(match rational.sign() {
            num::bigint::Sign::Minus => RealSign::Negative,
            num::bigint::Sign::NoSign => RealSign::Zero,
            num::bigint::Sign::Plus => RealSign::Positive,
        });
    }
    value.structural_facts().sign
}

/// Look for a separating enclosure on successively refined brackets. The local
/// schedule may finish undecided. A denied shared refinement is terminal.
fn strict_polynomial_sign_on_refined_parameter_interval(
    coefficients: &[Real],
    parameter: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<RealSign>>> {
    // Refinement eventually gives a strict enclosure for every nonzero
    // continuous value. A true zero cannot be misclassified because every
    // Bernstein control would have to acquire the same strict sign.
    let mut refinement = BezierParameterRefinement2::new(parameter, policy);
    for target_steps in [0, 1, 2, 4, 8, 16, 32] {
        let parameter = decided!(refinement.refine_to(target_steps)?, Ok);
        if work_budget::exhaustion().is_some() {
            return Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
        }
        if let Some(sign) =
            strict_coefficients_sign_on_parameter_interval(coefficients, parameter, policy)?
        {
            return Ok(Classification::Decided(Some(sign)));
        }
    }
    Ok(Classification::Decided(None))
}

/// Cold exact sign fallback for algebraic predicates whose Real coefficients
/// share deep computable cancellations.
///
/// On an isolating bracket the selected root is interior. Its Bernstein basis
/// weights are positive there, so zero controls are allowed when every nonzero
/// control has the same certified sign. At a scalar point the sole control
/// is the evaluated polynomial. An all-zero control vector yields no strict sign.
/// Residual replay uses this after algebraic GCD and ordinary Bernstein tests decline.
/// A failed local search returns a decided `None`. A shared work refusal
/// remains a blocker even if the previous bracket would separate the sign.
pub(crate) fn deep_exact_coefficients_sign_at_parameter(
    coefficients: &[Real],
    parameter: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<RealSign>>> {
    let strict = policy.strict_counterpart();
    let mut refinement = BezierParameterRefinement2::new(parameter, &strict);
    for (target_steps, min_precision) in [
        (8, -64),
        (16, -64),
        (32, -64),
        (32, -128),
        (64, -128),
        (64, -256),
        (128, -512),
        (128, -1024),
        (128, -2048),
        (128, -4096),
    ] {
        let parameter = decided!(refinement.refine_to(target_steps)?, Ok);
        if work_budget::exhaustion().is_some() {
            return Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
        }
        let restricted = match parameter {
            BezierParameter2::Exact(parameter) => {
                decided!(
                    crate::storage::singleton(Real::eval_poly(coefficients, parameter)),
                    Ok
                )
            }
            BezierParameter2::Algebraic(parameter) => polynomial_restrict_to_interval(
                coefficients,
                parameter.interval().start(),
                parameter.interval().end(),
            )?,
        };
        let controls =
            power_to_bernstein_coefficients(&restricted, restricted.len().saturating_sub(1))?;
        let mut common_sign = None;
        let mut certified = true;
        for control in controls {
            let sign = match control.certified_sign_until(min_precision) {
                CertifiedRealSign::Known {
                    sign: sign @ (RealSign::Positive | RealSign::Negative),
                    ..
                } => sign,
                CertifiedRealSign::Known {
                    sign: RealSign::Zero,
                    ..
                } => continue,
                CertifiedRealSign::Unknown { .. } => {
                    certified = false;
                    break;
                }
            };
            if common_sign.is_some_and(|common| common != sign) {
                certified = false;
                break;
            }
            common_sign = Some(sign);
        }
        if certified && common_sign.is_some() {
            return Ok(crate::policy::classification_after_work(
                Classification::Decided(common_sign),
            ));
        }
    }
    Ok(crate::policy::classification_after_work(
        Classification::Decided(None),
    ))
}

/// Evaluate the polynomial at a represented point, including an exact zero.
/// For an isolating interval without a scalar witness, return a nonzero sign
/// only when Horner bounds or Bernstein controls certify it on the bracket.
/// An inconclusive bracket leaves the selected-root sign to algebraic replay.
pub(crate) fn strict_coefficients_sign_on_parameter_interval(
    coefficients: &[Real],
    parameter: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Option<RealSign>> {
    if let Some(value) = parameter.scalar() {
        return Ok(real_sign(&Real::eval_poly(coefficients, value), policy));
    }
    let BezierParameter2::Algebraic(parameter) = parameter else {
        unreachable!("an exact parameter always has a scalar view");
    };
    let interval = parameter.interval();
    if let Some(sign) =
        rational_horner_interval_strict_sign(coefficients, interval.start(), interval.end())
    {
        return Ok(Some(sign));
    }
    interval_strict_bernstein_sign(coefficients, interval.start(), interval.end(), policy)
}

/// The strict sign of a polynomial on `[lower, upper]` from its Bernstein
/// coefficients there: every coefficient strictly positive or every one
/// strictly negative. `None` when a coefficient is zero or the signs mix.
fn interval_strict_bernstein_sign(
    coefficients: &[Real],
    lower: &Real,
    upper: &Real,
    policy: &CurveContext,
) -> CurveResult<Option<RealSign>> {
    if let Some(decision) = rational_interval_strict_bernstein_sign(coefficients, lower, upper) {
        return Ok(decision);
    }
    univariate_unit_interval_strict_bernstein_sign(
        &polynomial_restrict_to_interval(coefficients, lower, upper)?,
        policy,
    )
}

/// [`interval_strict_bernstein_sign`] for exact rational coefficients and
/// endpoints, in integer arithmetic.
///
/// Write `f(x) = sum c_i x^i` of nominal degree `n`, `D` for the common
/// denominator of the `c_i`, and `lower = p/q`, `upper = r/q` over a common
/// positive denominator. With `g(t) = f(lower + (upper - lower) t)`, the
/// Bernstein coefficients `b_k` of `g` on `[0, 1]` satisfy
/// `(1 + x)^n g(x / (1 + x)) = sum_k b_k binom(n, k) x^k`, and
/// `D q^n (1 + x)^n g(x / (1 + x)) = sum_i (D c_i) (p + r x)^i (q + q x)^(n - i)`,
/// an integer polynomial evaluated by homogeneous Horner. Its coefficients are
/// positive multiples of the `b_k`, so they decide exactly as the Bernstein
/// coefficients do, without normalizing a rational at every step of the basis
/// change. `None` when an input is not an exact rational.
fn rational_interval_strict_bernstein_sign(
    coefficients: &[Real],
    lower: &Real,
    upper: &Real,
) -> Option<Option<RealSign>> {
    use num::{BigInt, One, Zero};
    let form = IntegerBracketPolynomial::new(coefficients, lower, upper)?;
    let degree = form.coefficients.len() - 1;
    // powers[m] holds (q + q x)^m.
    let mut powers: Vec<Vec<BigInt>> = vec![vec![BigInt::one()]];
    for _ in 0..degree {
        let previous = powers.last().expect("the zeroth power is present");
        let mut next = vec![BigInt::zero(); previous.len() + 1];
        for (power, value) in previous.iter().enumerate() {
            let scaled = value * &form.scale;
            next[power] += &scaled;
            next[power + 1] += scaled;
        }
        powers.push(next);
    }
    let (leading, rest) = form
        .coefficients
        .split_last()
        .expect("a nominal polynomial has a leading coefficient");
    let mut value = vec![leading.clone()];
    for (index, coefficient) in rest.iter().enumerate().rev() {
        let mut next = vec![BigInt::zero(); value.len() + 1];
        for (power, entry) in value.iter().enumerate() {
            next[power] += entry * &form.start;
            next[power + 1] += entry * &form.end;
        }
        if !coefficient.is_zero() {
            for (power, entry) in powers[degree - index].iter().enumerate() {
                next[power] += coefficient * entry;
            }
        }
        value = next;
    }
    Some(strict_common_sign(&value))
}

/// An exact rational polynomial and bracket over common denominators:
/// `coefficients[i] = D c_i`, `lower = start / scale` and
/// `upper = end / scale`, with `D` and `scale` positive integers. Positive
/// scalings preserve every enclosure sign, so the integer forms decide as
/// the rational ones do without normalizing a fraction at each operation.
struct IntegerBracketPolynomial {
    /// Ascending coefficients scaled by the positive common coefficient denominator.
    coefficients: Vec<num::BigInt>,
    /// Numerator of the lower endpoint in units of 1/scale.
    start: num::BigInt,
    /// Numerator of the upper endpoint in the same units.
    end: num::BigInt,
    /// Positive common denominator of the two endpoints.
    scale: num::BigInt,
}

impl IntegerBracketPolynomial {
    /// Clear coefficient and endpoint denominators independently. An empty slice
    /// or an input without an exact rational view declines this integer filter.
    fn new(coefficients: &[Real], lower: &Real, upper: &Real) -> Option<Self> {
        use num::{BigInt, BigUint, Integer, One};
        let rationals = coefficients
            .iter()
            .map(Real::exact_rational_ref)
            .collect::<Option<Vec<_>>>()?;
        if rationals.is_empty() {
            return None;
        }
        let (lower, upper) = (lower.exact_rational_ref()?, upper.exact_rational_ref()?);
        let integer = |value: &HyperRational, scale: &BigUint| {
            let magnitude = BigInt::from(value.numerator() * (scale / value.denominator()));
            if value.is_negative() {
                -magnitude
            } else {
                magnitude
            }
        };
        let mut common = BigUint::one();
        for value in &rationals {
            if !value.denominator().is_one() {
                common = common.lcm(value.denominator());
            }
        }
        let scale = lower.denominator().lcm(upper.denominator());
        Some(Self {
            coefficients: rationals
                .iter()
                .map(|value| integer(value, &common))
                .collect(),
            start: integer(lower, &scale),
            end: integer(upper, &scale),
            scale: BigInt::from(scale),
        })
    }
}

/// The sign shared by every entry, or `None` when an entry is zero or the
/// signs differ.
fn strict_common_sign(values: &[num::BigInt]) -> Option<RealSign> {
    use num::Signed;
    let mut strict_sign = None;
    for entry in values {
        let sign = if entry.is_positive() {
            RealSign::Positive
        } else if entry.is_negative() {
            RealSign::Negative
        } else {
            return None;
        };
        match strict_sign {
            Some(previous) if previous != sign => return None,
            Some(_) => {}
            None => strict_sign = Some(sign),
        }
    }
    strict_sign
}

/// A strict sign of a rational polynomial over a rational interval from an
/// exact interval Horner enclosure. It is looser than the Bernstein hull but
/// needs no basis change, so it settles comfortably separated values without
/// restricting wide coefficients to the interval. `None` when the enclosure
/// meets zero or an input is not an exact rational.
///
/// In the integer form of [`IntegerBracketPolynomial`], the running
/// enclosure after the coefficient of `x^i` is `D q^(n - i)` times the
/// rational one: each step multiplies by `[p, r] = q [lower, upper]` and adds
/// `(D c_i) q^(n - i)`, so both decide alike.
fn rational_horner_interval_strict_sign(
    coefficients: &[Real],
    lower: &Real,
    upper: &Real,
) -> Option<RealSign> {
    let form = IntegerBracketPolynomial::new(coefficients, lower, upper)?;
    let (leading, rest) = form.coefficients.split_last()?;
    let (mut low, mut high) = (leading.clone(), leading.clone());
    let mut power = num::BigInt::from(1_u8);
    for coefficient in rest.iter().rev() {
        power *= &form.scale;
        let products = [
            &low * &form.start,
            &low * &form.end,
            &high * &form.start,
            &high * &form.end,
        ];
        let term = coefficient * &power;
        low = products.iter().min().expect("four products") + &term;
        high = products.iter().max().expect("four products") + &term;
    }
    strict_common_sign(&[low, high])
}

/// Encloses a polynomial value over one retained parameter interval with
/// certified dyadic rational bounds.
///
/// Bernstein convex-hull bounds make this useful for batching many predicates
/// over the same selected root: callers may refine the root and scalar
/// precision together without invoking an algebraic GCD for every value.
/// A scalar parameter needs only evaluation. An isolating bracket needs
/// affine restriction first. Missing scalar enclosures return `None`,
/// while refused coefficient storage propagates as an error.
pub(crate) fn coefficients_value_interval_on_parameter_interval(
    coefficients: &[Real],
    parameter: &BezierParameter2,
    precision: i32,
) -> CurveResult<Option<[HyperRational; 2]>> {
    if let Some(value) = parameter.scalar() {
        return coefficients_dyadic_convex_hull(&[Real::eval_poly(coefficients, value)], precision);
    }
    let BezierParameter2::Algebraic(parameter) = parameter else {
        unreachable!("an exact parameter always has a scalar view");
    };
    let restricted = polynomial_restrict_to_interval(
        coefficients,
        parameter.interval().start(),
        parameter.interval().end(),
    )?;
    coefficients_dyadic_convex_hull(&restricted, precision)
}

/// Encloses a polynomial over one represented parameter interval.
///
/// Callers that own algebraic range boundaries first pass their certified
/// outer endpoints here.  The resulting Bernstein convex hull is conservative
/// for every selected value in that interval and contains no approximate
/// construction decision.
pub(crate) fn coefficients_value_interval_on_real_interval(
    coefficients: &[Real],
    start: &Real,
    end: &Real,
    precision: i32,
) -> CurveResult<Option<[HyperRational; 2]>> {
    let restricted = polynomial_restrict_to_interval(coefficients, start, end)?;
    coefficients_dyadic_convex_hull(&restricted, precision)
}

/// Enclose the polynomial on the unit interval by the outermost rational
/// bounds of its Bernstein controls. Missing any control enclosure prevents
/// this certificate. Propagate conversion errors.
fn coefficients_dyadic_convex_hull(
    coefficients: &[Real],
    precision: i32,
) -> CurveResult<Option<[HyperRational; 2]>> {
    let controls =
        power_to_bernstein_coefficients(coefficients, coefficients.len().saturating_sub(1))?;
    let mut bounds = controls
        .into_iter()
        .map(|control| control.certified_rational_interval(precision));
    let Some(Some([mut lower, mut upper])) = bounds.next() else {
        return Ok(None);
    };
    for bound in bounds {
        let Some([next_lower, next_upper]) = bound else {
            return Ok(None);
        };
        if next_lower < lower {
            lower = next_lower;
        }
        if next_upper > upper {
            upper = next_upper;
        }
    }
    Ok(Some([lower, upper]))
}

/// Returns a strict common Bernstein-control sign on `[0, 1]`, if one exists.
pub(crate) fn univariate_unit_interval_strict_bernstein_sign(
    polynomial: &[Real],
    policy: &CurveContext,
) -> CurveResult<Option<RealSign>> {
    if polynomial.is_empty() {
        return Ok(None);
    }
    let mut strict_sign = None;
    for control in power_to_bernstein_coefficients(polynomial, polynomial.len() - 1)? {
        let Some(sign @ (RealSign::Positive | RealSign::Negative)) = real_sign(&control, policy)
        else {
            return Ok(None);
        };
        match strict_sign {
            Some(previous) if previous != sign => return Ok(None),
            Some(_) => {}
            None => strict_sign = Some(sign),
        }
    }
    Ok(strict_sign)
}

/// Narrow a singleton with opposite nonzero endpoint signs. Each split
/// charges a refinement. A proved midpoint root becomes a scalar, otherwise
/// the smaller bracket keeps the original evidence. Missing signs or denied
/// work decline this shortcut. The caller must check the work scope.
fn refine_algebraic_sign_change(
    algebraic: &BezierAlgebraicParameter2,
    max_refinement_steps: usize,
    policy: &CurveContext,
) -> Option<BezierParameter2> {
    let polynomial = algebraic.polynomial();
    let mut start = algebraic.interval().start().clone();
    let mut end = algebraic.interval().end().clone();
    let mut start_sign = real_sign(&polynomial.evaluate(&start), policy)?;
    let end_sign = real_sign(&polynomial.evaluate(&end), policy)?;
    if !matches!(start_sign, RealSign::Positive | RealSign::Negative)
        || !matches!(end_sign, RealSign::Positive | RealSign::Negative)
        || start_sign == end_sign
    {
        return None;
    }
    for _ in 0..max_refinement_steps {
        hypersolve::work_budget::consume(hypersolve::work_budget::WorkKind::RootRefinement, 1)
            .ok()?;
        let midpoint = scalar_in_open_interval(&start, &end);
        let midpoint_sign = real_sign(&polynomial.evaluate(&midpoint), policy)?;
        if midpoint_sign == RealSign::Zero {
            return Some(BezierParameter2::Exact(midpoint));
        }
        if midpoint_sign == start_sign {
            start = midpoint;
            start_sign = midpoint_sign;
        } else if midpoint_sign == end_sign {
            end = midpoint;
        } else {
            return None;
        }
    }
    let interval = match BezierParameterInterval::try_new_with_policy(start, end, policy).ok()? {
        Classification::Decided(interval) => interval,
        Classification::Uncertain(_) => return None,
    };
    Some(BezierParameter2::Algebraic(
        algebraic.with_certified_interval(interval),
    ))
}

/// Local state for ordering distinct selected parameters. Bisection narrows
/// the working interval while the original parameter retains its defining data.
enum RefinedParameter<'a> {
    /// A scalar supplied by the caller or proved at a subdivision point.
    Exact(
        /// Exact position in the parameter chart.
        Real,
    ),
    /// A certified single-root bracket with reusable point-count evidence.
    Algebraic {
        /// Owner of the defining polynomial and the original isolating interval.
        parameter: &'a BezierAlgebraicParameter2,
        /// Current enclosure whose endpoints are distinct from the selected root.
        interval: BezierParameterInterval,
        /// Retained chain for the owner's polynomial, obtained on demand.
        sturm_sequence: Option<Arc<UnivariateSturmSequence>>,
        /// Sign variations at the current left endpoint, when already evaluated.
        start_variations: Option<usize>,
    },
}

impl<'a> RefinedParameter<'a> {
    /// Reuse a proved scalar if available, otherwise borrow the selected root
    /// and start from its retained bracket and any already built Sturm chain.
    fn from_parameter(parameter: &'a BezierParameter2) -> Self {
        if let Some(value) = parameter.scalar() {
            return Self::Exact(value.clone());
        }
        let BezierParameter2::Algebraic(parameter) = parameter else {
            unreachable!("an exact parameter always has a scalar view");
        };
        Self::Algebraic {
            parameter,
            interval: parameter.interval().clone(),
            sturm_sequence: parameter.data.shared.sturm_sequence.get().map(Arc::clone),
            start_variations: None,
        }
    }

    /// Borrow the current bracket endpoints. An exact scalar occupies both ends.
    fn bounds(&self) -> (&Real, &Real) {
        match self {
            Self::Exact(value) => (value, value),
            Self::Algebraic { interval, .. } => (interval.start(), interval.end()),
        }
    }

    /// Orders a selected root against a scalar inside its current isolator.
    /// A Sturm variation drop of one places the unique root before the point,
    /// including for even multiplicity. Both endpoint containment and the
    /// point evidence must be certified. Missing evidence leaves the order open.
    /// Work and storage refusals stop the comparison.
    fn order_at_interior_point(
        &self,
        point: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<Ordering>>> {
        decided!(crate::policy::decided_after_work(()), Ok);
        let Self::Algebraic {
            interval,
            sturm_sequence: Some(sequence),
            start_variations: Some(start),
            ..
        } = self
        else {
            return Ok(crate::policy::decided_after_work(None));
        };
        if compare_reals(interval.start(), point, policy) != Some(Ordering::Less)
            || compare_reals(point, interval.end(), policy) != Some(Ordering::Less)
        {
            return Ok(crate::policy::decided_after_work(None));
        }
        let evidence = decided!(
            crate::policy::optional_predicate(sturm_point_evidence(sequence, point, policy)?),
            Ok
        );
        Ok(Classification::Decided(match evidence {
            Some(SturmPointEvidence::Root) => Some(Ordering::Equal),
            Some(SturmPointEvidence::NonRoot(count)) => match start.checked_sub(count) {
                Some(0) => Some(Ordering::Greater),
                Some(1) => Some(Ordering::Less),
                _ => return Err(CurveError::InvalidBezierAlgebraicParameter),
            },
            None => None,
        }))
    }

    /// Advances a certified owner in place. An unavailable proof leaves the
    /// previous enclosure intact; exact owners have no further refinement.
    fn refine_once(&mut self, policy: &CurveContext) -> CurveResult<Classification<bool>> {
        let Self::Algebraic {
            parameter,
            interval,
            sturm_sequence,
            start_variations,
        } = self
        else {
            return Ok(Classification::Decided(false));
        };
        if hypersolve::work_budget::consume(hypersolve::work_budget::WorkKind::RootRefinement, 1)
            .is_err()
        {
            return Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
        }
        // An isolator may have algebraic or transcendental bounds. Its
        // subdivision point has no incidence obligation to either bound;
        // keep those expressions out of the Sturm evaluations whenever a
        // certified rational probe is available.
        let midpoint = scalar_in_open_interval(interval.start(), interval.end());
        if sturm_sequence.is_none() {
            // A represented midpoint can be certified without constructing
            // a chain, including when non-rational coefficient division is
            // undecidable under the caller's policy.
            if real_sign(&parameter.polynomial().evaluate(&midpoint), policy)
                == Some(RealSign::Zero)
            {
                *self = Self::Exact(midpoint);
                return Ok(Classification::Decided(true));
            }
            match parameter.retained_sturm_sequence(policy)? {
                Classification::Decided(sequence) => *sturm_sequence = Some(sequence),
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
        let sequence = sturm_sequence.as_ref().expect("retained Sturm certificate");
        let midpoint_variations = match sturm_point_evidence(sequence, &midpoint, policy)? {
            Classification::Decided(SturmPointEvidence::Root) => {
                *self = Self::Exact(midpoint);
                return Ok(Classification::Decided(true));
            }
            Classification::Decided(SturmPointEvidence::NonRoot(variations)) => variations,
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                return Ok(Classification::Uncertain(reason));
            }
            Classification::Uncertain(reason) => {
                // The original row can still prove zero when an auxiliary
                // Sturm row is undecidable. Do not discard that exact witness.
                if real_sign(&parameter.polynomial().evaluate(&midpoint), policy)
                    == Some(RealSign::Zero)
                {
                    *self = Self::Exact(midpoint);
                    return Ok(Classification::Decided(true));
                }
                return Ok(Classification::Uncertain(reason));
            }
        };
        // One point certificate owns both the root test and the child count;
        // the unchanged left endpoint's variations remain valid after a split.
        let start_count = match *start_variations {
            Some(variations) => variations,
            None => {
                let variations = match sturm_point_evidence(sequence, interval.start(), policy)? {
                    Classification::Decided(SturmPointEvidence::NonRoot(variations)) => variations,
                    Classification::Decided(SturmPointEvidence::Root) => {
                        return Err(CurveError::InvalidBezierAlgebraicParameter);
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                };
                *start_variations = Some(variations);
                variations
            }
        };
        let left_count = start_count
            .checked_sub(midpoint_variations)
            .ok_or(CurveError::InvalidBezierAlgebraicParameter)?;
        let (start, end) = match left_count {
            1 => (interval.start().clone(), midpoint),
            0 => (midpoint, interval.end().clone()),
            _ => return Err(CurveError::InvalidBezierAlgebraicParameter),
        };
        match BezierParameterInterval::try_new_with_policy(start, end, policy)? {
            Classification::Decided(refined) => {
                *interval = refined;
                if left_count == 0 {
                    *start_variations = Some(midpoint_variations);
                }
                Ok(Classification::Decided(true))
            }
            Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
        }
    }
}

/// Order parameters already known to be distinct by refining their isolators.
/// A strict fallback can use their defining relations when intervals overlap.
fn compare_distinct_parameters(
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<Ordering>> {
    /// Number of bisection rounds before the retained exact proofs are tried.
    const EXACT_DIFFERENCE_REFINEMENTS: usize = 64;
    /// Maximum rounds before the approximate policy may record its equality terminal.
    const APPROXIMATE_MAX_ORDERING_REFINEMENTS: usize =
        (-hypersolve::PredicatePolicy::MAX_REFINEMENT_PRECISION) as usize;
    // STRICT has no finite precision terminal: after the historical 64 exact
    // bisections, try exact algebraic difference construction, then test an
    // interior scalar against the retained Sturm certificate. Approximate
    // policy alone continues to its specified 512-bit equality terminal.
    let max_ordering_refinements = if policy.permits_approximate_512() {
        APPROXIMATE_MAX_ORDERING_REFINEMENTS
    } else {
        EXACT_DIFFERENCE_REFINEMENTS
    };

    let mut first = RefinedParameter::from_parameter(first_parameter);
    let mut second = RefinedParameter::from_parameter(second_parameter);
    for refinement_count in 0..=max_ordering_refinements {
        if let (RefinedParameter::Exact(first), RefinedParameter::Exact(second)) = (&first, &second)
        {
            if let Some(ordering) = compare_reals(first, second, policy) {
                return Ok(Classification::Decided(ordering));
            }
            // Optional scalar views must not discard the original defining
            // relations when those scalars alone cannot decide an order.
            return Ok(exact_difference_or_uncertain(
                first_parameter,
                second_parameter,
                None,
                None,
                policy,
                UncertaintyReason::Ordering,
            ));
        }
        let (first_start, first_end) = first.bounds();
        let (second_start, second_end) = second.bounds();
        if matches!(
            compare_reals(first_end, second_start, policy),
            Some(Ordering::Less | Ordering::Equal)
        ) {
            return Ok(Classification::Decided(Ordering::Less));
        }
        if matches!(
            compare_reals(second_end, first_start, policy),
            Some(Ordering::Less | Ordering::Equal)
        ) {
            return Ok(Classification::Decided(Ordering::Greater));
        }

        if refinement_count == EXACT_DIFFERENCE_REFINEMENTS {
            let difference = decided!(
                compare_parameters_by_exact_difference(
                    first_parameter,
                    second_parameter,
                    Some(&first),
                    Some(&second),
                    policy,
                ),
                Ok
            );
            if work_budget::exhaustion().is_some() {
                return Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted,
                ));
            }
            if let Some(ordering) = difference {
                return Ok(Classification::Decided(ordering));
            }
            if !policy.permits_approximate_512() {
                let order = match (&first, &second) {
                    (root, RefinedParameter::Exact(point)) => {
                        decided!(root.order_at_interior_point(point, policy)?, Ok)
                    }
                    (RefinedParameter::Exact(point), root) => {
                        decided!(root.order_at_interior_point(point, policy)?, Ok)
                            .map(Ordering::reverse)
                    }
                    _ => None,
                };
                if work_budget::exhaustion().is_some() {
                    return Ok(Classification::Uncertain(
                        UncertaintyReason::BudgetExhausted,
                    ));
                }
                if let Some(order) = order {
                    return Ok(Classification::Decided(order));
                }
            }
        }
        if refinement_count == max_ordering_refinements {
            break;
        }

        if let Classification::Uncertain(reason) = first.refine_once(policy)? {
            return Ok(exact_difference_or_uncertain(
                first_parameter,
                second_parameter,
                Some(&first),
                Some(&second),
                policy,
                reason,
            ));
        }
        if let Classification::Uncertain(reason) = second.refine_once(policy)? {
            return Ok(exact_difference_or_uncertain(
                first_parameter,
                second_parameter,
                Some(&first),
                Some(&second),
                policy,
                reason,
            ));
        }
    }
    if policy.permits_approximate_512() {
        policy.observe_approximate_512();
        return Ok(Classification::Decided(Ordering::Equal));
    }
    Ok(Classification::Uncertain(UncertaintyReason::Ordering))
}

/// A geometric decline permits strict algebraic difference replay.
/// A work or storage refusal terminates the comparison before replay.
#[cold]
#[inline(never)]
fn exact_difference_or_uncertain(
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
    first_refined: Option<&RefinedParameter<'_>>,
    second_refined: Option<&RefinedParameter<'_>>,
    policy: &CurveContext,
    reason: UncertaintyReason,
) -> Classification<Ordering> {
    if reason.is_resource_failure() {
        return Classification::Uncertain(reason);
    }
    decided!(compare_parameters_by_exact_difference(
        first_parameter,
        second_parameter,
        first_refined,
        second_refined,
        policy,
    ))
    .map(Classification::Decided)
    .unwrap_or(Classification::Uncertain(reason))
}

/// Replay the selected parameters as algebraic roots and compare their
/// difference under strict policy, without further bisection rounds.
/// The approximate policy skips this exact fallback. Refused work or
/// storage stops the strict search even if the order is still open.
#[cold]
#[inline(never)]
fn compare_parameters_by_exact_difference(
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
    first_refined: Option<&RefinedParameter<'_>>,
    second_refined: Option<&RefinedParameter<'_>>,
    policy: &CurveContext,
) -> Classification<Option<Ordering>> {
    if policy.permits_approximate_512() {
        return Classification::Decided(None);
    }
    let Some(first) = decided!(parameter_algebraic_representation(
        first_parameter,
        first_refined,
        policy
    )) else {
        return Classification::Decided(None);
    };
    let Some(second) = decided!(parameter_algebraic_representation(
        second_parameter,
        second_refined,
        policy
    )) else {
        return Classification::Decided(None);
    };
    let comparison = compare_algebraic_root_representations_by_difference(
        &first,
        &second,
        AlgebraicRootRefinementComparisonConfig {
            policy: hypersolve::PredicatePolicy::STRICT,
            max_refinement_rounds: 0,
            steps_per_round: 1,
        },
    )
    .comparison;
    match comparison.status {
        AlgebraicRootComparisonStatus::Compared
        | AlgebraicRootComparisonStatus::SameRepresentation => {
            Classification::Decided(comparison.ordering)
        }
        AlgebraicRootComparisonStatus::BudgetExhausted => {
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        }
        AlgebraicRootComparisonStatus::StorageUnavailable => {
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        }
        _ => Classification::Decided(None),
    }
}

/// Describe the selected value for represented-root comparison. A refined
/// scalar takes priority. A refined isolator replaces only the bounds and
/// singleton metadata. Invalid algebraic evidence declines the proof.
/// A refused equation or denied work stops comparison before any fallback.
fn parameter_algebraic_representation(
    parameter: &BezierParameter2,
    refined: Option<&RefinedParameter<'_>>,
    policy: &CurveContext,
) -> Classification<Option<AlgebraicRootRepresentation>> {
    if let Some(RefinedParameter::Exact(value)) = refined {
        return crate::storage::coefficient_storage(AlgebraicRootRepresentation::from_exact_value(
            value,
        ))
        .map(Some);
    }
    match parameter {
        BezierParameter2::Exact(value) => crate::storage::coefficient_storage(
            AlgebraicRootRepresentation::from_exact_value(value),
        )
        .map(Some),
        BezierParameter2::Algebraic(parameter) => {
            let mut representation = decided!(
                crate::bezier_algebraic_image::parameter_representation(parameter, policy)
                    .map_or_else(crate::policy::projection_failure, Classification::Decided)
            );
            if let Some(RefinedParameter::Algebraic { interval, .. }) = refined {
                representation.interval.lower = interval.start().clone();
                representation.interval.upper = interval.end().clone();
                representation.interval.exact_root = None;
                representation.interval.distinct_root_count = 1;
            }
            Classification::Decided(representation.is_valid().then_some(representation))
        }
    }
}

impl BezierParameterRange2 {
    /// Constructs a certified positive-length oriented parameter range.
    pub fn try_new(
        start: BezierParameter2,
        end: BezierParameter2,
    ) -> crate::ExactCurveResult<Self> {
        Self::try_new_with_policy(start, end, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Construction,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided(crate::CurveOperation2::Construction, value)
            })
    }

    /// [`Self::try_new`] under an explicit predicate policy.
    pub(crate) fn try_new_with_policy(
        start: BezierParameter2,
        end: BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        for boundary in [&start, &end] {
            if let Classification::Uncertain(reason) =
                boundary.known_interval_with_policy(policy)?
            {
                return Ok(Classification::Uncertain(reason));
            }
        }
        match start.cmp_by_refinement_with_policy(&end, policy)? {
            Classification::Decided(Ordering::Equal) => Err(CurveError::InvalidBezierRange),
            Classification::Decided(Ordering::Less | Ordering::Greater) => {
                Ok(Classification::Decided(Self { start, end }))
            }
            Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
        }
    }

    /// Store caller-validated endpoints in traversal order, including descending
    /// ranges. No unit-domain or distinctness test is repeated.
    pub(crate) const fn new_validated(start: BezierParameter2, end: BezierParameter2) -> Self {
        Self { start, end }
    }

    /// Wrap two already admitted affine cuts directly, retaining their order.
    pub(crate) fn from_exact(start: Real, end: Real) -> Self {
        Self::new_validated(BezierParameter2::Exact(start), BezierParameter2::Exact(end))
    }

    /// Constructs one represented parameter strictly inside this oriented range.
    ///
    /// The retained endpoints follow curve traversal and may therefore be
    /// descending. The underlying separation routine expects ascending
    /// arguments, so select that order exactly without changing the range.
    pub(crate) fn strict_interior_scalar(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Real>> {
        match self
            .start
            .cmp_by_refinement_with_policy(&self.end, policy)?
        {
            Classification::Decided(Ordering::Less) => {
                self.start.strict_scalar_between_ordered(&self.end, policy)
            }
            Classification::Decided(Ordering::Greater) => {
                self.end.strict_scalar_between_ordered(&self.start, policy)
            }
            Classification::Decided(Ordering::Equal) => Err(CurveError::InvalidBezierRange),
            Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
        }
    }

    /// Returns the oriented start boundary.
    pub const fn start(&self) -> &BezierParameter2 {
        &self.start
    }

    /// Returns the oriented end boundary.
    pub const fn end(&self) -> &BezierParameter2 {
        &self.end
    }

    /// Returns both stored scalar views without reconstructing either endpoint.
    /// A clone can learn an exact scalar for a shared root, so cache contents
    /// can change even while the endpoint representations stay fixed. Use
    /// [`Self::promote_represented_exact_endpoints`] to request a new range
    /// with available witnesses stored as direct parameters.
    pub fn scalar_endpoints(&self) -> Option<(&Real, &Real)> {
        Some((self.start.scalar()?, self.end.scalar()?))
    }

    /// Promotes endpoints that can be materialized as exact scalar values.
    ///
    /// An endpoint whose exact value is not materialized remains algebraic.
    /// Each successful reconstruction is replayed against its defining
    /// polynomial before the endpoint representation changes. A work
    /// refusal at either endpoint blocks publication of the range.
    pub fn promote_represented_exact_endpoints(&self) -> crate::ExactCurveResult<Self> {
        self.promote_represented_exact_endpoints_with_policy(&crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Construction,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided(crate::CurveOperation2::Construction, value)
            })
    }

    /// [`Self::promote_represented_exact_endpoints`] under an explicit predicate policy.
    pub(crate) fn promote_represented_exact_endpoints_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        let start = decided!(
            self.start
                .clone()
                .promote_represented_exact_point_with_policy(policy)?,
            Ok
        );
        let end = decided!(
            self.end
                .clone()
                .promote_represented_exact_point_with_policy(policy)?,
            Ok
        );
        Ok(crate::policy::decided_after_work(Self::new_validated(
            start, end,
        )))
    }

    /// Returns the same range with traversal reversed.
    pub fn reversed(&self) -> Self {
        Self {
            start: self.end.clone(),
            end: self.start.clone(),
        }
    }
}

impl PartialEq<Real> for BezierParameter2 {
    /// Match only a direct real parameter. A scalar witness in a root cache
    /// does not change the parameter variant.
    fn eq(&self, other: &Real) -> bool {
        matches!(self, Self::Exact(value) if value == other)
    }
}

impl PartialEq<BezierParameter2> for Real {
    /// Use the same direct-variant comparison with the operands reversed.
    fn eq(&self, other: &BezierParameter2) -> bool {
        other == self
    }
}

impl PartialEq<crate::ParamRange> for BezierParameterRange2 {
    /// Compare each endpoint to the corresponding scalar by representation.
    /// An algebraic selection never matches a direct scalar through a cache hit.
    fn eq(&self, other: &crate::ParamRange) -> bool {
        self.start.eq(other.start()) && self.end.eq(other.end())
    }
}

/// Clears rational denominators and divides out integer content. The magnitude
/// of the primitive leading coefficient bounds every reduced rational-root
/// denominator. Absent rational coefficients, degenerate input or a rootless
/// modular reduction yield no search bound.
fn rational_root_denominator_bound(polynomial: &BezierParameterPolynomial) -> Option<BigUint> {
    let rationals = polynomial
        .coefficients()
        .iter()
        .map(Real::exact_rational_ref)
        .collect::<Option<Vec<_>>>()?;
    let common_denominator = rationals.iter().fold(BigUint::one(), |common, value| {
        common.lcm(value.denominator())
    });
    let mut content = BigUint::zero();
    let mut integer_coefficients = Vec::with_capacity(rationals.len());
    for rational in rationals {
        let magnitude = rational.numerator() * (&common_denominator / rational.denominator());
        if !magnitude.is_zero() {
            content = if content.is_zero() {
                magnitude.clone()
            } else {
                content.gcd(&magnitude)
            };
        }
        integer_coefficients.push(BigInt::from_biguint(rational.sign(), magnitude));
    }
    let leading_magnitude = integer_coefficients.last()?.magnitude().clone();
    if content.is_zero() || leading_magnitude.is_zero() {
        return None;
    }
    let content_integer = BigInt::from(content.clone());
    for coefficient in &mut integer_coefficients {
        *coefficient /= &content_integer;
    }
    if !could_have_rational_root_modulo_small_primes(&integer_coefficients) {
        return None;
    }
    Some(leading_magnitude / content)
}

/// Rejects rational roots by reduction modulo primes not dividing the lead.
///
/// A reduced rational root `a/b` of a primitive integer polynomial has
/// `b` dividing the leading coefficient. For a prime that does not divide
/// that coefficient, `b` is invertible in the finite field, so `a/b` must
/// appear as a root of the reduced polynomial. One rootless reduction is
/// therefore a complete exact rejection; surviving every small prime merely
/// falls through to bounded rational reconstruction.
fn could_have_rational_root_modulo_small_primes(coefficients: &[BigInt]) -> bool {
    /// Trial prime fields for the rootless-reduction filter.
    const PRIMES: [u32; 11] = [2, 3, 5, 7, 11, 13, 17, 19, 23, 29, 31];
    let leading = coefficients
        .last()
        .expect("nonempty polynomial has a leading coefficient");
    let mut residues = Vec::with_capacity(coefficients.len());
    for prime in PRIMES {
        let leading_residue = bigint_modulo_u32(leading, prime);
        if leading_residue == 0 {
            continue;
        }
        residues.clear();
        residues.extend(
            coefficients
                .iter()
                .map(|coefficient| bigint_modulo_u32(coefficient, prime)),
        );
        let has_root = (0..prime).any(|candidate| {
            residues.iter().rev().fold(0_u64, |value, coefficient| {
                (value * u64::from(candidate) + u64::from(*coefficient)) % u64::from(prime)
            }) == 0
        });
        if !has_root {
            return false;
        }
    }
    true
}

/// Folds base-2³² limbs modulo a nonzero modulus and returns the least
/// nonnegative residue, accounting for the sign of the original integer.
fn bigint_modulo_u32(value: &BigInt, modulus: u32) -> u32 {
    debug_assert_ne!(modulus, 0);
    let modulus = u64::from(modulus);
    let radix = (u64::from(u32::MAX) + 1) % modulus;
    let magnitude_residue = value.iter_u32_digits().rev().fold(0_u64, |residue, digit| {
        (residue * radix + u64::from(digit) % modulus) % modulus
    });
    if value.sign() == num::bigint::Sign::Minus && magnitude_residue != 0 {
        (modulus - magnitude_residue) as u32
    } else {
        magnitude_residue as u32
    }
}

/// Copies an already represented rational into the continued-fraction domain.
/// A symbolic scalar with no borrowed rational representation yields `None`.
fn real_as_big_rational(value: &Real) -> Option<BigRational> {
    let rational = value.exact_rational_ref()?;
    Some(BigRational::new(
        BigInt::from_biguint(rational.sign(), rational.numerator().clone()),
        BigInt::from(rational.denominator().clone()),
    ))
}

/// Embeds a signed ratio back into the scalar kernel for exact polynomial replay.
fn real_from_big_rational(value: &BigRational) -> CurveResult<Real> {
    HyperRational::from_bigint_fraction(value.numer().clone(), value.denom().magnitude().clone())
        .map(Real::new)
        .map_err(Into::into)
}

/// Tests continued-fraction convergents of the rational approximation against
/// the bracket and defining equation. Callers narrow the bracket using the
/// denominator bound first. An undecided equation sign blocks verification.
fn reconstruct_rational_root(
    polynomial: &BezierParameterPolynomial,
    interval: &BezierParameterInterval,
    approximation: BigRational,
    denominator_bound: &BigInt,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<Real>>> {
    let Some(interval_start) = real_as_big_rational(interval.start()) else {
        return Ok(Classification::Decided(None));
    };
    let Some(interval_end) = real_as_big_rational(interval.end()) else {
        return Ok(Classification::Decided(None));
    };
    let mut numerator = approximation.numer().clone();
    let mut denominator = approximation.denom().clone();
    let mut previous_numerator = BigInt::zero();
    let mut current_numerator = BigInt::one();
    let mut previous_denominator = BigInt::one();
    let mut current_denominator = BigInt::zero();
    while !denominator.is_zero() {
        let (quotient, remainder) = numerator.div_rem(&denominator);
        let next_numerator = &quotient * &current_numerator + &previous_numerator;
        let next_denominator = &quotient * &current_denominator + &previous_denominator;
        if next_denominator > *denominator_bound {
            break;
        }
        if !next_denominator.is_zero() {
            let candidate = BigRational::new(next_numerator.clone(), next_denominator.clone());
            if candidate >= interval_start && candidate <= interval_end {
                let candidate = real_from_big_rational(&candidate)?;
                match real_sign(&polynomial.evaluate(&candidate), policy) {
                    Some(RealSign::Zero) => {
                        return Ok(Classification::Decided(Some(candidate)));
                    }
                    Some(_) => {}
                    None => {
                        return Ok(Classification::Uncertain(UncertaintyReason::RealSign));
                    }
                }
            }
        }
        previous_numerator = current_numerator;
        current_numerator = next_numerator;
        previous_denominator = current_denominator;
        current_denominator = next_denominator;
        numerator = denominator;
        denominator = remainder;
    }
    Ok(Classification::Decided(None))
}

/// Preserve a refused solver row before the enclosing work scope is checked.
/// Callers validate the input shape and endpoint order separately.
/// Other proof failures leave the sign or root count unresolved.
pub(crate) fn sturm_evidence<T>(
    result: Result<T, hypersolve::root_isolation::SturmError>,
) -> Classification<T> {
    match result {
        Ok(evidence) => Classification::Decided(evidence),
        Err(hypersolve::root_isolation::SturmError::StorageUnavailable) => {
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        }
        Err(_) => Classification::Uncertain(UncertaintyReason::RealSign),
    }
}

/// Remove repeated factors from an ascending root carrier under STRICT.
/// A proof decline leaves isolation on the original equation available.
/// A refused row or a denied work scope blocks that fallback. Geometric
/// multiplicities must be established on the original incidence.
pub(crate) fn square_free_projection(coefficients: Vec<Real>) -> Classification<Option<Vec<Real>>> {
    crate::policy::classify_with_work(|| {
        crate::policy::optional_predicate(sturm_evidence(hypersolve::square_free_part(
            coefficients,
            hypersolve::PredicatePolicy::STRICT,
        )))
    })
}

/// Prepare a nonzero projection for isolation. The flag authorizes
/// square-free shortcuts only when reduction succeeded. Keep the
/// original equation on an ordinary decline and discard both on refusal.
pub(crate) fn isolation_equation(coefficients: Vec<Real>) -> Classification<(Vec<Real>, bool)> {
    decided!(crate::policy::decided_after_work(()));
    let row = decided!(crate::storage::copy(&coefficients));
    square_free_projection(row).map(|reduced| match reduced {
        Some(row) => (row, true),
        None => (coefficients, false),
    })
}

/// Build a shared root-count chain under the current work and predicate policies.
fn sturm_sequence(
    coefficients: &[Real],
    policy: &CurveContext,
) -> CurveResult<Classification<UnivariateSturmSequence>> {
    Ok(crate::policy::classify_with_work(|| {
        sturm_evidence(UnivariateSturmSequence::from_coefficients(
            coefficients,
            policy.predicate_policy(),
        ))
    }))
}

/// Requires a non-root endpoint before returning its Sturm variation count.
/// A proved endpoint root invalidates this isolator.
fn sign_variations_at(
    sequence: &UnivariateSturmSequence,
    parameter: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<usize>> {
    match sturm_point_evidence(sequence, parameter, policy)? {
        Classification::Decided(SturmPointEvidence::Root) => {
            Err(CurveError::InvalidBezierAlgebraicParameter)
        }
        Classification::Decided(SturmPointEvidence::NonRoot(variations)) => {
            Ok(Classification::Decided(variations))
        }
        Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
    }
}

/// Classifies the endpoint as a root or a non-root carrying its sign variation
/// count. Preserve storage refusal separately from sign uncertainty.
/// Check work even when the sequence was retained by an earlier query.
fn sturm_point_evidence(
    sequence: &UnivariateSturmSequence,
    parameter: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<SturmPointEvidence>> {
    Ok(crate::policy::classify_with_work(|| {
        sturm_evidence(sequence.evaluate_at(parameter, policy.predicate_policy()))
    }))
}

/// Divide ascending coefficients by the nonzero part of the divisor.
/// A zero divisor is unsupported. An undecided degree blocks division and
/// a zero remainder is represented by `None`.
fn polynomial_remainder(
    mut remainder: Vec<Real>,
    divisor: &[Real],
    policy: &CurveContext,
) -> CurveResult<Classification<Option<Vec<Real>>>> {
    let mut divisor_len = divisor.len();
    while divisor_len != 0 {
        match is_zero(&divisor[divisor_len - 1], policy) {
            Some(true) => divisor_len -= 1,
            Some(false) => break,
            None => {
                return Ok(Classification::Uncertain(UncertaintyReason::RealSign));
            }
        }
    }
    if divisor_len == 0 {
        return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
    }
    let divisor = &divisor[..divisor_len];

    loop {
        remainder = match normalize_coefficients(remainder, policy)? {
            Classification::Decided(Some(coefficients)) => coefficients,
            Classification::Decided(None) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
        if remainder.len() < divisor.len() {
            return Ok(Classification::Decided(Some(remainder)));
        }

        let shift = remainder.len() - divisor.len();
        let factor = (&remainder[remainder.len() - 1] / &divisor[divisor.len() - 1])?;
        for (index, divisor_coefficient) in divisor[..divisor.len() - 1].iter().enumerate() {
            let product = &factor * divisor_coefficient;
            remainder[shift + index] = &remainder[shift + index] - &product;
        }
        remainder.pop();
    }
}

/// Discard certified high zeros. All zeros give `None`, while an unknown
/// leading sign leaves the degree undecided.
fn normalize_coefficients(
    mut coefficients: Vec<Real>,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<Vec<Real>>>> {
    while let Some(last) = coefficients.last() {
        match is_zero(last, policy) {
            Some(true) => {
                coefficients.pop();
            }
            Some(false) => return Ok(Classification::Decided(Some(coefficients))),
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        }
    }

    Ok(Classification::Decided(None))
}

/// Differentiate ascending powers by scaling each term by its original
/// exponent. A constant has an empty derivative here.
fn derivative_coefficients(coefficients: &[Real]) -> Vec<Real> {
    let mut derivative = Vec::with_capacity(coefficients.len().saturating_sub(1));
    for (degree, coefficient) in coefficients.iter().enumerate().skip(1) {
        let scale = Real::from(degree as i64);
        derivative.push(coefficient * &scale);
    }
    derivative
}

/// Outcome of one root search on a residual polynomial. Finding a direct
/// root lets the caller deflate it and restart before merging the isolators.
enum RootSearch {
    /// The remaining roots were separated on this pass.
    Isolated(
        /// Selected parameters in increasing order for this residual polynomial.
        Vec<BezierParameter2>,
    ),
    /// One exact value was found before completing the remaining partition.
    RepresentedRoot(
        /// Value to remove before isolating the other roots.
        Real,
    ),
}

/// One row of rational weights per Bernstein control, expressed against
/// the original power coefficients even after subdivision.
type RationalBernsteinBasis = Vec<Vec<HyperRational>>;
/// Certified lower and upper rational bounds in source coefficient order.
type CoefficientIntervals = Vec<[HyperRational; 2]>;

// One shared enclosure keeps coefficient approximation work reusable across
// every subdivided control. Inconclusive interval signs fall through to exact
// `Real` refinement without changing the construction certificate.
/// Shared precision for the initial coefficient enclosures. Ambiguous signs
/// can still use the original real expression.
const BERNSTEIN_COEFFICIENT_INTERVAL_PRECISION: i32 = -14;

/// A degree-n Bernstein polynomial needs n + 1 addressable control slots.
fn bernstein_control_count(degree: usize) -> CurveResult<usize> {
    degree
        .checked_add(1)
        .ok_or(CurveError::UncertainFiniteCurveProjection {
            reason: UncertaintyReason::StorageUnavailable,
        })
}

/// Convert each power monomial to Bernstein form to obtain the columns
/// of a square change-of-basis matrix. Reject unaddressable dimensions.
fn power_to_rational_bernstein_basis(degree: usize) -> CurveResult<RationalBernsteinBasis> {
    let coefficient_count = bernstein_control_count(degree)?;
    let mut controls =
        crate::policy::require_projection(crate::storage::workspace(coefficient_count))?;
    for _ in 0..coefficient_count {
        let mut row =
            crate::policy::require_projection(crate::storage::workspace(coefficient_count))?;
        row.resize(coefficient_count, HyperRational::zero());
        controls.push(row);
    }
    for power in 0..coefficient_count {
        let mut basis =
            crate::policy::require_projection(crate::storage::workspace(coefficient_count))?;
        basis.resize(coefficient_count, Real::zero());
        basis[power] = Real::one();
        for (control, value) in power_to_bernstein_coefficients(&basis, degree)?
            .into_iter()
            .enumerate()
        {
            controls[control][power] = value
                .exact_rational_ref()
                .expect("a rational basis change remains rational")
                .clone();
        }
    }
    Ok(controls)
}

/// Materialize one control from its nonzero rational weights and the
/// matching coefficient vector. This avoids nested midpoint expressions.
fn rational_bernstein_basis_value(coefficients: &[Real], weights: &[HyperRational]) -> Real {
    debug_assert_eq!(coefficients.len(), weights.len());
    // Controls remain rational coordinates in the original power-coefficient
    // frame. Materializing only the requested sign value prevents recursive
    // averaging from growing a deep `Real` midpoint DAG.
    Real::sum_owned(
        coefficients
            .iter()
            .zip(weights)
            .filter(|(_, weight)| !weight.is_zero())
            .map(|(coefficient, weight)| coefficient * Real::new(weight.clone())),
    )
}

/// Enclose every coefficient at the same precision or decline the entire
/// interval filter when any bound is missing.
fn coefficient_intervals(coefficients: &[Real], precision: i32) -> Option<CoefficientIntervals> {
    coefficients
        .iter()
        .map(|coefficient| coefficient.certified_rational_interval(precision))
        .collect()
}

/// Use nonnegative weights to combine lower and upper bounds separately.
/// Mixed weight signs or an inconclusive enclosure require the exact
/// control expression and can leave the sign undecided.
fn rational_bernstein_basis_sign(
    coefficients: &[Real],
    coefficient_intervals: &CoefficientIntervals,
    weights: &[HyperRational],
    policy: &CurveContext,
) -> Option<RealSign> {
    debug_assert_eq!(coefficients.len(), weights.len());
    debug_assert_eq!(coefficient_intervals.len(), weights.len());
    let zero = HyperRational::zero();
    if weights.iter().any(|weight| weight < &zero) {
        return real_sign(
            &rational_bernstein_basis_value(coefficients, weights),
            policy,
        );
    }
    let mut lower = HyperRational::zero();
    let mut upper = HyperRational::zero();
    for (weight, interval) in weights.iter().zip(coefficient_intervals) {
        lower = &lower + weight * &interval[0];
        upper = &upper + weight * &interval[1];
    }
    if lower > zero {
        return Some(RealSign::Positive);
    }
    if upper < zero {
        return Some(RealSign::Negative);
    }
    if lower.is_zero() && upper.is_zero() {
        return Some(RealSign::Zero);
    }
    real_sign(
        &rational_bernstein_basis_value(coefficients, weights),
        policy,
    )
}

/// Count sign changes between known nonzero endpoints, ignoring zero
/// interior controls. An unknown sign prevents the count.
fn rational_bernstein_sign_variations(
    coefficients: &[Real],
    coefficient_intervals: &CoefficientIntervals,
    controls: &RationalBernsteinBasis,
    start_sign: RealSign,
    end_sign: RealSign,
    policy: &CurveContext,
) -> Option<usize> {
    debug_assert!(start_sign != RealSign::Zero);
    debug_assert!(end_sign != RealSign::Zero);
    let mut previous = start_sign;
    let mut variations = 0_usize;
    for control in &controls[1..controls.len() - 1] {
        let sign =
            rational_bernstein_basis_sign(coefficients, coefficient_intervals, control, policy)?;
        if sign != RealSign::Zero {
            variations += usize::from(previous != sign);
            previous = sign;
        }
    }
    Some(variations + usize::from(previous != end_sign))
}

/// Average two equal-width rows coefficientwise for a half subdivision.
fn midpoint_rational_bernstein_basis(
    first: &[HyperRational],
    second: &[HyperRational],
) -> Vec<HyperRational> {
    first
        .iter()
        .zip(second)
        .map(|(first, second)| HyperRational::average_pair(first, second))
        .collect()
}

/// Split the control rows at one half by de Casteljau averaging. Return
/// both children in increasing local parameter order.
fn subdivide_rational_bernstein_half(
    controls: &RationalBernsteinBasis,
) -> (RationalBernsteinBasis, RationalBernsteinBasis) {
    let mut level = controls.clone();
    let mut left = Vec::with_capacity(controls.len());
    let mut right = Vec::with_capacity(controls.len());
    while !level.is_empty() {
        left.push(level[0].clone());
        right.push(level[level.len() - 1].clone());
        level = level
            .windows(2)
            .map(|pair| midpoint_rational_bernstein_basis(&pair[0], &pair[1]))
            .collect();
    }
    right.reverse();
    (left, right)
}

/// Try the shared division-free isolator on the actual finite interval.
/// Its singleton proof belongs to the original polynomial, including when
/// interval endpoints and coefficients lie in different exact scalar fields.
/// Unavailable signs or repeated roots retain the complete Sturm fallback.
fn exact_nonrational_bernstein_interval_roots(
    polynomial: &BezierParameterPolynomial,
    lower: &Real,
    upper: &Real,
    policy: &CurveContext,
    trace: &mut BezierRootIsolationTrace2,
) -> CurveResult<Option<RootSearch>> {
    use hypersolve::{
        OrderedFieldPolynomialContext, OrderedFieldRootIsolationConfig,
        OrderedFieldRootIsolationStatus, isolate_ordered_field_polynomial_roots,
    };
    if polynomial.degree() < 2
        || polynomial
            .coefficients()
            .iter()
            .all(|x| x.exact_rational_ref().is_some())
    {
        return Ok(None);
    }
    // Hypersolve owns subdivision and root-count evidence; Hypercurve only
    // supplies its existing exact scalar decisions and retains the parameter.
    /// Adapt exact real coefficients to the division-free Bernstein isolator.
    struct ScalarField<'a>(
        /// Run sign queries in the caller's strict predicate pass, even
        /// when the surrounding operation permits approximate decisions.
        &'a CurveContext,
    );
    impl OrderedFieldPolynomialContext<Real> for ScalarField<'_> {
        /// An unavailable required sign sends this attempt back to Sturm isolation.
        type Error = ();
        /// Keep the supplied scalar expression as the constant coefficient.
        fn constant(&mut self, value: &Real) -> Result<Real, ()> {
            Ok(value.clone())
        }
        /// Combine terms in the original real field during subdivision.
        fn add(&mut self, left: &Real, right: &Real) -> Result<Real, ()> {
            Ok(left + right)
        }
        /// Form an exact coefficient product without requesting its sign.
        fn multiply(&mut self, left: &Real, right: &Real) -> Result<Real, ()> {
            Ok(left * right)
        }
        /// Apply a real scale directly so nonrational interval bounds remain exact.
        fn scale(&mut self, value: &Real, scale: &Real) -> Result<Real, ()> {
            Ok(value * scale)
        }
        /// Leave the coefficients unchanged. No common scale is extracted.
        fn normalize_positive_scale(&mut self, _: &mut [Real]) -> Result<(), Self::Error> {
            Ok(())
        }
        /// Require a strict sign for a decision that cannot be deferred.
        fn sign(&mut self, value: &Real) -> Result<Ordering, ()> {
            self.sign_if_separated(value)?.ok_or(())
        }
        /// Return a certified ordering against zero or leave the sign open.
        fn sign_if_separated(&mut self, value: &Real) -> Result<Option<Ordering>, ()> {
            // These signs certify a root, so an approximate terminal decision
            // cannot become part of its reusable algebraic authority.
            Ok(self
                .0
                .strict_predicate_pass(|| real_sign(value, self.0))
                .map(|s| match s {
                    RealSign::Negative => Ordering::Less,
                    RealSign::Zero => Ordering::Equal,
                    RealSign::Positive => Ordering::Greater,
                }))
        }
    }
    let report = match isolate_ordered_field_polynomial_roots(
        polynomial.coefficients().to_vec(),
        lower,
        upper,
        OrderedFieldRootIsolationConfig {
            max_subdivision_depth: 64,
            refinement_steps: 0,
        },
        &mut ScalarField(policy),
    ) {
        Ok(report) => report,
        Err(()) => return Ok(None),
    };
    if report.status != OrderedFieldRootIsolationStatus::Isolated {
        return Ok(None);
    }
    trace.bisections += report.subdivision_steps;
    // Keep represented roots in the existing deflation loop. Adjoining an
    // algebraic parameter for an already represented contact needlessly
    // enlarges every subsequent point, circle and offset coefficient field.
    if let Some(root) = report
        .intervals
        .iter()
        .find_map(|interval| interval.exact_root.as_ref())
    {
        return Ok(Some(RootSearch::RepresentedRoot(root.clone())));
    }
    let strict = policy.strict_counterpart();
    let mut roots = Vec::with_capacity(report.intervals.len());
    for interval in report.intervals {
        let interval = match BezierParameterInterval::try_new_with_policy(
            interval.lower,
            interval.upper,
            &strict,
        )? {
            Classification::Decided(interval) => interval,
            Classification::Uncertain(_) => return Ok(None),
        };
        let mut parameter = BezierAlgebraicParameter2::from_certified_simple_singleton(
            polynomial.clone(),
            interval,
        );
        // Unit Bernstein and Sturm isolation both move singleton brackets
        // inside the requested range. Preserve that construction behavior:
        // a represented root encountered on the way keeps its scalar identity
        // instead of becoming an unnecessary algebraic extension. This is
        // sign-change refinement of an already certified simple singleton.
        let mut remaining = 64;
        while parameter.interval().start() == lower || parameter.interval().end() == upper {
            if remaining == 0 {
                return Ok(None);
            }
            remaining -= 1;
            match refine_algebraic_sign_change(&parameter, 1, &strict) {
                Some(BezierParameter2::Exact(root)) => {
                    return Ok(Some(RootSearch::RepresentedRoot(root)));
                }
                Some(BezierParameter2::Algebraic(refined)) => parameter = refined,
                None => return Ok(None),
            }
            trace.bisections += 1;
        }
        roots.push(BezierParameter2::Algebraic(parameter));
    }
    Ok(Some(RootSearch::Isolated(roots)))
}

/// Isolate roots of a nonrational power polynomial on the unit interval
/// with Bernstein sign variations. Keep disjoint interior singleton brackets
/// and represented midpoints. Decline the whole search on a boundary root,
/// unresolved sign, unseparated cell or work refusal. The caller owns the
/// fallback and observes any terminal signs consumed under `policy`.
fn exact_nonrational_bernstein_unit_roots(
    polynomial: &BezierParameterPolynomial,
    policy: &CurveContext,
    trace: &mut BezierRootIsolationTrace2,
) -> CurveResult<Option<Vec<BezierParameter2>>> {
    if polynomial.degree() < 2
        || polynomial
            .coefficients()
            .iter()
            .all(|coefficient| coefficient.exact_rational_ref().is_some())
    {
        return Ok(None);
    }

    let coefficients = polynomial.coefficients();
    let controls = power_to_rational_bernstein_basis(polynomial.degree())?;
    let Some(coefficient_intervals) =
        coefficient_intervals(coefficients, BERNSTEIN_COEFFICIENT_INTERVAL_PRECISION)
    else {
        return Ok(None);
    };
    let start_sign = match rational_bernstein_basis_sign(
        coefficients,
        &coefficient_intervals,
        &controls[0],
        policy,
    ) {
        Some(RealSign::Positive) => RealSign::Positive,
        Some(RealSign::Negative) => RealSign::Negative,
        Some(RealSign::Zero) | None => return Ok(None),
    };
    let end_sign = match rational_bernstein_basis_sign(
        coefficients,
        &coefficient_intervals,
        &controls[controls.len() - 1],
        policy,
    ) {
        Some(RealSign::Positive) => RealSign::Positive,
        Some(RealSign::Negative) => RealSign::Negative,
        Some(RealSign::Zero) | None => return Ok(None),
    };
    let mut pending = vec![(
        controls,
        Real::zero(),
        Real::one(),
        0_usize,
        true,
        true,
        start_sign,
        end_sign,
    )];
    let mut isolated = Vec::new();
    while let Some((
        controls,
        start,
        end,
        depth,
        touches_start,
        touches_end,
        start_sign,
        end_sign,
    )) = pending.pop()
    {
        trace.maximum_depth = trace.maximum_depth.max(depth);
        let variations = match rational_bernstein_sign_variations(
            coefficients,
            &coefficient_intervals,
            &controls,
            start_sign,
            end_sign,
            policy,
        ) {
            Some(variations) => variations,
            None => return Ok(None),
        };
        trace.interval_root_counts += 1;
        if variations == 0 {
            continue;
        }
        if variations == 1 && !touches_start && !touches_end {
            let interval = match BezierParameterInterval::try_new_with_policy(start, end, policy)? {
                Classification::Decided(interval) => interval,
                Classification::Uncertain(_) => return Ok(None),
            };
            isolated.push(BezierParameter2::Algebraic(
                BezierAlgebraicParameter2::from_certified_simple_singleton(
                    polynomial.clone(),
                    interval,
                ),
            ));
            continue;
        }
        if depth >= 64 {
            return Ok(None);
        }
        if hypersolve::work_budget::consume(hypersolve::work_budget::WorkKind::RootRefinement, 1)
            .is_err()
        {
            return Ok(None);
        }
        let midpoint = Real::average_pair(&start, &end);
        let (left, right) = subdivide_rational_bernstein_half(&controls);
        let midpoint_sign = match rational_bernstein_basis_sign(
            coefficients,
            &coefficient_intervals,
            &left[left.len() - 1],
            policy,
        ) {
            Some(RealSign::Positive) => RealSign::Positive,
            Some(RealSign::Negative) => RealSign::Negative,
            // One variation with nonzero endpoints accounts for exactly
            // one simple interior root. Check the original power basis too.
            // A qualified zero must stay in this operation's observation.
            // The certified-only Sturm fallback cannot replay that decision.
            Some(RealSign::Zero)
                if variations == 1
                    && real_sign(&polynomial.evaluate(&midpoint), policy)
                        == Some(RealSign::Zero) =>
            {
                trace.bisections += 1;
                isolated.push(BezierParameter2::Exact(midpoint));
                continue;
            }
            Some(RealSign::Zero) | None => return Ok(None),
        };
        trace.bisections += 1;
        pending.push((
            right,
            midpoint.clone(),
            end,
            depth + 1,
            false,
            touches_end,
            midpoint_sign,
            end_sign,
        ));
        pending.push((
            left,
            start,
            midpoint,
            depth + 1,
            touches_start,
            false,
            start_sign,
            midpoint_sign,
        ));
    }
    Ok(Some(isolated))
}

/// Try sign-variation isolation for a square-free rational polynomial of
/// degree at least two. Clear denominators by one positive factor. Keep
/// singletons off the original endpoints. A zero split value or ambiguous
/// sign declines this pass. The caller checks for denied work before fallback.
fn exact_rational_square_free_bernstein_unit_roots(
    polynomial: &BezierParameterPolynomial,
    policy: &CurveContext,
    trace: &mut BezierRootIsolationTrace2,
) -> CurveResult<Option<Vec<BezierParameter2>>> {
    if polynomial.degree() < 2
        || polynomial
            .coefficients()
            .iter()
            .any(|coefficient| coefficient.exact_rational_ref().is_none())
    {
        return Ok(None);
    }
    let controls = power_to_bernstein_coefficients(polynomial.coefficients(), polynomial.degree())?;
    // Isolation consumes only coefficient signs. One positive common scale
    // leaves every de Casteljau sign and zero unchanged, while integer initial
    // controls keep all later averages dyadic. Clear the original denominators
    // once instead of repeatedly reducing their odd factors at every level.
    let Some(rationals) = controls
        .iter()
        .map(Real::exact_rational_ref)
        .collect::<Option<Vec<_>>>()
    else {
        return Ok(None);
    };
    let controls = HyperRational::clear_common_denominator_slice(&rationals)
        .into_iter()
        .map(Real::new)
        .collect::<Vec<_>>();
    let endpoint_sign = |value: &Real| match real_sign(value, policy) {
        Some(RealSign::Positive) => Some(RealSign::Positive),
        Some(RealSign::Negative) => Some(RealSign::Negative),
        Some(RealSign::Zero) | None => None,
    };
    let Some(start_sign) = endpoint_sign(&controls[0]) else {
        return Ok(None);
    };
    let Some(end_sign) = endpoint_sign(&controls[controls.len() - 1]) else {
        return Ok(None);
    };
    let variations = |controls: &[Real], start_sign: RealSign, end_sign: RealSign| {
        let mut previous = start_sign;
        let mut variations = 0_usize;
        for control in &controls[1..controls.len() - 1] {
            let sign = real_sign(control, policy)?;
            if sign != RealSign::Zero {
                variations += usize::from(previous != sign);
                previous = sign;
            }
        }
        Some(variations + usize::from(previous != end_sign))
    };
    let mut pending = vec![(
        controls,
        Real::zero(),
        Real::one(),
        0_usize,
        true,
        true,
        start_sign,
        end_sign,
    )];
    let mut isolated = Vec::new();
    while let Some((
        controls,
        start,
        end,
        depth,
        touches_start,
        touches_end,
        start_sign,
        end_sign,
    )) = pending.pop()
    {
        trace.maximum_depth = trace.maximum_depth.max(depth);
        let Some(variation_count) = variations(&controls, start_sign, end_sign) else {
            return Ok(None);
        };
        trace.interval_root_counts += 1;
        if variation_count == 0 {
            continue;
        }
        if variation_count == 1 && !touches_start && !touches_end {
            let interval = match BezierParameterInterval::try_new_with_policy(start, end, policy)? {
                Classification::Decided(interval) => interval,
                Classification::Uncertain(_) => return Ok(None),
            };
            isolated.push(BezierParameter2::Algebraic(
                BezierAlgebraicParameter2::from_certified_simple_singleton(
                    polynomial.clone(),
                    interval,
                ),
            ));
            continue;
        }
        if hypersolve::work_budget::consume(hypersolve::work_budget::WorkKind::RootRefinement, 1)
            .is_err()
        {
            return Ok(None);
        }
        let midpoint = Real::average_pair(&start, &end);
        let (left, right) = subdivide_scalar_bernstein_half(&controls)?;
        let Some(midpoint_sign) = endpoint_sign(&left[left.len() - 1]) else {
            return Ok(None);
        };
        trace.bisections += 1;
        pending.push((
            right,
            midpoint.clone(),
            end,
            depth + 1,
            false,
            touches_end,
            midpoint_sign,
            end_sign,
        ));
        pending.push((
            left,
            start,
            midpoint,
            depth + 1,
            touches_start,
            false,
            start_sign,
            midpoint_sign,
        ));
    }
    Ok(Some(isolated))
}

/// Try scalar low-degree roots and nonrational Bernstein isolation before
/// endpoint deflation and general interval isolation. A denied subdivision
/// ends the operation even if another algorithm could avoid that split.
fn isolate_unit_roots(
    mut coefficients: Vec<Real>,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierRootIsolationResult2>> {
    let mut trace = BezierRootIsolationTrace2::default();
    if coefficients.len() <= 3
        && coefficients
            .iter()
            .any(|coefficient| coefficient.exact_rational_ref().is_none())
        && let Some(result) = exact_nonrational_low_degree_unit_roots(&coefficients, policy)?
    {
        return Ok(result);
    }
    if coefficients
        .iter()
        .any(|coefficient| coefficient.exact_rational_ref().is_none())
    {
        let polynomial = match BezierParameterPolynomial::try_new_power_basis_with_policy(
            coefficients.clone(),
            policy,
        ) {
            Ok(Classification::Decided(polynomial)) => Some(polynomial),
            Err(CurveError::InvalidBezierPolynomial) => None,
            Ok(Classification::Uncertain(reason)) => {
                return Ok(Classification::Uncertain(reason));
            }
            Err(error) => return Err(error),
        };
        if let Some(polynomial) = polynomial {
            if let Some(algebraic) =
                exact_nonrational_bernstein_unit_roots(&polynomial, policy, &mut trace)?
            {
                return ordered_root_isolation_result(algebraic, trace, policy);
            }
            decided!(crate::policy::decided_after_work(()), Ok);
            coefficients = polynomial.coefficients;
        }
    }

    isolate_roots_in_interval(
        coefficients,
        &Real::zero(),
        &Real::one(),
        true,
        trace,
        policy,
    )
}

/// Deflate represented endpoints and interior roots, then order distinct
/// parameters on the closed interval. Only the unit chart can reuse the
/// unit Bernstein basis. A decline permits fallback while work is available.
fn isolate_roots_in_interval(
    mut coefficients: Vec<Real>,
    lower: &Real,
    upper: &Real,
    allow_unit_bernstein: bool,
    mut trace: BezierRootIsolationTrace2,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierRootIsolationResult2>> {
    let mut represented = Vec::new();
    for endpoint in [lower.clone(), upper.clone()] {
        let mut found = false;
        loop {
            if coefficients.len() <= 1 {
                break;
            }
            match real_sign(&Real::eval_poly(&coefficients, &endpoint), policy) {
                Some(RealSign::Zero) => {
                    coefficients = decided!(deflate_at_root(&coefficients, &endpoint), Ok);
                    found = true;
                }
                Some(_) => break,
                None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
            }
        }
        if found {
            represented.push(BezierParameter2::Exact(endpoint));
        }
    }

    loop {
        let polynomial = match BezierParameterPolynomial::try_new_power_basis_with_policy(
            coefficients,
            policy,
        ) {
            Ok(Classification::Decided(polynomial)) => polynomial,
            Err(CurveError::InvalidBezierPolynomial) => break,
            Ok(Classification::Uncertain(reason)) => {
                return Ok(Classification::Uncertain(reason));
            }
            Err(error) => return Err(error),
        };
        let represented_boundaries = represented
            .iter()
            .filter_map(BezierParameter2::scalar)
            .cloned()
            .collect::<Vec<_>>();
        let has_interior_represented_root = represented_boundaries.iter().any(|root| {
            compare_reals(root, lower, policy) == Some(Ordering::Greater)
                && compare_reals(root, upper, policy) == Some(Ordering::Less)
        });
        if allow_unit_bernstein
            && !has_interior_represented_root
            && let Some(mut algebraic) =
                exact_nonrational_bernstein_unit_roots(&polynomial, policy, &mut trace)?
        {
            represented.append(&mut algebraic);
            break;
        }
        decided!(crate::policy::decided_after_work(()), Ok);
        let bernstein_search = if !allow_unit_bernstein && !has_interior_represented_root {
            exact_nonrational_bernstein_interval_roots(
                &polynomial,
                lower,
                upper,
                policy,
                &mut trace,
            )?
        } else {
            None
        };
        let search = match bernstein_search {
            Some(search) => Classification::Decided(search),
            None => search_interval_roots(
                &polynomial,
                &represented_boundaries,
                lower,
                upper,
                policy,
                &mut trace,
            )?,
        };
        match search {
            Classification::Decided(RootSearch::Isolated(mut algebraic)) => {
                represented.append(&mut algebraic);
                break;
            }
            Classification::Decided(RootSearch::RepresentedRoot(root)) => {
                represented.push(BezierParameter2::Exact(root.clone()));
                coefficients = polynomial.coefficients;
                loop {
                    if coefficients.len() <= 1
                        || real_sign(&Real::eval_poly(&coefficients, &root), policy)
                            != Some(RealSign::Zero)
                    {
                        break;
                    }
                    coefficients = decided!(deflate_at_root(&coefficients, &root), Ok);
                }
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }

    ordered_root_isolation_result(represented, trace, policy)
}

/// Materializes roots already representable by the canonical scalar tower.
///
/// Rational-coefficient polynomials retain the established Sturm carrier. For
/// a non-rational linear or quadratic, exact field division and square root
/// can produce roots directly as `Real`. Each candidate must replay its
/// defining polynomial to zero; a scalar tower that cannot certify that
/// identity falls through to the established algebraic carrier. The formula
/// uses no approximate root or inferred coefficient. APPROXIMATE_512 may only
/// terminate the replay equality, as it does elsewhere in Hypercurve.
#[cold]
#[inline(never)]
fn exact_nonrational_low_degree_unit_roots(
    coefficients: &[Real],
    policy: &CurveContext,
) -> CurveResult<Option<Classification<BezierRootIsolationResult2>>> {
    let Some(candidates) = exact_low_degree_root_candidates(coefficients)? else {
        return Ok(None);
    };

    let mut roots = Vec::with_capacity(candidates.len());
    for candidate in candidates {
        match real_sign(&Real::eval_poly(coefficients, &candidate), policy) {
            Some(RealSign::Zero) => {}
            Some(RealSign::Positive | RealSign::Negative) | None => return Ok(None),
        }
        match in_closed_unit_interval(&candidate, policy) {
            Some(true) => roots.push(BezierParameter2::Exact(candidate)),
            Some(false) => {}
            None => return Ok(None),
        }
    }
    Ok(Some(Classification::Decided(BezierRootIsolationResult2 {
        roots,
        trace: BezierRootIsolationTrace2::default(),
    })))
}

/// Order the collected roots without repetition and attach the isolation
/// trace only after every required comparison succeeds.
fn ordered_root_isolation_result(
    represented: Vec<BezierParameter2>,
    trace: BezierRootIsolationTrace2,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierRootIsolationResult2>> {
    decided!(crate::policy::decided_after_work(()), Ok);
    let mut ordered = decided!(crate::storage::workspace(represented.len()), Ok);
    for parameter in represented {
        decided!(
            insert_parameter_ordered(&mut ordered, parameter, policy)?,
            Ok
        );
    }
    Ok(crate::policy::decided_after_work(
        BezierRootIsolationResult2 {
            roots: ordered,
            trace,
        },
    ))
}

/// Partition a residual polynomial at previously removed roots. Reuse
/// Sturm variations and the same sequence in certified singleton brackets.
/// A represented root interrupts the pass for deflation. Invalid counts,
/// refused refinement or uncertain predicates stop the search.
fn search_interval_roots(
    polynomial: &BezierParameterPolynomial,
    represented_roots: &[Real],
    domain_start: &Real,
    domain_end: &Real,
    policy: &CurveContext,
    trace: &mut BezierRootIsolationTrace2,
) -> CurveResult<Classification<RootSearch>> {
    let sequence = match sturm_sequence(polynomial.coefficients(), policy)? {
        Classification::Decided(sequence) => Arc::new(sequence),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    let rational_root_denominator_bound = rational_root_denominator_bound(polynomial);
    trace.sturm_sequence_builds += 1;
    let mut boundaries = vec![domain_start.clone()];
    for root in represented_roots {
        if compare_reals(root, domain_start, policy) == Some(Ordering::Greater)
            && compare_reals(root, domain_end, policy) == Some(Ordering::Less)
        {
            let insert_at = boundaries
                .iter()
                .position(|boundary| {
                    compare_reals(boundary, root, policy) == Some(Ordering::Greater)
                })
                .unwrap_or(boundaries.len());
            if insert_at == 0
                || compare_reals(&boundaries[insert_at - 1], root, policy) != Some(Ordering::Equal)
            {
                boundaries.insert(insert_at, root.clone());
            }
        }
    }
    boundaries.push(domain_end.clone());
    let mut boundary_variations = Vec::with_capacity(boundaries.len());
    for boundary in &boundaries {
        match sturm_point_evidence(&sequence, boundary, policy)? {
            Classification::Decided(SturmPointEvidence::Root) => {
                return Err(CurveError::InvalidBezierAlgebraicParameter);
            }
            Classification::Decided(SturmPointEvidence::NonRoot(variations)) => {
                boundary_variations.push(variations);
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
    let mut pending = boundaries
        .windows(2)
        .zip(boundary_variations.windows(2))
        .rev()
        .map(|(pair, variations)| {
            (
                pair[0].clone(),
                pair[1].clone(),
                variations[0],
                variations[1],
                0_usize,
                true,
                true,
            )
        })
        .collect::<Vec<_>>();
    let mut isolated = Vec::new();
    while let Some((
        start,
        end,
        start_variations,
        end_variations,
        depth,
        touches_start,
        touches_end,
    )) = pending.pop()
    {
        trace.maximum_depth = trace.maximum_depth.max(depth);
        let count = start_variations
            .checked_sub(end_variations)
            .ok_or(CurveError::InvalidBezierAlgebraicParameter)?;
        trace.interval_root_counts += 1;
        if count == 0 {
            continue;
        }
        if count == 1 && !touches_start && !touches_end {
            let interval = decided!(
                BezierParameterInterval::try_new_with_policy(start, end, policy)?,
                Ok
            );
            // `count == 1` above was proved with the cached Sturm sequence.
            // Reusing that certificate avoids rebuilding the identical
            // sequence solely to construct the carrier.
            let parameter = BezierAlgebraicParameter2::from_certified_singleton_with_sturm_sequence(
                polynomial.clone(),
                interval,
                Arc::clone(&sequence),
            );
            match parameter.represented_exact_point_during_isolation(
                policy,
                rational_root_denominator_bound.as_ref(),
                &sequence,
                Some(trace),
            )? {
                Classification::Decided(Some(root)) => {
                    return Ok(Classification::Decided(RootSearch::RepresentedRoot(root)));
                }
                Classification::Decided(None) => {
                    isolated.push(BezierParameter2::Algebraic(parameter));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
            continue;
        }
        if hypersolve::work_budget::consume(hypersolve::work_budget::WorkKind::RootRefinement, 1)
            .is_err()
        {
            return Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
        }
        let midpoint = Real::average_pair(&start, &end);
        let midpoint_variations = match sturm_point_evidence(&sequence, &midpoint, policy)? {
            Classification::Decided(SturmPointEvidence::Root) => {
                return Ok(Classification::Decided(RootSearch::RepresentedRoot(
                    midpoint,
                )));
            }
            Classification::Decided(SturmPointEvidence::NonRoot(variations)) => variations,
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        if midpoint_variations < end_variations || midpoint_variations > start_variations {
            return Err(CurveError::InvalidBezierAlgebraicParameter);
        }
        // The midpoint is a certified non-root and its two variation counts
        // partition the parent's roots. Carry original boundary ownership,
        // discard certified-empty children, and keep refining every live
        // interval without an arbitrary dyadic-depth cutoff.
        trace.bisections += 1;
        if midpoint_variations != end_variations {
            pending.push((
                midpoint.clone(),
                end,
                midpoint_variations,
                end_variations,
                depth + 1,
                false,
                touches_end,
            ));
        } else {
            trace.interval_root_counts += 1;
        }
        if start_variations != midpoint_variations {
            pending.push((
                start,
                midpoint,
                start_variations,
                midpoint_variations,
                depth + 1,
                touches_start,
                false,
            ));
        } else {
            trace.interval_root_counts += 1;
        }
    }
    Ok(Classification::Decided(RootSearch::Isolated(isolated)))
}

/// Insert into the reserved ascending list unless an equal selection is
/// already present. Preserve an undecided comparison without changing the list.
fn insert_parameter_ordered(
    parameters: &mut Vec<BezierParameter2>,
    parameter: BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<()>> {
    let mut insert_at = parameters.len();
    for (index, existing) in parameters.iter().enumerate() {
        match decided!(
            existing.cmp_by_interval_with_policy(&parameter, policy)?,
            Ok
        ) {
            Ordering::Equal => return Ok(Classification::Decided(())),
            Ordering::Greater => {
                insert_at = index;
                break;
            }
            Ordering::Less => {}
        }
    }
    parameters.insert(insert_at, parameter);
    Ok(Classification::Decided(()))
}

/// Convert a nonempty Bernstein net to ascending powers using scaled
/// forward differences. Preserve trailing zeros and form large binomials
/// as integers. A quadratic uses the direct three-term formula.
pub(crate) fn bernstein_to_power_coefficients(values: Vec<Real>) -> CurveResult<Vec<Real>> {
    if let [start, control, end] = values.as_slice() {
        return Ok(quadratic_bernstein_to_power([start, control, end]).into());
    }
    let degree = values
        .len()
        .checked_sub(1)
        .ok_or(CurveError::InvalidBezierPolynomial)?;

    // If `b` stores the Bernstein controls, power coefficient `k` is
    // `binomial(degree, k) * Δ^k b[0]`. Building the forward-difference
    // column in place avoids the old quadratic Pascal triangle and replaces
    // every inner-loop multiplication by one subtraction. `BigUint` keeps
    // the conversion exact beyond the former `u64` binomial ceiling.
    let mut differences = values;
    let mut coefficients =
        crate::policy::require_projection(crate::storage::workspace(differences.len()))?;
    let mut degree_binomial = BigUint::one();
    for power in 0..=degree {
        if power != 0 {
            degree_binomial *= BigUint::from(degree - power + 1);
            degree_binomial /= BigUint::from(power);
            for index in 0..=degree - power {
                differences[index] = &differences[index + 1] - &differences[index];
            }
        }
        coefficients.push(&differences[0] * exact_nonnegative_integer_real(&degree_binomial)?);
    }
    Ok(coefficients)
}

/// Represent ascending powers on the unit interval at the requested degree.
/// Pad absent high powers with zeros. A degree below the supplied coefficient
/// count minus one is invalid. Refused output or scratch rows block the
/// projection. Scalar and arbitrary-precision integer storage is separate.
/// Above degree two, build Pascal rows incrementally and fuse rational
/// products in groups of four. Other coefficients keep their exact Real
/// expressions. Both paths need linear row space and quadratic scalar work.
pub(crate) fn power_to_bernstein_coefficients(
    coefficients: &[Real],
    degree: usize,
) -> CurveResult<Vec<Real>> {
    let count = bernstein_control_count(degree)?;
    if coefficients.len() > count {
        return Err(CurveError::InvalidDegreeElevation);
    }
    use crate::{policy::require_projection, storage::workspace};
    let mut bernstein = require_projection(workspace(count))?;
    // Selected-root predicates overwhelmingly transform affine and quadratic
    // axes.  Keep those conversions out of the arbitrary-degree BigUint
    // machinery: the closed forms are the same exact basis change and retain
    // the general path for every larger (including beyond-u64) binomial.
    let coefficient = |power| coefficients.get(power).cloned().unwrap_or_else(Real::zero);
    if degree == 0 {
        bernstein.push(coefficient(0));
        return Ok(bernstein);
    }
    if degree == 1 {
        let constant = coefficient(0);
        let linear = coefficient(1);
        bernstein.extend([constant.clone(), &constant + linear]);
        return Ok(bernstein);
    }
    if degree == 2 {
        let constant = coefficient(0);
        let linear = coefficient(1);
        let quadratic = coefficient(2);
        let middle = &constant + (linear.clone() / Real::from(2_i8))?;
        let end = &constant + &linear + quadratic;
        bernstein.extend([constant, middle, end]);
        return Ok(bernstein);
    }
    let mut degree_binomials = require_projection(workspace(count))?;
    let mut binomial = BigUint::one();
    for index in 0..=degree {
        degree_binomials.push(exact_nonnegative_integer_real(&binomial)?);
        if index != degree {
            binomial *= BigUint::from(degree - index);
            binomial /= BigUint::from(index + 1);
        }
    }

    let mut exact = require_projection(workspace(coefficients.len()))?;
    for coefficient in coefficients {
        let Some(value) = coefficient.exact_rational_ref() else {
            break;
        };
        exact.push(value);
    }
    let rational = exact.len() == coefficients.len();
    let width = if rational { exact.len() } else { 0 };
    let mut terms = require_projection(workspace(width))?;
    let mut chunks = require_projection(workspace(width.div_ceil(4)))?;
    let mut row = require_projection(workspace(count))?;
    row.push(BigUint::one());
    for index in 0..=degree {
        if index != 0 {
            row.push(BigUint::one());
            for power in (1..index).rev() {
                row[power] = &row[power - 1] + &row[power];
            }
        }
        let value = if rational {
            terms.clear();
            for (power, &value) in exact.iter().take(index + 1).enumerate() {
                let numerator = exact_nonnegative_integer_real(&row[power])?;
                terms.push((value, (numerator / &degree_binomials[power])?));
            }
            // Finish all fused products before combining their rational sums.
            chunks.extend(terms.chunks(4).map(exact_rational_product_sum_chunk));
            Real::new(
                chunks
                    .drain(..)
                    .reduce(|left, right| left + right)
                    .unwrap_or_else(HyperRational::zero),
            )
        } else {
            let mut value = Real::zero();
            for (power, coefficient) in coefficients.iter().enumerate().take(index + 1) {
                let numerator = exact_nonnegative_integer_real(&row[power])?;
                value = &value + coefficient * (numerator / &degree_binomials[power])?;
            }
            value
        };
        bernstein.push(value);
    }
    Ok(bernstein)
}

/// Sum at most four rational products with positive multipliers. Operand
/// signs remain part of each product. An empty chunk contributes zero.
fn exact_rational_product_sum_chunk(terms: &[(&HyperRational, Real)]) -> HyperRational {
    let pair = |index: usize| {
        let (value, weight) = &terms[index];
        [
            *value,
            weight
                .exact_rational_ref()
                .expect("a binomial ratio is an exact rational"),
        ]
    };
    match terms.len() {
        0 => HyperRational::zero(),
        1 => {
            let [value, weight] = pair(0);
            value * weight
        }
        2 => HyperRational::signed_product_sum2([true; 2], [pair(0), pair(1)]),
        3 => HyperRational::signed_product_sum([true; 3], [pair(0), pair(1), pair(2)]),
        4 => HyperRational::signed_product_sum([true; 4], [pair(0), pair(1), pair(2), pair(3)]),
        _ => unreachable!("exact product sums are reduced in four-term chunks"),
    }
}

/// Split a nonempty scalar Bernstein net at one half, returning both
/// children in increasing parameter order with their shared midpoint.
pub(crate) fn subdivide_scalar_bernstein_half(
    controls: &[Real],
) -> CurveResult<(Vec<Real>, Vec<Real>)> {
    if controls.is_empty() {
        return Err(CurveError::InvalidBezierPolynomial);
    }

    let degree = controls.len() - 1;
    let mut work = crate::policy::require_projection(crate::storage::copy(controls))?;
    let mut left = crate::policy::require_projection(crate::storage::workspace(controls.len()))?;
    let mut right = crate::policy::require_projection(crate::storage::workspace(controls.len()))?;
    left.push(work[0].clone());
    right.push(work[degree].clone());
    for level in 1..=degree {
        for index in 0..=degree - level {
            work[index] = Real::average_pair(&work[index], &work[index + 1]);
        }
        left.push(work[0].clone());
        right.push(work[degree - level].clone());
    }
    right.reverse();
    Ok((left, right))
}

/// Embed an unsigned integer exactly, using a machine word when possible
/// and an arbitrary-precision fraction with denominator one otherwise.
pub(crate) fn exact_nonnegative_integer_real(value: &BigUint) -> CurveResult<Real> {
    if let Some(value) = value.to_u64() {
        return Ok(Real::from(value));
    }
    HyperRational::from_bigint_fraction(BigInt::from(value.clone()), BigUint::one())
        .map(Real::new)
        .map_err(Into::into)
}

/// Exact parameter conversion, root selection, replay and work-budget witnesses.
#[cfg(test)]
mod conversion_tests {
    use super::*;

    /// Embed a fixture fraction with a nonzero integer denominator.
    fn rational(numerator: i32, denominator: i32) -> Real {
        (Real::from(numerator) / Real::from(denominator)).unwrap()
    }

    /// Require a strict power-basis polynomial from ascending integer coefficients.
    fn polynomial(coefficients: &[i32]) -> BezierParameterPolynomial {
        match BezierParameterPolynomial::try_new_power_basis_with_policy(
            coefficients.iter().copied().map(Real::from).collect(),
            &CurveContext::STRICT,
        )
        .unwrap()
        {
            Classification::Decided(polynomial) => polynomial,
            Classification::Uncertain(reason) => {
                panic!("polynomial unexpectedly uncertain: {reason:?}")
            }
        }
    }

    /// Select the unique interior root of the fixture polynomial between one half and one.
    fn algebraic_parameter(polynomial: &BezierParameterPolynomial) -> BezierParameter2 {
        let policy = CurveContext::STRICT;
        let interval = match BezierParameterInterval::try_new_with_policy(
            rational(1, 2),
            Real::one(),
            &policy,
        )
        .unwrap()
        {
            Classification::Decided(interval) => interval,
            Classification::Uncertain(reason) => {
                panic!("interval unexpectedly uncertain: {reason:?}")
            }
        };
        match BezierAlgebraicParameter2::try_isolate_with_policy(
            polynomial.clone(),
            interval,
            &policy,
        )
        .unwrap()
        {
            Classification::Decided(parameter) => BezierParameter2::Algebraic(parameter),
            Classification::Uncertain(reason) => {
                panic!("parameter unexpectedly uncertain: {reason:?}")
            }
        }
    }

    /// Request one multiplicity classification and retain any typed uncertainty.
    fn simple_root_classification(
        polynomial: &BezierParameterPolynomial,
        parameter: &BezierParameter2,
        policy: &CurveContext,
    ) -> Classification<bool> {
        polynomial
            .simple_root_classifications(std::slice::from_ref(parameter), policy)
            .unwrap()
            .pop()
            .expect("one parameter produces one classification")
    }

    /// Extract a required decision or identify the failing fixture and reason.
    fn decided<T>(classification: Classification<T>, context: &str) -> T {
        match classification {
            Classification::Decided(value) => value,
            Classification::Uncertain(reason) => {
                panic!("{context} unexpectedly uncertain: {reason:?}")
            }
        }
    }

    /// A double root obstructs a regular interval even at one of its bounds.
    /// Exercise both endpoints, an interior root and a disjoint interval.
    #[test]
    fn closed_interval_rootlessness_keeps_endpoint_and_interior_roots() {
        let square = polynomial(&[1, -4, 4]);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (lo, hi, rootless) in [
                (0, 1, true),
                (0, 2, false),
                (2, 3, false),
                (1, 3, false),
                (2, 2, false),
                (3, 3, true),
            ] {
                let interval =
                    BezierParameterInterval::try_new(rational(lo, 4), rational(hi, 4)).unwrap();
                assert_eq!(
                    square
                        .is_rootless_on_closed_interval(&interval, &policy)
                        .unwrap(),
                    Classification::Decided(rootless)
                );
            }
        }
    }

    /// A rejected scalar query cannot populate the singleton's shared cache.
    /// A live retry may recover 1/2 and share it with a clone.
    #[test]
    fn scalar_witness_refusal_leaves_the_linear_cache_cold() {
        let root = crate::test_support::strict_parameter(vec![r!(-1), r!(2)], r!(0), r!(1));
        let other = root.clone();
        crate::test_support::after_denial(|| {
            let result = root.represented_exact_point();
            assert_eq!(other.scalar(), None);
            assert!(
                matches!(result, Err(crate::ExactCurveError::Blocked(blocker))
                if blocker.reason() == UncertaintyReason::BudgetExhausted)
            );
        });
        assert_eq!(root.represented_exact_point().unwrap(), Some(r!(1 / 2)));
        assert_eq!(other.scalar(), Some(&r!(1 / 2)));
    }

    /// A cached witness permits a zero-charge query in a live scope.
    /// It cannot override a refusal recorded by an enclosing operation.
    #[test]
    fn scalar_witness_refusal_blocks_a_warm_linear_hit() {
        use hypersolve::work_budget::{WorkBudget, with_budget};
        let root = crate::test_support::strict_parameter(vec![r!(-1), r!(2)], r!(0), r!(1));
        assert_eq!(root.represented_exact_point().unwrap(), Some(r!(1 / 2)));
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let query = || root.represented_exact_point_with_policy(&policy);
            crate::test_support::after_denial(|| {
                assert_eq!(
                    query(),
                    Ok(Classification::Uncertain(
                        UncertaintyReason::BudgetExhausted
                    ))
                );
            });
            assert_eq!(
                with_budget(WorkBudget::ZERO, query).result.unwrap(),
                Ok(Classification::Decided(Some(r!(1 / 2))))
            );
        }
    }

    /// Failure to find a rational witness for √(1/2) is a cacheable search
    /// result only for work that completed. Neither search rules out an exact radical.
    #[test]
    fn scalar_witness_refusal_preserves_optional_search_state() {
        let root = crate::test_support::sqrt_half_parameter();
        let exhausted = || {
            root.data
                .shared
                .point_reconstruction_exhausted
                .load(AtomicOrdering::Relaxed)
        };
        for complete in [false, true] {
            assert_eq!(exhausted(), complete);
            crate::test_support::after_denial(|| {
                let result = root.represented_exact_point();
                assert_eq!(exhausted(), complete);
                assert!(
                    matches!(result, Err(crate::ExactCurveError::Blocked(blocker))
                    if blocker.reason() == UncertaintyReason::BudgetExhausted)
                );
            });
            assert_eq!(root.represented_exact_point().unwrap(), None);
        }
        assert_eq!(root.scalar(), None);
    }

    /// The optional isolation shortcut must leave a skipped rational search
    /// retryable, including after refusal with an available Sturm chain.
    #[test]
    fn scalar_witness_refusal_during_isolation_cannot_cache_a_miss() {
        let root = crate::test_support::sqrt_half_parameter();
        let policy = CurveContext::STRICT;
        let chain = crate::test_support::decided_ok(root.retained_sturm_sequence(&policy));
        let query = || root.represented_exact_point_during_isolation(&policy, None, &chain, None);
        crate::test_support::after_denial(|| {
            let result = query();
            assert!(
                !root
                    .data
                    .shared
                    .point_reconstruction_exhausted
                    .load(AtomicOrdering::Relaxed)
            );
            assert_eq!(
                result,
                Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            );
        });
        assert_eq!(query(), Ok(Classification::Decided(None)));
        assert!(
            root.data
                .shared
                .point_reconstruction_exhausted
                .load(AtomicOrdering::Relaxed)
        );
    }

    /// A native projection may recover the positive radical after a denied
    /// attempt. It must leave the general selected-field carrier unchanged.
    #[test]
    fn scalar_witness_refusal_blocks_native_quadratic_projection() {
        let root = crate::test_support::sqrt_half_parameter();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let query = || root.represented_quadratic_point_with_policy(&policy);
            crate::test_support::after_denial(|| {
                assert_eq!(
                    query(),
                    Ok(Classification::Uncertain(
                        UncertaintyReason::BudgetExhausted
                    ))
                );
            });
            let point = crate::test_support::decided_ok(query()).unwrap();
            assert_eq!(real_sign(&point, &policy), Some(RealSign::Positive));
            assert_eq!(
                compare_reals(&(&point * &point), &r!(1 / 2), &policy),
                Some(Ordering::Equal)
            );
            assert_eq!(root.scalar(), None);
        }
    }

    /// Direct parameters need no reconstruction. Promoting a range with two
    /// such endpoints still requires the shared operation to be live.
    #[test]
    fn scalar_witness_refusal_blocks_an_already_represented_range() {
        let range = BezierParameterRange2::try_new(
            BezierParameter2::Exact(r!(1)),
            BezierParameter2::Exact(r!(0)),
        )
        .unwrap();
        crate::test_support::after_denial(|| {
            assert!(matches!(range.promote_represented_exact_endpoints(),
                Err(crate::ExactCurveError::Blocked(blocker)) if blocker.reason() == UncertaintyReason::BudgetExhausted));
        });
        assert_eq!(range.promote_represented_exact_endpoints().unwrap(), range);
    }

    /// Even after exact evaluation finishes, refusal before cache publication
    /// must leave both the positive and negative entries open for retry.
    #[test]
    fn scalar_witness_refusal_precedes_shared_publication() {
        for (root, value) in [
            (crate::test_support::sqrt_half_parameter(), None),
            (
                crate::test_support::strict_parameter(vec![r!(-1), r!(2)], r!(0), r!(1)),
                Some(r!(1 / 2)),
            ),
        ] {
            crate::test_support::after_denial(|| {
                let result = root
                    .cache_decided_represented_exact_point(Classification::Decided(value.clone()));
                assert_eq!(root.scalar(), None);
                assert!(
                    !root
                        .data
                        .shared
                        .point_reconstruction_exhausted
                        .load(AtomicOrdering::Relaxed)
                );
                assert_eq!(
                    result,
                    Ok(Classification::Uncertain(
                        UncertaintyReason::BudgetExhausted
                    ))
                );
            });
            assert_eq!(root.represented_exact_point().unwrap(), value);
        }
    }

    /// The coordinate-image path supplies coefficients and bounds directly.
    /// Retry on the negative branch of 4t² − 1 without a parameter cache.
    #[test]
    fn scalar_witness_refusal_blocks_a_standalone_quadratic() {
        let coefficients = [r!(-1), r!(0), r!(4)];
        let query =
            || selected_quadratic_scalar(&coefficients, &r!(-1), &r!(0), &CurveContext::STRICT);
        crate::test_support::after_denial(|| {
            assert_eq!(
                query(),
                Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            );
        });
        assert_eq!(query(), Ok(Classification::Decided(Some(r!(-1 / 2)))));
    }

    /// Cache reuse alone cannot serve a Sturm request in an already denied scope.
    /// A subsequent live lookup still shares the original sequence.
    #[test]
    fn scalar_witness_refusal_blocks_a_warm_sturm_chain() {
        let root = crate::test_support::sqrt_half_parameter();
        let query = || root.retained_sturm_sequence(&CurveContext::STRICT);
        let original = crate::test_support::decided_ok(query());
        crate::test_support::after_denial(|| {
            assert!(matches!(
                query(),
                Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            ));
        });
        assert!(Arc::ptr_eq(
            &original,
            &crate::test_support::decided_ok(query())
        ));
    }

    /// A second root on the first enclosure boundary obstructs that bracket only.
    /// The compact parameter 1/√2 maps to 1 + √2, strictly above the dyadic neighbor.
    #[test]
    fn incident_ray_retries_a_neighboring_root_on_the_trial_bracket() {
        let compact = (Real::one() / Real::from(2).sqrt().unwrap()).unwrap();
        let mapped = (&compact / (Real::one() - &compact)).unwrap();
        let [lo, hi] = mapped
            .certified_rational_interval(-16)
            .unwrap()
            .map(Real::new);
        let source = BezierParameterPolynomial::try_new_power_basis(vec![
            lo.clone(),
            &lo * Real::from(2) - Real::one(),
            -&lo - Real::from(2),
            Real::one(),
        ])
        .unwrap();
        let trial = BezierParameterInterval::try_new(lo.clone(), hi).unwrap();
        assert!(matches!(
            source.root_count_in_interval(&trial),
            Err(crate::ExactCurveError::Invalid {
                cause: CurveError::InvalidBezierAlgebraicParameter,
                ..
            })
        ));
        let root = map_compact_incident_ray_root(
            &source,
            BezierParameter2::Exact(compact),
            &Real::zero(),
            BezierParameterRayDirection2::Increasing,
        )
        .unwrap();
        let BezierParameter2::Algebraic(root) = root else {
            panic!("the finer enclosure must retain the source polynomial")
        };
        assert_eq!(root.polynomial(), &source);
        assert_eq!(source.root_count_in_interval(root.interval()).unwrap(), 1);
        let expected = Real::one() + Real::from(2).sqrt().unwrap();
        let point = root.represented_exact_point().unwrap().unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            assert_eq!(
                compare_reals(&point, &expected, &policy),
                Some(Ordering::Equal)
            );
            assert_eq!(
                compare_reals(root.interval().start(), &lo, &policy),
                Some(Ordering::Greater)
            );
        }
    }

    /// Refusal during transport of the last compact root cannot publish a
    /// scalar fallback. A fresh attempt recovers the exterior source singleton.
    #[test]
    fn incident_ray_transport_observes_refused_work() {
        let source = polynomial(&[-1, -2, 1]);
        let compact = (Real::one() / Real::from(2).sqrt().unwrap()).unwrap();
        let query = || {
            map_compact_incident_ray_root(
                &source,
                BezierParameter2::Exact(compact.clone()),
                &Real::zero(),
                BezierParameterRayDirection2::Increasing,
            )
        };
        crate::test_support::after_denial(|| {
            assert!(matches!(
                query(),
                Err(CurveError::UncertainFiniteCurveProjection {
                    reason: UncertaintyReason::BudgetExhausted
                })
            ));
        });
        let BezierParameter2::Algebraic(root) = query().unwrap() else {
            panic!("expected a retained source singleton")
        };
        assert_eq!(root.polynomial(), &source);
        assert_eq!(source.root_count_in_interval(root.interval()).unwrap(), 1);
    }

    /// Keep the solver's storage diagnostic when projecting an incomplete
    /// parameter proof. Only an unresolved sign requests scalar refinement.
    #[test]
    fn sturm_storage_is_distinct_from_sign_uncertainty() {
        use hypersolve::root_isolation::SturmError;
        assert_eq!(
            sturm_evidence::<usize>(Err(SturmError::StorageUnavailable)),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(
            sturm_evidence::<usize>(Err(SturmError::Undecided)),
            Classification::Uncertain(UncertaintyReason::RealSign)
        );
    }

    /// A denied Sturm query cannot count a rational root even when both
    /// endpoint signs are cheap. The same interval remains valid for retry.
    #[test]
    fn refused_sturm_count_preserves_the_public_blocker() {
        let line = polynomial(&[-1, 2]);
        let interval = BezierParameterInterval::try_new(Real::zero(), Real::one()).unwrap();
        crate::test_support::after_denial(|| {
            assert!(matches!(line.root_count_in_interval(&interval),
                Err(crate::ExactCurveError::Blocked(blocker))
                    if blocker.reason() == UncertaintyReason::BudgetExhausted));
        });
        assert_eq!(line.root_count_in_interval(&interval).unwrap(), 1);
    }

    /// Closed-interval exclusion requires a live query for both a root
    /// on the lower bound and a disjoint interval.
    #[test]
    fn refused_sturm_exclusion_does_not_classify_a_boundary() {
        let line = polynomial(&[0, 1]);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for start in [0, 1] {
                let interval =
                    BezierParameterInterval::try_new(Real::from(start), Real::from(2)).unwrap();
                let query = || line.is_rootless_on_closed_interval(&interval, &policy);
                crate::test_support::after_denial(|| {
                    assert_eq!(
                        query(),
                        Ok(Classification::Uncertain(
                            UncertaintyReason::BudgetExhausted
                        ))
                    );
                });
                assert_eq!(query(), Ok(Classification::Decided(start == 1)));
            }
        }
    }

    /// Retaining the chain cannot turn denied point work into a complete count.
    /// Retry with that same chain at two nonroot bounds.
    #[test]
    fn refused_sturm_count_with_a_retained_sequence() {
        let source = polynomial(&[-2, 0, 1]);
        let interval = BezierParameterInterval::try_new(Real::one(), Real::from(2)).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let sequence =
                crate::test_support::decided_ok(sturm_sequence(source.coefficients(), &policy));
            let query =
                || source.root_count_in_interval_with_sequence(&interval, &sequence, &policy);
            crate::test_support::after_denial(|| {
                assert_eq!(
                    query(),
                    Ok(Classification::Uncertain(
                        UncertaintyReason::BudgetExhausted
                    ))
                );
            });
            assert_eq!(query(), Ok(Classification::Decided(1)));
        }
    }

    /// Isolate two close positive roots in increasing order. The lower
    /// dyadic root coincides with a trial bound for the upper irrational root.
    #[test]
    fn incident_ray_keeps_both_neighbors_in_distance_order() {
        let upper = Real::one() + Real::from(2).sqrt().unwrap();
        let lower = Real::new(upper.certified_rational_interval(-16).unwrap()[0].clone());
        let source = BezierParameterPolynomial::try_new_power_basis(vec![
            &lower * &upper,
            -(&lower + &upper),
            Real::one(),
        ])
        .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let roots =
                crate::test_support::decided_ok(source.isolate_incident_ray_roots_with_policy(
                    &Real::zero(),
                    BezierParameterRayDirection2::Increasing,
                    &policy,
                ));
            assert_eq!(roots.len(), 2);
            for (root, value) in roots.iter().zip([&lower, &upper]) {
                assert_eq!(
                    root.cmp_by_refinement_with_policy(
                        &BezierParameter2::Exact(value.clone()),
                        &policy
                    )
                    .unwrap(),
                    Classification::Decided(Ordering::Equal)
                );
            }
        }
    }

    /// Check both incident directions and require the nearer root first on each ray.
    #[test]
    fn incident_ray_isolation_orders_exact_roots_away_from_the_anchor() {
        let policy = CurveContext::STRICT;
        let increasing = decided(
            polynomial(&[6, -5, 1])
                .isolate_incident_ray_roots_with_policy(
                    &Real::one(),
                    BezierParameterRayDirection2::Increasing,
                    &policy,
                )
                .unwrap(),
            "increasing incident ray",
        );
        assert_eq!(
            increasing,
            vec![
                BezierParameter2::Exact(Real::from(2_i8)),
                BezierParameter2::Exact(Real::from(3_i8)),
            ]
        );

        let decreasing = decided(
            polynomial(&[2, 3, 1])
                .isolate_incident_ray_roots_with_policy(
                    &Real::zero(),
                    BezierParameterRayDirection2::Decreasing,
                    &policy,
                )
                .unwrap(),
            "decreasing incident ray",
        );
        assert_eq!(
            decreasing,
            vec![
                BezierParameter2::Exact(Real::from(-1_i8)),
                BezierParameter2::Exact(Real::from(-2_i8)),
            ]
        );
    }

    /// For t = 1/(1−u), the root of 2u² − 4u + 1 in (0, 1/2)
    /// selects the positive root of t² − 2. Refusal to retain the
    /// source coefficients must block transport, leaving the compact
    /// selection usable for another attempt.
    #[test]
    fn incident_ray_retries_source_polynomial_storage() {
        let source = polynomial(&[-2, 0, 1]);
        let compact = crate::test_support::strict_parameter(
            vec![r!(1), r!(-4), r!(2)],
            Real::zero(),
            r!(1 / 2),
        );
        let transport = || {
            map_compact_incident_ray_root(
                &source,
                BezierParameter2::Algebraic(compact.clone()),
                &Real::one(),
                BezierParameterRayDirection2::Increasing,
            )
        };
        assert!(matches!(
            crate::storage::with_refused_workspace(3, 0, transport),
            Err(CurveError::UncertainFiniteCurveProjection {
                reason: UncertaintyReason::StorageUnavailable
            })
        ));
        let BezierParameter2::Algebraic(root) = transport().unwrap() else {
            panic!("source equation lost")
        };
        assert_eq!(root.polynomial(), &source);
        assert_eq!(root.interval().start(), &Real::one());
        assert_eq!(root.interval().end(), &r!(2));
    }

    /// Keep the source equation for an exterior square root of two and verify its selected
    /// side under both policies.
    #[test]
    fn incident_ray_isolation_retains_irrational_exterior_root_authority() {
        let source = polynomial(&[-2, 0, 1]);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let roots = decided(
                source
                    .isolate_incident_ray_roots_with_policy(
                        &Real::one(),
                        BezierParameterRayDirection2::Increasing,
                        &policy,
                    )
                    .unwrap(),
                "irrational incident ray",
            );
            let [BezierParameter2::Algebraic(root)] = roots.as_slice() else {
                panic!("the exterior irrational root must retain algebraic evidence")
            };
            assert_eq!(root.polynomial(), &source);
            assert_eq!(
                compare_reals(root.interval().start(), &Real::one(), &policy),
                Some(Ordering::Greater)
            );
            assert_eq!(
                source.simple_root_classifications(&roots, &policy).unwrap(),
                vec![Classification::Decided(true)]
            );
        }
    }

    /// Repeat inverse chart pairs and check the normalized identity rows,
    /// original selection and separation from its conjugate.
    #[test]
    fn composed_projective_charts_share_one_root_without_growing_history_or_scale() {
        let source = algebraic_parameter(&polynomial(&[-1, 0, 2]));
        let BezierParameter2::Algebraic(original) = &source else {
            unreachable!()
        };
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let mut current = source.clone();
            // These inverse matrices multiply to -3 times the identity.
            for _ in 0..4 {
                current = decided(
                    current
                        .projective_image_unbounded(
                            &[Real::one(), Real::one()],
                            &[Real::from(-2), Real::one()],
                            &policy,
                        )
                        .unwrap(),
                    "forward chart",
                );
                current = decided(
                    current
                        .projective_image_unbounded(
                            &[Real::one(), Real::from(2)],
                            &[-Real::one(), Real::one()],
                            &policy,
                        )
                        .unwrap(),
                    "inverse chart",
                );
                let BezierParameter2::Algebraic(mapped) = &current else {
                    unreachable!()
                };
                let chart = mapped.data.projective_source.as_ref().unwrap();
                assert!(chart.root.data.projective_source.is_none());
                assert!(Arc::ptr_eq(&chart.root.data.shared, &original.data.shared));
                assert_eq!(chart.numerator, [Real::zero(), Real::one()]);
                assert_eq!(chart.denominator, [Real::one(), Real::zero()]);
            }
            let refined = crate::test_support::decided_ok(
                current.clone().refined_isolating_interval(8, &policy),
            );
            let (BezierParameter2::Algebraic(mapped), BezierParameter2::Algebraic(refined)) =
                (&current, &refined)
            else {
                unreachable!()
            };
            assert!(Arc::ptr_eq(
                mapped.data.projective_source.as_ref().unwrap(),
                refined.data.projective_source.as_ref().unwrap()
            ));
            assert_eq!(
                refined.projective_map_from(original),
                Some(([Real::zero(), Real::one()], [Real::one(), Real::zero()]))
            );
            let conjugate = BezierAlgebraicParameter2::from_certified_singleton(
                original.polynomial().clone(),
                BezierParameterInterval {
                    start: -Real::one(),
                    end: -rational(1, 2),
                },
            );
            assert!(
                refined.projective_map_from(&conjugate).is_none(),
                "a shared polynomial cannot identify different selected roots"
            );
        }
    }

    /// Recognize independent nested brackets for one root and reject an identity chart for
    /// the conjugate selection.
    #[test]
    fn independent_singleton_charts_reuse_nested_root_identity() {
        let source = algebraic_parameter(&polynomial(&[-1, 0, 2]));
        let BezierParameter2::Algebraic(original) = &source else {
            unreachable!()
        };
        // Both certificates select sqrt(1/2), but share neither allocation
        // nor refinement history. The narrow interval lies strictly inside
        // the original interval [1/2,1].
        let independent = BezierAlgebraicParameter2::from_certified_singleton(
            original.polynomial().clone(),
            BezierParameterInterval {
                start: rational(2, 3),
                end: rational(3, 4),
            },
        );
        assert!(!Arc::ptr_eq(
            &original.data.shared,
            &independent.data.shared
        ));
        let identity = Some(([Real::zero(), Real::one()], [Real::one(), Real::zero()]));
        assert!(independent.projective_map_from(original) == identity);
        assert!(original.projective_map_from(&independent) == identity);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let mapped = decided(
                BezierParameter2::Algebraic(independent.clone())
                    .affine_image_unbounded(&Real::from(2_i8), &Real::one(), &policy)
                    .unwrap(),
                "independent affine image",
            );
            let BezierParameter2::Algebraic(mapped) = mapped else {
                unreachable!()
            };
            assert!(
                mapped.projective_map_from(original)
                    == Some(([Real::one(), Real::from(2_i8)], [Real::one(), Real::zero()])),
                "the independent source certificate must survive its exact chart"
            );
        }
        // These certified singleton intervals overlap, but select opposite
        // roots. Overlap alone must never manufacture an identity chart.
        let conjugate = BezierAlgebraicParameter2::from_certified_singleton(
            original.polynomial().clone(),
            BezierParameterInterval {
                start: -Real::one(),
                end: rational(2, 3),
            },
        );
        assert!(original.projective_map_from(&conjugate).is_none());
        assert!(conjugate.projective_map_from(original).is_none());
    }

    /// Map the positive square root of two across charts whose poles can
    /// lie inside its bracket. Compare with direct evaluation under both policies.
    #[test]
    fn projective_images_preserve_exterior_singletons_across_unused_poles() {
        let root = Real::from(2).sqrt().unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            // This singleton straddles the first map's pole at 3/2.
            let interval = decided(
                BezierParameterInterval::try_new_with_policy(Real::one(), Real::from(2), &policy)
                    .unwrap(),
                "wide singleton",
            );
            let source =
                BezierParameter2::Algebraic(BezierAlgebraicParameter2::from_certified_singleton(
                    polynomial(&[-2, 0, 1]),
                    interval,
                ));
            for (numerator, denominator) in [
                ([2, 3], [-3, 2]),
                ([2, 3], [3, 2]),
                ([2, 4], [1, 2]),
                ([-2, 3], [2, 0]),
            ] {
                let numerator = numerator.map(Real::from);
                let denominator = denominator.map(Real::from);
                let expected = ((&numerator[0] + &numerator[1] * &root)
                    / (&denominator[0] + &denominator[1] * &root))
                    .unwrap();
                for source in [&source, &BezierParameter2::Exact(root.clone())] {
                    let outcome = crate::policy::resolve_certified_operation(&policy, |attempt| {
                        source.projective_image_unbounded(&numerator, &denominator, attempt)
                    })
                    .unwrap();
                    assert_eq!(outcome.certainty, crate::CurveCertainty::Certified);
                    let mapped = decided(outcome.value, "finite projective image");
                    assert_eq!(
                        mapped
                            .cmp_by_refinement_with_policy(
                                &BezierParameter2::Exact(expected.clone()),
                                &policy
                            )
                            .unwrap(),
                        Classification::Decided(Ordering::Equal)
                    );
                    if numerator != [Real::from(2), Real::from(4)] {
                        let inverse_numerator = [numerator[0].clone(), -denominator[0].clone()];
                        let inverse_denominator = [-numerator[1].clone(), denominator[1].clone()];
                        let returned = decided(
                            mapped
                                .projective_image_unbounded(
                                    &inverse_numerator,
                                    &inverse_denominator,
                                    &policy,
                                )
                                .unwrap(),
                            "inverse projective chart",
                        );
                        assert_eq!(
                            returned
                                .cmp_by_refinement_with_policy(source, &policy)
                                .unwrap(),
                            Classification::Decided(Ordering::Equal)
                        );
                    }
                }
            }
            assert_eq!(
                BezierParameter2::Exact(Real::from(2))
                    .projective_image_unbounded(
                        &[Real::one(), Real::zero()],
                        &[Real::from(-2), Real::one()],
                        &policy
                    )
                    .unwrap(),
                Classification::Uncertain(UncertaintyReason::Boundary)
            );
            for source in [&source, &BezierParameter2::Exact(root.clone())] {
                for (anchor, direction) in [
                    (Real::from(2), BezierParameterRayDirection2::Increasing),
                    (Real::zero(), BezierParameterRayDirection2::Decreasing),
                ] {
                    assert!(matches!(
                        source.incident_ray_compact_parameter(&anchor, direction, &policy),
                        Err(CurveError::InvalidBezierParameter)
                    ));
                }
            }
        }
    }

    /// The radius-15/4 line/parabola fillet reduces after squaring to
    /// (2t − 15/4)²(1 + t²) − (15t/4)². Adding an unresolved zero keeps
    /// the same root at 3/4 but requires a qualified midpoint decision.
    #[test]
    fn bernstein_midpoint_qualification_stays_local() {
        let polynomial = BezierParameterPolynomial::try_new_power_basis(vec![
            rational(225, 16) + crate::test_support::terminally_unresolved_zero(),
            r!(-15),
            r!(4),
            r!(-15),
            r!(4),
        ])
        .unwrap();
        let strict = || {
            assert!(matches!(
                polynomial.isolate_unit_interval_roots(),
                Err(crate::ExactCurveError::Blocked(blocker))
                    if blocker.reason() == UncertaintyReason::RealSign
            ))
        };
        strict();
        let outcome =
            crate::provisional(|| polynomial.isolate_unit_interval_roots_with_trace().unwrap());
        assert!(!outcome.is_certified());
        let result = outcome.into_unverified();
        assert_eq!(result.roots(), &[BezierParameter2::Exact(rational(3, 4))]);
        assert_eq!(result.trace().sturm_sequence_builds(), 0);
        assert_eq!(result.trace().bisections(), 2);
        strict();
    }

    /// The two halves of π(t + 1)(4t − 1)(4t − 3) have separate
    /// midpoint roots. Finishing one half must leave the other pending.
    #[test]
    fn bernstein_midpoint_keeps_the_sibling_cell() {
        let polynomial = BezierParameterPolynomial::try_new_power_basis(
            [3, -13, 0, 16].map(|n| Real::from(n) * Real::pi()).to_vec(),
        )
        .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let outcome = crate::policy::resolve_certified_operation(&policy, |policy| {
                polynomial.isolate_unit_interval_roots_with_trace_with_policy(policy)
            })
            .unwrap();
            assert_eq!(outcome.certainty, crate::CurveCertainty::Certified);
            let result = crate::test_support::decided(outcome.value);
            assert_eq!(
                result.roots(),
                &[
                    BezierParameter2::Exact(rational(1, 4)),
                    BezierParameter2::Exact(rational(3, 4))
                ]
            );
            assert_eq!(result.trace().sturm_sequence_builds(), 0);
            assert_eq!(result.trace().bisections(), 3);
        }
    }

    /// Refusal before or during subdivision must survive fallback. A fresh
    /// scope can still isolate the sole unit root of π(8t³ + 8t − 5).
    #[test]
    fn bernstein_midpoint_preserves_refusal_and_retry() {
        use hypersolve::work_budget::{WorkBudget, with_budget};
        let polynomial = BezierParameterPolynomial::try_new_power_basis(
            [-5, 8, 0, 8].map(|n| Real::from(n) * Real::pi()).to_vec(),
        )
        .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let isolate = || {
                polynomial
                    .isolate_unit_interval_roots_with_policy(&policy)
                    .unwrap()
            };
            let refused = || {
                assert_eq!(
                    isolate(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                )
            };
            crate::test_support::after_denial(refused);
            let attempt = with_budget(WorkBudget::ZERO, refused);
            assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::RootRefinement);
            assert_eq!(
                crate::test_support::decided(isolate()),
                vec![BezierParameter2::Exact(rational(1, 2))]
            );
        }
    }

    /// Three variations are possible for π(4t − 1)(2t − 1)(4t − 3).
    /// The root at 1/2 cannot discharge the whole unit interval.
    #[test]
    fn bernstein_midpoint_with_other_roots_requires_fallback() {
        let polynomial = BezierParameterPolynomial::try_new_power_basis(
            [-3, 22, -48, 32]
                .map(|n| Real::from(n) * Real::pi())
                .to_vec(),
        )
        .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            assert!(
                exact_nonrational_bernstein_unit_roots(
                    &polynomial,
                    &policy,
                    &mut BezierRootIsolationTrace2::default(),
                )
                .unwrap()
                .is_none()
            );
            let roots = crate::test_support::decided_ok(
                polynomial.isolate_unit_interval_roots_with_policy(&policy),
            );
            assert_eq!(roots.len(), 3);
            for (root, numerator) in roots.iter().zip(1..=3) {
                let expected = BezierParameter2::Exact(rational(numerator, 4));
                assert!(crate::test_support::decided_ok(
                    root.same_value(&expected, &policy)
                ));
            }
        }
    }

    /// Even a polynomial with no sign variations must respect a refusal
    /// from an enclosing solve. The same positive polynomial needs no splits
    /// in a fresh scope with a zero subdivision allowance.
    #[test]
    fn bernstein_empty_cell_checks_the_enclosing_budget() {
        use hypersolve::work_budget::{WorkBudget, with_budget};
        let polynomial =
            BezierParameterPolynomial::try_new_power_basis(vec![Real::pi(), r!(0), r!(0), r!(1)])
                .unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let isolate = || {
                polynomial
                    .isolate_unit_interval_roots_with_policy(&policy)
                    .unwrap()
            };
            crate::test_support::after_denial(|| {
                assert_eq!(
                    isolate(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                );
            });
            let retry = with_budget(WorkBudget::ZERO, isolate);
            assert_eq!(retry.result.unwrap(), Classification::Decided(Vec::new()));
        }
    }

    /// Strict subtraction of ∛2 and √2 needs a promotion when both
    /// brackets are (1,2]. Refusal cannot become a missing order.
    #[test]
    fn root_comparison_preserves_difference_denial() {
        use hypersolve::work_budget::{WorkBudget, WorkKind, with_budget};
        let select = |row| {
            BezierParameter2::Algebraic(crate::test_support::strict_parameter(
                row,
                Real::one(),
                Real::from(2),
            ))
        };
        let left = select(vec![
            Real::from(-2),
            Real::zero(),
            Real::zero(),
            Real::one(),
        ]);
        let right = select(vec![Real::from(-2), Real::zero(), Real::one()]);
        let run = || {
            compare_parameters_by_exact_difference(&left, &right, None, None, &CurveContext::STRICT)
        };
        let denied = with_budget(WorkBudget::ZERO, || {
            assert_eq!(
                run(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            )
        });
        assert_eq!(
            denied.result.unwrap_err().kind(),
            WorkKind::AlgebraicPromotion
        );
        assert_eq!(run(), Classification::Decided(Some(Ordering::Less)));
    }

    /// An already refused scope cannot publish cheap equality or inequality.
    /// In a fresh scope both exact scalar comparisons need zero refinements.
    #[test]
    fn parameter_order_preserves_refusal_even_for_known_scalars() {
        use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
        let first = BezierParameter2::Exact(rational(1, 3));
        let second = BezierParameter2::Exact(rational(1, 2));
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (other, expected) in [(&first, Ordering::Equal), (&second, Ordering::Less)] {
                let refused = with_budget(WorkBudget::ZERO, || {
                    consume(WorkKind::RootRefinement, 1).unwrap_err();
                    assert!(matches!(first.cmp_by_refinement(other),
                        Err(crate::ExactCurveError::Blocked(blocker)) if blocker.reason() == UncertaintyReason::BudgetExhausted));
                    assert_eq!(
                        first.cmp_by_refinement_with_policy(other, &policy).unwrap(),
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    );
                });
                assert_eq!(refused.result.unwrap_err().kind(), WorkKind::RootRefinement);
                let retry = with_budget(WorkBudget::ZERO, || {
                    first.cmp_by_refinement_with_policy(other, &policy).unwrap()
                });
                assert_eq!(retry.result.unwrap(), Classification::Decided(expected));
            }
        }
    }

    /// Comparing the root of (2t − 3)(t + 1) in (1, 2) with 3/2 may
    /// publish a shared scalar witness only after a completed strict proof.
    #[test]
    fn parameter_equality_keeps_a_denied_witness_retryable() {
        use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let interval = decided(
                BezierParameterInterval::try_new_with_policy(Real::one(), Real::from(2), &policy)
                    .unwrap(),
                "proper bracket",
            );
            let selected =
                BezierParameter2::Algebraic(BezierAlgebraicParameter2::from_certified_singleton(
                    polynomial(&[-3, -1, 2]),
                    interval,
                ));
            let exact = BezierParameter2::Exact(rational(3, 2));
            assert!(selected.scalar().is_none());
            for warm in [false, true] {
                let refused = with_budget(WorkBudget::ZERO, || {
                    consume(WorkKind::RootRefinement, 1).unwrap_err();
                    assert_eq!(
                        selected.same_value(&exact, &policy).unwrap(),
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    );
                });
                assert_eq!(refused.result.unwrap_err().kind(), WorkKind::RootRefinement);
                assert_eq!(selected.scalar().is_some(), warm);
                assert_eq!(
                    selected.same_value(&exact, &policy).unwrap(),
                    Classification::Decided(true)
                );
                assert_eq!(selected.scalar(), exact.scalar());
            }
        }
    }

    /// Resolve the root three halves before using a shared isolator endpoint to infer strict
    /// order.
    #[test]
    fn refinement_to_an_exact_root_precedes_touching_interval_order() {
        let defining = polynomial(&[-3, 2]);
        let interval = BezierParameterInterval::try_new_with_policy(
            rational(4, 3),
            Real::from(2_i8),
            &CurveContext::STRICT,
        )
        .unwrap();
        let Classification::Decided(interval) = interval else {
            panic!("the rational isolator must construct");
        };
        let isolated = BezierParameter2::Algebraic(
            BezierAlgebraicParameter2::from_certified_singleton(defining, interval),
        );
        let exact = BezierParameter2::Exact(rational(3, 2));

        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            assert_eq!(
                isolated
                    .cmp_by_refinement_with_policy(&exact, &policy)
                    .unwrap(),
                Classification::Decided(Ordering::Equal),
            );
            assert_eq!(
                exact
                    .cmp_by_refinement_with_policy(&isolated, &policy)
                    .unwrap(),
                Classification::Decided(Ordering::Equal),
            );
        }
    }

    /// The positive root of 2t¹⁰ = 1 maps to the lower half of the
    /// unit interval. A failed Horner row must leave its original
    /// selector available for an exact retry and inverse.
    #[test]
    fn algebraic_complement_storage() {
        use crate::test_support::strict_parameter;
        let mut row = vec![Real::zero(); 11];
        row[0] = (-1).into();
        row[10] = 2.into();
        let root = BezierParameter2::Algebraic(strict_parameter(row, 0.into(), 1.into()));
        let reverse = || root.unit_complement();
        assert!(matches!(
            crate::bezier_offset::refuse_matching_row::<Real, _>(11, 0, reverse),
            Err(CurveError::StorageUnavailable)
        ));
        let reflected = reverse().unwrap();
        let BezierParameter2::Algebraic(image) = &reflected else {
            panic!("lost algebraic authority")
        };
        let expected = [1, -20, 90, -240, 420, -504, 420, -240, 90, -20, 2].map(Real::from);
        assert_eq!(image.polynomial().coefficients(), expected);
        let restored = reflected.unit_complement().unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            assert_eq!(
                restored.same_value(&root, &policy).unwrap(),
                Classification::Decided(true)
            );
        }
    }

    /// Reflect the selected root of 2t² = 1 into the lower half of the unit chart and check
    /// its new equation.
    #[test]
    fn algebraic_unit_complement_preserves_the_exact_singleton_root() {
        let policy = CurveContext::STRICT;
        let parameter = algebraic_parameter(&polynomial(&[-1, 0, 2]));
        let complemented = parameter.unit_complement().unwrap();
        let BezierParameter2::Algebraic(complemented_algebraic) = &complemented else {
            panic!("an irrational parameter must remain algebraic")
        };
        assert_eq!(
            complemented_algebraic.polynomial().coefficients(),
            &[Real::one(), Real::from(-4_i8), Real::from(2_i8)]
        );
        assert_eq!(complemented_algebraic.interval().start(), &Real::zero());
        assert_eq!(complemented_algebraic.interval().end(), &rational(1, 2));
        let restored = complemented.unit_complement().unwrap();
        assert!(decided(
            restored.same_value(&parameter, &policy).unwrap(),
            "double-complement equality"
        ));
    }

    /// Count 35 positive roots with a degree-70 Sturm chain that terminates in a constant.
    #[test]
    fn authoritative_sturm_sequence_has_no_historical_degree_cap() {
        let policy = CurveContext::STRICT;
        let mut previous = vec![Real::one()];
        let mut current = vec![Real::zero(), Real::one()];
        for _ in 2..=70 {
            let mut next = vec![Real::zero(); current.len() + 1];
            for (power, coefficient) in current.iter().enumerate() {
                next[power + 1] += Real::from(2_i8) * coefficient;
            }
            for (power, coefficient) in previous.iter().enumerate() {
                next[power] -= coefficient;
            }
            previous = current;
            current = next;
        }
        let sequence = UnivariateSturmSequence::from_coefficients(
            &current,
            hypersolve::PredicatePolicy::STRICT,
        )
        .expect("the degree-seventy Chebyshev polynomial has an exact Sturm chain");
        assert_eq!(sequence.terminal_polynomial().len(), 1);
        let start = decided(
            sturm_point_evidence(&sequence, &Real::zero(), &policy).unwrap(),
            "Chebyshev Sturm start",
        );
        let end = decided(
            sturm_point_evidence(&sequence, &Real::one(), &policy).unwrap(),
            "Chebyshev Sturm end",
        );
        let (SturmPointEvidence::NonRoot(start), SturmPointEvidence::NonRoot(end)) = (start, end)
        else {
            panic!("the degree-seventy Chebyshev endpoints are not roots")
        };
        assert_eq!(start - end, 35);
    }

    /// Compare carried variation counts with the two roots of (2t²−1)(3t²−1) inside one
    /// partition.
    #[test]
    fn carried_sturm_variations_match_partition_root_counts() {
        let policy = CurveContext::STRICT;
        // (2t² - 1)(3t² - 1) has two irrational roots in (1/2, 3/4).
        let defining = polynomial(&[1, 0, -5, 0, 6]);
        let sequence = match sturm_sequence(defining.coefficients(), &policy).unwrap() {
            Classification::Decided(sequence) => sequence,
            Classification::Uncertain(reason) => {
                panic!("Sturm sequence unexpectedly uncertain: {reason:?}")
            }
        };
        let boundaries = [Real::zero(), rational(1, 2), rational(3, 4), Real::one()];
        let variations = boundaries
            .iter()
            .map(
                |boundary| match sturm_point_evidence(&sequence, boundary, &policy).unwrap() {
                    Classification::Decided(SturmPointEvidence::NonRoot(variations)) => variations,
                    Classification::Decided(SturmPointEvidence::Root) => {
                        panic!("partition boundary unexpectedly is a root")
                    }
                    Classification::Uncertain(reason) => {
                        panic!("Sturm evidence unexpectedly uncertain: {reason:?}")
                    }
                },
            )
            .collect::<Vec<_>>();

        for (partition, endpoint_variations) in boundaries.windows(2).zip(variations.windows(2)) {
            let interval = match BezierParameterInterval::try_new_with_policy(
                partition[0].clone(),
                partition[1].clone(),
                &policy,
            )
            .unwrap()
            {
                Classification::Decided(interval) => interval,
                Classification::Uncertain(reason) => {
                    panic!("partition interval unexpectedly uncertain: {reason:?}")
                }
            };
            assert_eq!(
                defining
                    .root_count_in_interval_with_policy(&interval, &policy)
                    .unwrap(),
                Classification::Decided(
                    endpoint_variations[0].saturating_sub(endpoint_variations[1])
                )
            );
        }

        let linear = polynomial(&[-1, 2]);
        let linear_sequence = match sturm_sequence(linear.coefficients(), &policy).unwrap() {
            Classification::Decided(sequence) => sequence,
            Classification::Uncertain(reason) => {
                panic!("linear Sturm sequence unexpectedly uncertain: {reason:?}")
            }
        };
        assert!(matches!(
            sturm_point_evidence(&linear_sequence, &rational(1, 2), &policy).unwrap(),
            Classification::Decided(SturmPointEvidence::Root)
        ));
        let reversed = BezierParameterInterval {
            start: rational(3, 4),
            end: rational(1, 4),
        };
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            assert_eq!(
                linear.root_count_in_interval_with_policy(&reversed, &policy),
                Err(CurveError::InvalidBezierAlgebraicParameter),
                "inverted Sturm variations must not certify an empty interval"
            );
        }
    }

    /// Restrict the three known rational roots to the interior and then include both boundary
    /// roots.
    #[test]
    fn interval_root_isolation_uses_original_polynomial_and_closed_boundaries() {
        let policy = CurveContext::STRICT;
        // (5t - 1)(2t - 1)(5t - 4) has roots 1/5, 1/2, and 4/5.
        let defining = polynomial(&[-4, 33, -75, 50]);
        let interior = decided(
            defining
                .isolate_interval_roots(&rational(1, 3), &rational(2, 3), &policy)
                .unwrap(),
            "interior interval isolation",
        );
        assert_eq!(interior.len(), 1);
        assert_eq!(interior[0].scalar(), Some(&rational(1, 2)));

        let closed = decided(
            defining
                .isolate_interval_roots(&rational(1, 5), &rational(4, 5), &policy)
                .unwrap(),
            "closed interval isolation",
        );
        assert_eq!(closed.len(), 3);
        for (root, expected) in closed
            .iter()
            .zip([rational(1, 5), rational(1, 2), rational(4, 5)])
        {
            assert_eq!(root.scalar(), Some(&expected));
        }
    }

    /// Isolate a root with a separation of 2⁻⁶⁰⁰ under each policy.
    #[test]
    fn finite_interval_isolation_has_no_fixed_dyadic_depth_limit() {
        let epsilon = Real::new(
            HyperRational::from_bigint_fraction(BigInt::one(), BigUint::one() << 600_usize)
                .unwrap(),
        );
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (lower, upper) in [(-1, 2), (2, 3), (-3, -2)] {
                let lower = Real::from(lower);
                let upper = Real::from(upper);
                for root in [&lower + &epsilon, &upper - &epsilon] {
                    for scale in [Real::one(), Real::pi(), -Real::pi()] {
                        let defining = decided(
                            BezierParameterPolynomial::try_new_power_basis_with_policy(
                                vec![-&root * &scale, scale],
                                &policy,
                            )
                            .unwrap(),
                            "finite-interval linear polynomial",
                        );
                        let isolated = decided(
                            defining
                                .isolate_interval_roots(&lower, &upper, &policy)
                                .unwrap(),
                            "finite-interval deep isolation",
                        );
                        assert_eq!(isolated, vec![BezierParameter2::Exact(root.clone())]);
                    }
                }
            }
        }
    }

    /// Verify that the retained simple-root witness answers multiplicity without populating
    /// the Sturm cache.
    #[test]
    fn bernstein_simple_root_certificates_avoid_multiplicity_sturm_rebuilds() {
        let policy = CurveContext::STRICT;
        let pi = Real::pi();
        let defining = BezierParameterPolynomial::try_new_power_basis_with_policy(
            vec![
                pi.clone(),
                Real::zero(),
                &pi * Real::from(-5),
                Real::zero(),
                &pi * Real::from(6),
            ],
            &policy,
        )
        .unwrap();
        let defining = decided(defining, "non-rational quartic");
        let result = decided(
            defining
                .isolate_unit_interval_roots_with_trace_with_policy(&policy)
                .unwrap(),
            "Bernstein isolation",
        );
        assert_eq!(result.trace().sturm_sequence_builds(), 0);
        assert_eq!(result.roots().len(), 2);
        for root in result.roots() {
            let BezierParameter2::Algebraic(parameter) = root else {
                panic!("Bernstein singleton should remain algebraic");
            };
            assert!(parameter.data.shared.sturm_sequence.get().is_none());
        }

        assert_eq!(
            defining
                .simple_root_classifications(result.roots(), &policy)
                .unwrap(),
            vec![Classification::Decided(true), Classification::Decided(true)]
        );
        for root in result.roots() {
            let BezierParameter2::Algebraic(parameter) = root else {
                unreachable!();
            };
            assert!(
                parameter.data.shared.sturm_sequence.get().is_none(),
                "the Descartes singleton certificate must carry simple-root evidence"
            );
        }
    }

    /// Evaluate both halves of a quartic through their rational basis rows and compare with
    /// scalar de Casteljau subdivision.
    #[test]
    fn rational_basis_subdivision_matches_the_shared_bernstein_kernel() {
        let coefficients = [
            rational(-23, 17),
            rational(29, 19),
            rational(-31, 23),
            rational(37, 29),
            rational(-41, 31),
        ];
        let basis = power_to_rational_bernstein_basis(4).unwrap();
        let controls = basis
            .iter()
            .map(|control| rational_bernstein_basis_value(&coefficients, control))
            .collect::<Vec<_>>();
        assert_eq!(
            controls.as_slice(),
            power_to_bernstein_coefficients(&coefficients, 4).unwrap()
        );

        let controls = [
            rational(-7, 3),
            rational(11, 5),
            rational(-13, 7),
            rational(17, 11),
            rational(-19, 13),
        ];
        let expected = subdivide_scalar_bernstein_half(&controls).unwrap();
        let coefficients = bernstein_to_power_coefficients(controls.to_vec()).unwrap();
        let basis = power_to_rational_bernstein_basis(4).unwrap();
        let (left_basis, right_basis) = subdivide_rational_bernstein_half(&basis);
        let left = left_basis
            .iter()
            .map(|control| rational_bernstein_basis_value(&coefficients, control))
            .collect::<Vec<_>>();
        let right = right_basis
            .iter()
            .map(|control| rational_bernstein_basis_value(&coefficients, control))
            .collect::<Vec<_>>();

        assert_eq!(left.as_slice(), expected.0);
        assert_eq!(right.as_slice(), expected.1);

        let pi = Real::pi();
        let nonrational_coefficients: [Real; 5] =
            std::array::from_fn(|index| &pi * &coefficients[index]);
        let intervals = coefficient_intervals(&nonrational_coefficients, -32).unwrap();
        for control in basis {
            assert_eq!(
                rational_bernstein_basis_sign(
                    &nonrational_coefficients,
                    &intervals,
                    &control,
                    &CurveContext::STRICT,
                ),
                real_sign(
                    &rational_bernstein_basis_value(&nonrational_coefficients, &control),
                    &CurveContext::STRICT,
                ),
            );
        }
    }

    /// Check all six simple selections after multiplying the polynomial by a nonrational
    /// scale.
    #[test]
    fn arbitrary_degree_nonrational_bernstein_isolates_every_simple_root() {
        let rational_coefficients = [3_i32, 5, 7, 9, 11, 13].into_iter().fold(
            vec![Real::one()],
            |coefficients, denominator| {
                let mut product = vec![Real::zero(); coefficients.len() + 1];
                for (degree, coefficient) in coefficients.iter().enumerate() {
                    product[degree] = &product[degree] - coefficient;
                    product[degree + 1] =
                        &product[degree + 1] + coefficient * Real::from(denominator);
                }
                product
            },
        );
        let pi = Real::pi();
        let coefficients = rational_coefficients
            .iter()
            .map(|coefficient| &pi * coefficient)
            .collect::<Vec<_>>();
        let expected = [13_i32, 11, 9, 7, 5, 3].map(|denominator| rational(1, denominator));

        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let polynomial = decided(
                BezierParameterPolynomial::try_new_power_basis_with_policy(
                    coefficients.clone(),
                    &policy,
                )
                .unwrap(),
                "degree-six non-rational polynomial",
            );
            let result = decided(
                polynomial
                    .isolate_unit_interval_roots_with_trace_with_policy(&policy)
                    .unwrap(),
                "degree-six Bernstein isolation",
            );
            assert_eq!(result.trace().sturm_sequence_builds(), 0);
            assert_eq!(result.roots().len(), expected.len());
            for (root, expected) in result.roots().iter().zip(&expected) {
                let BezierParameter2::Algebraic(root) = root else {
                    panic!("a Bernstein singleton must retain its algebraic certificate");
                };
                assert_eq!(
                    compare_reals(root.interval().start(), expected, &policy),
                    Some(Ordering::Less)
                );
                assert_eq!(
                    compare_reals(root.interval().end(), expected, &policy),
                    Some(Ordering::Greater)
                );
            }
            assert_eq!(
                polynomial
                    .simple_root_classifications(result.roots(), &policy)
                    .unwrap(),
                vec![Classification::Decided(true); expected.len()]
            );
        }
    }

    /// Require exactly one third and two thirds from a degree-128 polynomial with a positive
    /// auxiliary factor.
    #[test]
    fn square_free_degree_128_bernstein_isolates_every_unit_root() {
        // (9t² - 9t + 2)(t^126 + 1) is square-free and has exactly the
        // rational roots 1/3 and 2/3 in the unit interval. Its degree exceeds
        // the former 64-entry Sturm schedule that omitted valid roots from
        // arbitrary-rank curve norms.
        let policy = CurveContext::STRICT;
        let mut coefficients = vec![Real::zero(); 129];
        for (power, coefficient) in [2_i16, -9, 9].into_iter().enumerate() {
            coefficients[power] = Real::from(coefficient);
            coefficients[126 + power] = Real::from(coefficient);
        }
        let polynomial = decided(
            BezierParameterPolynomial::try_new_power_basis_with_policy(coefficients, &policy)
                .unwrap(),
            "degree-128 square-free polynomial",
        );
        let roots = decided(
            polynomial
                .isolate_square_free_unit_interval_roots(&policy)
                .unwrap(),
            "degree-128 Bernstein roots",
        );
        assert_eq!(roots.len(), 2);
        for (root, expected) in roots.iter().zip([rational(1, 3), rational(2, 3)]) {
            let BezierParameter2::Algebraic(root) = root else {
                panic!("a Bernstein singleton retains algebraic evidence")
            };
            assert_eq!(
                compare_reals(root.interval().start(), &expected, &policy),
                Some(Ordering::Less)
            );
            assert_eq!(
                compare_reals(root.interval().end(), &expected, &policy),
                Some(Ordering::Greater)
            );
        }
    }

    /// Compare the trace and isolators of four simple roots across large changes of signed
    /// common scale.
    #[test]
    fn square_free_bernstein_preserves_wide_signed_scale_certificates() {
        // (9t² - 9t + 2)(25t² - 30t + 8)(t^8 + 1) has four simple
        // nondyadic unit roots. Its signed scales must not change subdivision
        // decisions, and the published certificates must retain the authored
        // polynomial rather than the integer-scaled Bernstein controls.
        let mut coefficients = vec![Real::zero(); 13];
        for (power, coefficient) in [16_i16, -132, 392, -495, 225].into_iter().enumerate() {
            coefficients[power] = Real::from(coefficient);
            coefficients[8 + power] = Real::from(coefficient);
        }
        let denominator = (BigUint::one() << 521_usize) - BigUint::one();
        let tiny = Real::new(
            HyperRational::from_bigint_fraction(BigInt::one(), denominator.clone()).unwrap(),
        );
        let wide = Real::new(
            HyperRational::from_bigint_fraction(
                (BigInt::one() << 257_usize) + BigInt::one(),
                denominator,
            )
            .unwrap(),
        );
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let mut reference = None;
            for scale in [Real::one(), -Real::one(), tiny.clone(), -wide.clone()] {
                let polynomial = decided(
                    BezierParameterPolynomial::try_new_power_basis_with_policy(
                        coefficients.iter().map(|value| value * &scale).collect(),
                        &policy,
                    )
                    .unwrap(),
                    "scaled square-free polynomial",
                );
                let mut trace = BezierRootIsolationTrace2::default();
                let roots = exact_rational_square_free_bernstein_unit_roots(
                    &polynomial,
                    &policy,
                    &mut trace,
                )
                .unwrap()
                .expect("nondyadic simple roots have Bernstein isolators");
                assert_eq!(roots.len(), 4);
                assert_eq!(trace.sturm_sequence_builds(), 0);
                let intervals = roots
                    .iter()
                    .zip([
                        rational(1, 3),
                        rational(2, 5),
                        rational(2, 3),
                        rational(4, 5),
                    ])
                    .map(|(root, expected)| {
                        let BezierParameter2::Algebraic(root) = root else {
                            panic!("a Bernstein singleton retains algebraic evidence");
                        };
                        assert_eq!(root.polynomial(), &polynomial);
                        assert_eq!(root.root_count(), 1);
                        assert_eq!(
                            Real::eval_poly(polynomial.coefficients(), &expected),
                            Real::zero()
                        );
                        assert_eq!(
                            compare_reals(root.interval().start(), &expected, &policy),
                            Some(Ordering::Less),
                        );
                        assert_eq!(
                            compare_reals(root.interval().end(), &expected, &policy),
                            Some(Ordering::Greater),
                        );
                        root.interval().clone()
                    })
                    .collect::<Vec<_>>();
                if let Some(reference) = &reference {
                    assert_eq!(&(trace, intervals), reference);
                } else {
                    reference = Some((trace, intervals));
                }
            }
        }
    }

    /// Force a zero endpoint or midpoint under a small negative scale and check the complete
    /// fallback roots.
    #[test]
    fn square_free_bernstein_scaled_endpoint_and_midpoint_roots_keep_fallback() {
        let scale = Real::new(
            HyperRational::from_bigint_fraction(
                -BigInt::one(),
                (BigUint::one() << 521_usize) - BigUint::one(),
            )
            .unwrap(),
        );
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (coefficients, expected) in [
                ([0_i8, -2, 3], vec![Real::zero(), rational(2, 3)]),
                ([-1, 1, 2], vec![rational(1, 2)]),
                ([0, -1, 1], vec![Real::zero(), Real::one()]),
            ] {
                let polynomial = decided(
                    BezierParameterPolynomial::try_new_power_basis_with_policy(
                        coefficients
                            .iter()
                            .map(|value| Real::from(*value) * &scale)
                            .collect(),
                        &policy,
                    )
                    .unwrap(),
                    "scaled polynomial with a subdivision endpoint root",
                );
                assert!(
                    exact_rational_square_free_bernstein_unit_roots(
                        &polynomial,
                        &policy,
                        &mut BezierRootIsolationTrace2::default(),
                    )
                    .unwrap()
                    .is_none(),
                );
                let roots = decided(
                    polynomial
                        .isolate_square_free_unit_interval_roots(&policy)
                        .unwrap(),
                    "scaled endpoint and midpoint roots",
                );
                assert_eq!(roots.len(), expected.len());
                for (root, expected) in roots.iter().zip(expected) {
                    assert_eq!(
                        root.same_value(&BezierParameter2::Exact(expected), &policy)
                            .unwrap(),
                        Classification::Decided(true),
                    );
                }
            }
        }
    }

    /// The angle addition identity gives a true root of t(t−1) whose
    /// membership STRICT cannot certify. Keep the independent root at one,
    /// and reject a proved nonroot even after a qualified pass.
    #[test]
    fn simple_root_membership_distinguishes_unknown_from_invalid() {
        let source = polynomial(&[0, -1, 1]);
        let roots = [
            BezierParameter2::Exact(crate::test_support::terminally_unresolved_zero()),
            BezierParameter2::Exact(Real::one()),
        ];
        let strict = || {
            assert_eq!(
                source.simple_root_classifications(&roots, &CurveContext::STRICT),
                Ok(vec![
                    Classification::Uncertain(UncertaintyReason::RealSign),
                    Classification::Decided(true),
                ])
            );
        };
        strict();
        let outcome = crate::evaluate_under(crate::PredicatePolicy::APPROXIMATE_512, || {
            source.simple_root_classifications(&roots, &CurveContext::APPROXIMATE_512)
        });
        assert_eq!(
            outcome.certainty(),
            crate::CurveCertainty::Approximate512Consumed
        );
        assert_eq!(
            outcome.into_unverified(),
            Ok(vec![Classification::Decided(true); 2])
        );
        strict();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            assert_eq!(
                source.simple_root_classifications(
                    &[BezierParameter2::Exact(rational(1, 2))],
                    &policy
                ),
                Err(CurveError::InvalidBezierParameter)
            );
        }
    }

    /// A denied scope cannot publish either a literal root or a previously
    /// isolated singleton as simple. Retry with the same parameters.
    #[test]
    fn simple_root_membership_preserves_denial_and_retry() {
        let source = polynomial(&[0, -1, 0, 2]);
        let roots = crate::test_support::decided_ok(
            source.isolate_unit_interval_roots_with_policy(&CurveContext::STRICT),
        );
        assert!(matches!(
            &roots[..],
            [BezierParameter2::Exact(_), BezierParameter2::Algebraic(_)]
        ));
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let classify = || source.simple_root_classifications(&roots, &policy);
            let simple = || assert_eq!(classify(), Ok(vec![Classification::Decided(true); 2]));
            simple();
            crate::test_support::after_denial(|| {
                assert_eq!(
                    classify(),
                    Ok(vec![
                        Classification::Uncertain(
                            UncertaintyReason::BudgetExhausted
                        );
                        2
                    ])
                );
            });
            simple();
        }
    }

    /// For (2t−1)³, three divisions recover the residual. Refuse
    /// the initial copy and each deflation separately. A retry still sees
    /// an odd root with positive residual and the original polynomial.
    #[test]
    fn repeated_root_storage_refusal_keeps_multiplicity_and_direction() {
        use crate::storage::with_refused_workspace;
        let value = rational(1, 2);
        let root = BezierParameter2::Exact(value.clone());
        let cubic = polynomial(&[-1, 6, -12, 8]);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let parity = || cubic.changes_sign_at_root_with_policy(&root, &policy);
            let direction = || cubic.sign_after_crossing_root(&root, &policy);
            let remove = || cubic.clone().without_roots_at(&[&value], &policy);
            for size in 1..=4 {
                assert_eq!(
                    with_refused_workspace(size, 0, parity).unwrap(),
                    Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                );
                assert_eq!(
                    with_refused_workspace(size, 0, direction).unwrap(),
                    Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                );
                if size < 4 {
                    assert_eq!(
                        with_refused_workspace(size, 0, remove).unwrap(),
                        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                    );
                }
            }
            // Cancel on the last division. There is no later sign test
            // on this path to protect publication of the parity.
            let token = crate::CancellationToken::new();
            let report =
                work_budget::with_cancellable_budget(crate::WorkBudget::UNLIMITED, &token, || {
                    assert_eq!(
                        crate::storage::interrupt_workspace(1, 0, Some(token.clone()), parity)
                            .unwrap(),
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    );
                });
            assert_eq!(report.result.unwrap_err().kind(), WorkKind::Cancellation);
            assert_eq!(parity().unwrap(), Classification::Decided(true));
            assert_eq!(
                direction().unwrap(),
                Classification::Decided(Some(RealSign::Positive))
            );
            assert_eq!(remove().unwrap(), Classification::Decided(polynomial(&[8])));
        }
        assert_eq!(cubic, polynomial(&[-1, 6, -12, 8]));
    }

    /// Deflating the double endpoint of t²(2t−1) must finish before
    /// publishing any roots. Retry returns both distinct roots in order.
    #[test]
    fn endpoint_deflation_storage_refusal_blocks_partial_isolation() {
        let source = polynomial(&[0, 0, -1, 2]);
        for size in 2..=4 {
            let error = crate::storage::with_refused_workspace(size, 0, || {
                source.isolate_unit_interval_roots()
            })
            .unwrap_err();
            assert!(matches!(error, crate::ExactCurveError::Blocked(b)
                if b.reason() == UncertaintyReason::StorageUnavailable));
        }
        assert_eq!(
            source.isolate_unit_interval_roots().unwrap(),
            [
                BezierParameter2::Exact(Real::zero()),
                BezierParameter2::Exact(rational(1, 2))
            ]
        );
    }

    /// Deflate t², isolate the remaining root and consume both roots.
    /// Storage admission must preserve the original exact predicate path.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn endpoint_deflation_preserves_predicate_counts() {
        use hyperreal::dispatch_trace::{reset, take_trace, with_recording};
        for policy in [
            crate::PredicatePolicy::STRICT,
            crate::PredicatePolicy::APPROXIMATE_512,
        ] {
            let source = polynomial(&[0, 0, -1, 2]);
            reset();
            let output = with_recording(|| {
                crate::evaluate_under(policy, || {
                    let roots = source.isolate_unit_interval_roots_with_trace().unwrap();
                    let parity = roots
                        .roots()
                        .iter()
                        .map(|root| source.changes_sign_at_root(root).unwrap())
                        .collect::<Vec<_>>();
                    (roots, parity)
                })
            });
            let trace = take_trace();
            let (roots, parity) = output.certified().unwrap();
            assert_eq!(parity, [false, true]);
            assert_eq!(roots.trace().sturm_sequence_builds(), 2);
            assert_eq!(roots.trace().interval_root_counts(), 3);
            assert_eq!(
                trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
                10
            );
            assert_eq!(
                trace.path_count(
                    "hyperlimit",
                    "resolve_real_sign_direct",
                    "structural-real-facts"
                ),
                4
            );
        }
    }

    /// Distinguish a simple visit at one half from higher multiplicity at the same parameter.
    #[test]
    fn simple_root_certificate_distinguishes_exact_multiplicity() {
        let policy = CurveContext::STRICT;
        let root = BezierParameter2::Exact(rational(1, 2));

        assert_eq!(
            simple_root_classification(&polynomial(&[-1, 2]), &root, &policy),
            Classification::Decided(true)
        );
        assert_eq!(
            simple_root_classification(&polynomial(&[1, -4, 4]), &root, &policy),
            Classification::Decided(false)
        );
    }

    /// Check multiplicity at the positive root of 2t² = 1 before and after introducing a
    /// repeated factor.
    #[test]
    fn simple_root_certificate_distinguishes_algebraic_multiplicity() {
        let policy = CurveContext::STRICT;
        let simple = polynomial(&[-1, 0, 2]);
        let simple_root = algebraic_parameter(&simple);
        let repeated = polynomial(&[1, 0, -4, 0, 4]);
        let repeated_root = algebraic_parameter(&repeated);

        assert_eq!(
            simple_root_classification(&simple, &simple_root, &policy),
            Classification::Decided(true)
        );
        assert_eq!(
            simple_root_classification(&repeated, &repeated_root, &policy),
            Classification::Decided(false)
        );
    }

    /// Deflate the zero endpoint of t(2t²−1) and check the remaining carrier against the
    /// original equation.
    #[test]
    fn simple_root_certificate_accepts_an_endpoint_deflated_algebraic_carrier() {
        let policy = CurveContext::STRICT;
        // t(2t² - 1) has a represented endpoint root and one nonrational
        // interior root. Isolation deflates t before retaining the algebraic
        // carrier, without changing the interior root's multiplicity.
        let source_polynomial = polynomial(&[0, -1, 0, 2]);
        let roots = match source_polynomial
            .isolate_unit_interval_roots_with_policy(&policy)
            .unwrap()
        {
            Classification::Decided(roots) => roots,
            Classification::Uncertain(reason) => {
                panic!("roots unexpectedly uncertain: {reason:?}")
            }
        };

        assert_eq!(roots.len(), 2);
        assert!(matches!(&roots[0], BezierParameter2::Exact(root) if root == &Real::zero()));
        assert!(matches!(&roots[1], BezierParameter2::Algebraic(_)));
        assert_eq!(
            source_polynomial
                .simple_root_classifications(&roots, &policy)
                .unwrap(),
            vec![Classification::Decided(true), Classification::Decided(true)]
        );

        let unrelated = polynomial(&[-1, 0, 3]);
        let unrelated_root = algebraic_parameter(&unrelated);
        assert_eq!(
            source_polynomial.simple_root_classifications(&[unrelated_root], &policy),
            Err(CurveError::InvalidBezierAlgebraicParameter)
        );
    }

    /// Separate the simple and repeated roots of (2t²−1)²(8t²−1) with retained Sturm
    /// evidence.
    #[test]
    fn retained_sturm_certificate_classifies_mixed_root_multiplicity() {
        let policy = CurveContext::STRICT;
        // (2t² - 1)²(8t² - 1) has one simple and one repeated root in
        // the unit interval, neither representable as a rational scalar.
        let polynomial = polynomial(&[-1, 0, 12, 0, -36, 0, 32]);
        let roots = match polynomial
            .isolate_unit_interval_roots_with_policy(&policy)
            .unwrap()
        {
            Classification::Decided(roots) => roots,
            Classification::Uncertain(reason) => {
                panic!("roots unexpectedly uncertain: {reason:?}")
            }
        };

        assert_eq!(roots.len(), 2);
        assert!(
            roots
                .iter()
                .all(|root| matches!(root, BezierParameter2::Algebraic(_)))
        );
        assert!(roots.iter().all(|root| match root {
            BezierParameter2::Algebraic(parameter) =>
                parameter.data.shared.sturm_sequence.get().is_some(),
            BezierParameter2::Exact(_) => false,
        }));
        assert_eq!(
            polynomial
                .simple_root_classifications(&roots, &policy)
                .unwrap(),
            vec![
                Classification::Decided(true),
                Classification::Decided(false)
            ]
        );
    }

    /// Refine a selected interval without admitting a repeated root at its excluded lower
    /// boundary.
    #[test]
    fn solver_owned_root_refinement_excludes_repeated_lower_endpoints() {
        let alpha = Real::from(2_i8).sqrt().unwrap();
        let scale = Real::from(3_i8).sqrt().unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for scale in [
                Real::one(),
                Real::from(-3_i8),
                scale.clone(),
                -scale.clone(),
            ] {
                // The selected root is sqrt(2), while the excluded lower
                // endpoint is another root, simple or repeated respectively.
                for coefficients in [vec![2, -2, -1, 1], vec![4, -8, 0, 8, -3, -2, 1]] {
                    let coefficients = coefficients
                        .into_iter()
                        .map(|coefficient| Real::from(coefficient) * &scale)
                        .collect::<Vec<_>>();
                    let sequence = UnivariateSturmSequence::from_coefficients(
                        &coefficients,
                        hypersolve::PredicatePolicy::STRICT,
                    )
                    .unwrap();
                    assert_eq!(
                        sequence.root_count(
                            &Real::one(),
                            &Real::from(2_i8),
                            hypersolve::PredicatePolicy::STRICT,
                        ),
                        Ok(1)
                    );
                    let source = AlgebraicRootRepresentation {
                        constraint_index: 0,
                        symbol: hypersolve::SymbolId(0),
                        interval_index: 0,
                        polynomial_coefficients: coefficients,
                        interval: hypersolve::IsolatedRootInterval {
                            lower: Real::one(),
                            upper: Real::from(2_i8),
                            exact_root: None,
                            distinct_root_count: 1,
                        },
                        validation: hypersolve::AlgebraicRootValidationReport {
                            status: hypersolve::AlgebraicRootValidationStatus::Valid,
                            message: None,
                        },
                    };
                    let Classification::Decided(parameter) =
                        BezierParameter2::from_algebraic_root_representation_unbounded(
                            &source, &policy,
                        )
                        .unwrap()
                    else {
                        panic!("the solver-owned finite isolator must remain representable");
                    };
                    let mut refinement = BezierParameterRefinement2::new(&parameter, &policy);
                    for steps in [2_usize, 8, 16] {
                        let BezierParameter2::Algebraic(refined) =
                            crate::test_support::decided_ok(refinement.refine_to(steps))
                        else {
                            panic!("sqrt(2) cannot become a dyadic bisection witness");
                        };
                        let lower = refined.interval().start();
                        let upper = refined.interval().end();
                        assert_eq!(
                            compare_reals(lower, &alpha, &CurveContext::STRICT),
                            Some(Ordering::Less)
                        );
                        assert_eq!(
                            compare_reals(&alpha, upper, &CurveContext::STRICT),
                            Some(Ordering::Less)
                        );
                        assert!(matches!(
                            compare_reals(
                                &(upper - lower),
                                &rational(1, 1_i32 << steps),
                                &CurveContext::STRICT,
                            ),
                            Some(Ordering::Less | Ordering::Equal)
                        ));
                    }
                }
            }
        }
    }

    /// Match refined endpoints against the solver and check when the
    /// original and narrowed brackets must share a Sturm sequence.
    #[test]
    fn retained_refinement_matches_square_free_reference_and_shares_sturm_work() {
        let policy = CurveContext::STRICT;
        for (defining, expects_sturm_fallback) in [
            (polynomial(&[-1, 0, 2]), false),
            (polynomial(&[1, 0, -4, 0, 4]), true),
        ] {
            let source = algebraic_parameter(&defining);
            let BezierParameter2::Algebraic(source_algebraic) = &source else {
                panic!("test helper always constructs an algebraic parameter");
            };
            assert!(source_algebraic.data.shared.sturm_sequence.get().is_none());

            let reference = hypersolve::refine_isolated_univariate_polynomial_interval(
                defining.coefficients(),
                &hypersolve::IsolatedRootInterval {
                    lower: source_algebraic.interval().start().clone(),
                    upper: source_algebraic.interval().end().clone(),
                    exact_root: None,
                    distinct_root_count: 1,
                },
                hypersolve::RootIsolationConfig {
                    policy: policy.predicate_policy(),
                    max_interval_width: None,
                    max_refinement_steps: 3,
                },
            )
            .refined_interval
            .expect("the reference refinement succeeds");
            let refined = crate::test_support::decided_ok(
                source.clone().refined_isolating_interval(3, &policy),
            );
            let BezierParameter2::Algebraic(refined) = refined else {
                panic!("the irrational test roots remain algebraic");
            };
            assert_ne!(source_algebraic.interval(), refined.interval());
            assert_ne!(source, BezierParameter2::Algebraic(refined.clone()));
            assert_eq!(
                source
                    .same_value(&BezierParameter2::Algebraic(refined.clone()), &policy)
                    .unwrap(),
                Classification::Decided(true)
            );
            assert_eq!(refined.interval().start(), &reference.lower);
            assert_eq!(refined.interval().end(), &reference.upper);

            let source_sequence = source_algebraic.data.shared.sturm_sequence.get();
            let refined_sequence = refined.data.shared.sturm_sequence.get();
            if expects_sturm_fallback {
                assert!(Arc::ptr_eq(
                    source_sequence.expect("even root refinement retains one Sturm sequence"),
                    refined_sequence.expect("refined clones share retained Sturm work")
                ));
            } else {
                assert!(source_sequence.is_none());
                assert!(refined_sequence.is_none());
            }
        }
    }

    /// Determine the side of a continued-fraction approximation requiring more than 256
    /// bisections.
    #[test]
    fn algebraic_sign_filter_has_no_fixed_refinement_cap() {
        // The 104th continued-fraction convergent to sqrt(2) lies below the
        // exact value by roughly 2^-264. Distinguishing its half from the root
        // of `2t^2-1` therefore requires more than the retired 256 bisections.
        let mut numerator = BigUint::one();
        let mut denominator = BigUint::one();
        for _ in 0..104 {
            let next_numerator = &numerator + &denominator * BigUint::from(2_u8);
            let next_denominator = &numerator + &denominator;
            numerator = next_numerator;
            denominator = next_denominator;
        }
        let nearby_root = Real::new(
            HyperRational::from_bigint_fraction(
                BigInt::from(numerator),
                denominator * BigUint::from(2_u8),
            )
            .unwrap(),
        );
        let policy = CurveContext::STRICT;
        let parameter = algebraic_parameter(&polynomial(&[-1, 0, 2]));
        let filter = decided(
            BezierParameterPolynomial::try_new_power_basis_with_policy(
                vec![-nearby_root, Real::one()],
                &policy,
            )
            .unwrap(),
            "filter polynomial",
        );
        assert_eq!(
            signed_coefficients_at_parameter(filter.coefficients(), &parameter, &policy).unwrap(),
            Classification::Decided(RealSign::Positive)
        );
    }

    /// At the selected root of 2t¹⁷ − 1 in (1/2,1), 2t − 1
    /// is positive. Refusing the defining row leaves the sign open.
    #[test]
    fn modular_storage_parameter_replay() {
        let mut coefficients = [0; 18];
        coefficients[0] = -1;
        coefficients[17] = 2;
        let parameter = algebraic_parameter(&polynomial(&coefficients));
        let filter = [Real::from(-1), Real::from(2)];
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let run = || polynomial_sign_by_algebraic_replay(&filter, &parameter, &policy).unwrap();
            for failed in [
                crate::bezier_offset::refuse_matching_row::<Real, _>(2, 0, run),
                crate::bezier_offset::refuse_matching_row::<&HyperRational, _>(18, 0, run),
            ] {
                assert_eq!(
                    failed,
                    Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                );
            }
            assert_eq!(run(), Classification::Decided(RealSign::Positive));
        }
    }

    /// Use the retained bracket for a decisive polynomial sign and verify that the Sturm
    /// cache stays cold.
    #[test]
    fn polynomial_signs_use_the_retained_interval_before_algebraic_replay() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for defining in [&[-1, 0, 0, 2][..], &[1, 0, 0, -4, 0, 0, 4]] {
                let root = algebraic_parameter(&polynomial(defining));
                let BezierParameter2::Algebraic(owner) = &root else {
                    unreachable!()
                };
                for scale in [Real::one(), Real::pi()] {
                    for direction in [1_i8, -1_i8] {
                        // The power coefficients have mixed signs, but the
                        // retained bracket certifies 1-t+t^2 > 0 throughout.
                        let coefficients = [1_i8, -1_i8, 1_i8]
                            .map(|value| Real::from(value * direction) * &scale)
                            .to_vec();
                        #[cfg(feature = "dispatch-trace")]
                        hyperreal::dispatch_trace::reset();
                        let work =
                            || signed_coefficients_at_parameter(&coefficients, &root, &policy);
                        #[cfg(feature = "dispatch-trace")]
                        let result = hyperreal::dispatch_trace::with_recording(work).unwrap();
                        #[cfg(not(feature = "dispatch-trace"))]
                        let result = work().unwrap();
                        assert_eq!(
                            result,
                            Classification::Decided(if direction > 0 {
                                RealSign::Positive
                            } else {
                                RealSign::Negative
                            })
                        );
                        assert!(owner.data.shared.sturm_sequence.get().is_none());
                        #[cfg(feature = "dispatch-trace")]
                        assert_eq!(
                            hyperreal::dispatch_trace::take_trace().path_count(
                                "hypercurve",
                                "algebraic-parameter-sign",
                                "retained-singleton-query",
                            ),
                            0,
                            "a strict sign on the retained bracket needs no remainder chain"
                        );
                    }
                }
            }
        }
    }

    /// Use the complete coefficient list when the highest power has an undecidable sign.
    #[test]
    fn polynomial_sign_queries_do_not_require_a_known_degree() {
        let epsilon = Real::one() - Real::from(2_i8).powi_i64(-600).unwrap().cos();
        assert_eq!(real_sign(&epsilon, &CurveContext::STRICT), None);
        let algebraic = algebraic_parameter(&polynomial(&[-1, 0, 0, 2]));
        let exact = BezierParameter2::Exact(Real::zero());
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for parameter in [&exact, &algebraic] {
                for direction in [1_i8, -1_i8] {
                    let coefficients = [
                        Real::from(direction),
                        Real::zero(),
                        Real::from(direction) * &epsilon,
                    ];
                    assert!(matches!(
                        BezierParameterPolynomial::try_new_power_basis_with_policy(
                            coefficients.to_vec(),
                            &CurveContext::STRICT,
                        )
                        .unwrap(),
                        Classification::Uncertain(_)
                    ));
                    let outcome = crate::policy::resolve_certified_operation(&policy, |attempt| {
                        signed_coefficients_at_parameter(&coefficients, parameter, attempt)
                    })
                    .unwrap();
                    assert_eq!(outcome.certainty, crate::CurveCertainty::Certified);
                    assert_eq!(
                        outcome.value,
                        Classification::Decided(if direction > 0 {
                            RealSign::Positive
                        } else {
                            RealSign::Negative
                        })
                    );
                }
                assert_eq!(
                    signed_coefficients_at_parameter(&[], parameter, &policy).unwrap(),
                    Classification::Decided(RealSign::Zero)
                );
            }
            assert_eq!(
                signed_coefficients_at_parameter(
                    &[Real::zero(), Real::zero(), epsilon.clone()],
                    &exact,
                    &policy,
                )
                .unwrap(),
                Classification::Decided(RealSign::Zero)
            );
        }
    }

    /// Resolve a separation of 2⁻⁶⁰⁰ by using the original singleton relation.
    #[test]
    fn algebraic_sign_queries_reuse_the_singleton_for_tiny_separations() {
        let tiny = Real::from(2_i8).powi_i64(-600).unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for defining in [&[-1, 0, 0, 2][..], &[1, 0, 0, -4, 0, 0, 4]] {
                let root = algebraic_parameter(&polynomial(defining));
                let BezierParameter2::Algebraic(owner) = &root else {
                    unreachable!()
                };
                for (shift, expected) in [
                    (-tiny.clone(), RealSign::Negative),
                    (Real::zero(), RealSign::Zero),
                    (tiny.clone(), RealSign::Positive),
                ] {
                    let coefficients = [
                        -Real::one() + shift,
                        Real::zero(),
                        Real::zero(),
                        Real::from(2_i8),
                    ];
                    for reversed in [false, true] {
                        let filter = decided(
                            BezierParameterPolynomial::try_new_power_basis_with_policy(
                                coefficients
                                    .iter()
                                    .map(|value| {
                                        if reversed {
                                            -value.clone()
                                        } else {
                                            value.clone()
                                        }
                                    })
                                    .collect(),
                                &policy,
                            )
                            .unwrap(),
                            "a tiny shift of the selected root's defining relation",
                        );
                        let expected = match (reversed, expected) {
                            (true, RealSign::Negative) => RealSign::Positive,
                            (true, RealSign::Positive) => RealSign::Negative,
                            (_, sign) => sign,
                        };
                        assert_eq!(
                            signed_coefficients_at_parameter(filter.coefficients(), &root, &policy)
                                .unwrap(),
                            Classification::Decided(expected),
                        );
                        assert!(
                            owner.data.shared.sturm_sequence.get().is_none(),
                            "signing an owned singleton need not refine toward the nearby filter root"
                        );
                    }
                }
            }
        }
    }

    /// A positive residual on an algebraic bracket cannot publish a sign after
    /// its first subdivision is refused. Retry on the same retained root.
    #[test]
    fn cold_branch_sign_respects_denied_refinement() {
        use hypersolve::work_budget::{WorkBudget, WorkKind, with_budget};
        let root = algebraic_parameter(&polynomial(&[-1, 0, 2]));
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let sign = || {
                deep_exact_coefficients_sign_at_parameter(&[Real::one()], &root, &policy).unwrap()
            };
            let denied = with_budget(WorkBudget::ZERO, || {
                assert_eq!(
                    sign(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                );
            });
            assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
            let retried = with_budget(
                WorkBudget {
                    refinements: 8,
                    promotions: 0,
                },
                sign,
            );
            assert_eq!(retried.usage.refinements, 8);
            assert_eq!(
                retried.result.unwrap(),
                Classification::Decided(Some(RealSign::Positive))
            );
        }
    }

    /// Refusing the seven-entry Sturm row for (1−8t³)² cannot complete
    /// a subdivision or consume the cumulative target. A retry finds 1/2.
    #[test]
    fn native_refinement_storage_and_retry() {
        use crate::bezier_offset::refuse_comparison_row;
        use crate::test_support::{decided_ok, repeated_half_parameter};
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let parameter = BezierParameter2::Algebraic(repeated_half_parameter());
            let refused = UncertaintyReason::StorageUnavailable;
            let point = BezierParameter2::Exact(rational(1, 3));
            let compare = || parameter.cmp_by_refinement_with_policy(&point, &policy);
            assert_eq!(
                refuse_comparison_row(compare).unwrap(),
                Classification::Uncertain(refused)
            );
            assert_eq!(
                refuse_comparison_row(|| parameter.clone().refined_isolating_interval(2, &policy))
                    .unwrap(),
                Classification::Uncertain(refused)
            );
            let mut owner = BezierParameterRefinement2::new(&parameter, &policy);
            assert_eq!(
                refuse_comparison_row(|| owner.refine_to(2)).unwrap(),
                Classification::Uncertain(refused)
            );
            assert_eq!(owner.completed_steps, 0);
            assert_eq!(decided_ok(owner.refine_to(0)), &parameter);
            let exact = BezierParameter2::Exact(rational(1, 2));
            assert_eq!(decided_ok(owner.refine_to(2)), &exact);
            assert_eq!(decided_ok(owner.refine_to(1)), &exact);
            assert_eq!(owner.completed_steps, 2);
            assert_eq!(decided_ok(compare()), Ordering::Greater);
        }
    }

    /// A denied later bisection must leave the committed bracket and its
    /// depth paired. Reusing that bracket in a denied scope also fails.
    #[test]
    fn native_refinement_keeps_committed_progress() {
        use crate::test_support::decided_ok;
        use hypersolve::work_budget::{WorkBudget, WorkKind, with_budget};
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let source = BezierParameter2::Algebraic(crate::test_support::sqrt_half_parameter());
            let mut owner = BezierParameterRefinement2::new(&source, &policy);
            let first = decided_ok(owner.refine_to(1)).clone();
            let attempt = with_budget(
                WorkBudget {
                    refinements: 1,
                    promotions: 0,
                },
                || {
                    for target in [4, 1, 0] {
                        assert_eq!(
                            owner.refine_to(target).unwrap(),
                            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                        );
                    }
                },
            );
            assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::RootRefinement);
            assert_eq!(owner.completed_steps, 1);
            assert_eq!(decided_ok(owner.refine_to(1)), &first);
            let retry = with_budget(
                WorkBudget {
                    refinements: 3,
                    promotions: 0,
                },
                || decided_ok(owner.refine_to(4)).clone(),
            );
            assert_eq!(retry.usage.refinements, 3);
            let BezierParameter2::Algebraic(refined) = retry.result.unwrap() else {
                panic!("irrational root")
            };
            let interval = refined.interval();
            assert_eq!(interval.start(), &rational(11, 16));
            assert_eq!(interval.end(), &rational(23, 32));
        }
    }

    /// A fabricated lower endpoint root violates the singleton certificate.
    /// The Sturm path must report that error before committing any bracket.
    #[test]
    fn native_refinement_rejects_invalid_endpoint() {
        // (t+1)(2t-1) has roots at the excluded lower endpoint and at 1/2.
        let source =
            BezierParameter2::Algebraic(BezierAlgebraicParameter2::from_certified_singleton(
                polynomial(&[-1, 1, 2]),
                BezierParameterInterval::try_new((-1).into(), Real::one()).unwrap(),
            ));
        let mut owner = BezierParameterRefinement2::new(&source, &CurveContext::STRICT);
        assert!(matches!(
            owner.refine_to(1),
            Err(CurveError::InvalidBezierAlgebraicParameter)
        ));
        assert_eq!(owner.completed_steps, 0);
        assert_eq!(owner.parameter, source);
    }

    /// Within a singleton bracket for (2t² − 1)², signs of the defining
    /// polynomial agree on both sides. The retained variations order the root
    /// against interior scalars, and decline a point outside the bracket.
    #[test]
    fn retained_sturm_order_handles_even_multiplicity() {
        let policy = CurveContext::STRICT;
        let owner = algebraic_parameter(&polynomial(&[1, 0, -4, 0, 4]));
        let mut refined = RefinedParameter::from_parameter(&owner);
        assert_eq!(
            refined.refine_once(&policy).unwrap(),
            Classification::Decided(true)
        );
        for (point, expected) in [
            (rational(2, 3), Some(Ordering::Greater)),
            (rational(5, 7), Some(Ordering::Less)),
            (Real::one(), None),
        ] {
            assert_eq!(
                crate::test_support::decided_ok(refined.order_at_interior_point(&point, &policy)),
                expected
            );
        }
    }

    /// Refusing the first Sturm bisection must remain observable even when
    /// the exact-difference fallback could order the original operands.
    #[test]
    fn distinct_parameter_order_preserves_denied_refinement() {
        use hypersolve::work_budget::{WorkBudget, WorkKind, with_budget};
        let root = algebraic_parameter(&polynomial(&[-1, 0, 2]));
        let point = BezierParameter2::Exact(rational(4, 5));
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let order = || compare_distinct_parameters(&root, &point, &policy).unwrap();
            let denied = with_budget(WorkBudget::ZERO, || {
                assert_eq!(
                    order(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                );
            });
            assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
            assert_eq!(order(), Classification::Decided(Ordering::Less));
        }
    }

    /// Compare cumulative refinement targets with direct refinement and retain progress on
    /// smaller later requests.
    #[test]
    fn progressive_refinement_matches_one_pass_proof_budget() {
        let policy = CurveContext::STRICT;
        let source = algebraic_parameter(&polynomial(&[-1, 0, 2]));
        let direct =
            crate::test_support::decided_ok(source.clone().refined_isolating_interval(8, &policy));
        let mut progressive = BezierParameterRefinement2::new(&source, &policy);

        assert_eq!(
            crate::test_support::decided_ok(progressive.refine_to(0)),
            &source
        );
        let _ = crate::test_support::decided_ok(progressive.refine_to(2));
        let _ = crate::test_support::decided_ok(progressive.refine_to(4));
        assert_eq!(
            crate::test_support::decided_ok(progressive.refine_to(8)),
            &direct
        );
        for steps in [0, 2, 8] {
            assert_eq!(
                crate::test_support::decided_ok(progressive.refine_to(steps)),
                &direct
            );
        }
    }

    /// Check signs at the selected root even when a query factor vanishes on its isolator
    /// boundary.
    #[test]
    fn algebraic_sign_filter_preserves_selected_root_and_boundary_ownership() {
        let filters = [
            (&[-1, 2][..], RealSign::Positive),
            (&[-1, 1][..], RealSign::Negative),
            (&[-3, 4][..], RealSign::Negative),
            (&[1, -3, 2][..], RealSign::Negative),
            (&[-1, 0, 2][..], RealSign::Zero),
            (&[1, 1][..], RealSign::Positive),
            (&[1][..], RealSign::Positive),
        ];
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for defining in [&[-1, 0, 2][..], &[1, 0, -4, 0, 4], &[-1, -1, 2, 2]] {
                let root = algebraic_parameter(&polynomial(defining));
                let BezierParameter2::Algebraic(owner) = &root else {
                    unreachable!()
                };
                assert!(owner.data.shared.sturm_sequence.get().is_none());
                assert_eq!(
                    signed_coefficients_at_parameter(&[], &root, &policy).unwrap(),
                    Classification::Decided(RealSign::Zero)
                );
                for scale in [Real::one(), Real::pi()] {
                    for (coefficients, expected) in filters {
                        let filter = decided(
                            BezierParameterPolynomial::try_new_power_basis_with_policy(
                                coefficients
                                    .iter()
                                    .map(|coefficient| Real::from(*coefficient) * &scale)
                                    .collect(),
                                &policy,
                            )
                            .unwrap(),
                            "scaled sign filter",
                        );
                        assert_eq!(
                            signed_coefficients_at_parameter(filter.coefficients(), &root, &policy)
                                .unwrap(),
                            Classification::Decided(expected),
                            "defining={defining:?}, filter={coefficients:?}, scale={scale:?}, policy={policy:?}"
                        );
                    }
                }
            }
            let midpoint_root = algebraic_parameter(&polynomial(&[-3, 4]));
            for root in [
                midpoint_root.clone(),
                BezierParameter2::Exact(rational(3, 4)),
            ] {
                assert_eq!(
                    signed_coefficients_at_parameter(
                        polynomial(&[-13, 16]).coefficients(),
                        &root,
                        &policy
                    )
                    .unwrap(),
                    Classification::Decided(RealSign::Negative)
                );
            }
            let BezierParameter2::Algebraic(midpoint_root) = midpoint_root else {
                unreachable!()
            };
            assert!(
                midpoint_root.data.shared.sturm_sequence.get().is_none(),
                "an exact midpoint needs no defining Sturm chain"
            );
        }
    }

    /// Find a strict interior scalar by separating overlapping isolators and verify both
    /// inequalities.
    #[test]
    fn strict_gap_refines_both_overlapping_algebraic_parameters() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (left_numerator, right_numerator, denominator) in [(6, 7, 8), (769, 771, 1024)] {
                let left = algebraic_parameter(&polynomial(&[-left_numerator, denominator]));
                let right = algebraic_parameter(&polynomial(&[-right_numerator, denominator]));
                let lower = rational(left_numerator, denominator);
                let upper = rational(right_numerator, denominator);
                for ordered in [false, true] {
                    let gap = decided(
                        if ordered {
                            left.strict_scalar_between_ordered(&right, &policy)
                        } else {
                            left.strict_scalar_between(&right, &policy)
                        }
                        .unwrap(),
                        "strict interior of overlapping algebraic isolators",
                    );
                    assert_eq!(
                        compare_reals(&lower, &gap, &policy),
                        Some(Ordering::Less),
                        "{gap:?} must exceed {lower:?} (ordered={ordered})"
                    );
                    assert_eq!(compare_reals(&gap, &upper, &policy), Some(Ordering::Less));
                }
            }
        }
    }

    /// Bound an interior probe by the intended irrational roots under repeated factors and
    /// changes of scale.
    #[test]
    fn strict_gap_preserves_irrational_and_repeated_root_ownership() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for scale in [Real::one(), rational(-7, 97), Real::pi()] {
                for (left_coefficients, right_coefficients, left_square, right_square) in [
                    (&[-1, 0, 2][..], &[-3, 0, 4][..], [1, 2], [3, 4]),
                    (&[1, 0, -4, 0, 4], &[9, 0, -24, 0, 16], [1, 2], [3, 4]),
                    (
                        &[-1, 0, 2],
                        &[-524_289, 0, 1_048_576],
                        [1, 2],
                        [524_289, 1_048_576],
                    ),
                ] {
                    let make_parameter = |coefficients: &[i32]| {
                        algebraic_parameter(&decided(
                            BezierParameterPolynomial::try_new_power_basis_with_policy(
                                coefficients
                                    .iter()
                                    .map(|value| Real::from(*value) * &scale)
                                    .collect(),
                                &policy,
                            )
                            .unwrap(),
                            "scaled root polynomial",
                        ))
                    };
                    let left = make_parameter(left_coefficients);
                    let right = make_parameter(right_coefficients);
                    for ordered in [false, true] {
                        let gap = decided(
                            if ordered {
                                left.strict_scalar_between_ordered(&right, &policy)
                            } else {
                                left.strict_scalar_between(&right, &policy)
                            }
                            .unwrap(),
                            "strict interior of irrational isolators",
                        );
                        assert!(gap.exact_rational_ref().is_some());
                        let square = &gap * &gap;
                        assert_eq!(
                            compare_reals(
                                &square,
                                &rational(left_square[0], left_square[1]),
                                &policy
                            ),
                            Some(Ordering::Greater)
                        );
                        assert_eq!(
                            compare_reals(
                                &square,
                                &rational(right_square[0], right_square[1]),
                                &policy
                            ),
                            Some(Ordering::Less)
                        );
                    }
                }
            }
            let root = algebraic_parameter(&polynomial(&[-1, 0, 2]));
            for (left, right, lower, upper) in [
                (
                    BezierParameter2::Exact(rational(3, 5)),
                    root.clone(),
                    rational(3, 5),
                    rational(1, 2).sqrt().unwrap(),
                ),
                (
                    root.clone(),
                    BezierParameter2::Exact(rational(4, 5)),
                    rational(1, 2).sqrt().unwrap(),
                    rational(4, 5),
                ),
                (
                    BezierParameter2::Exact((Real::pi() / Real::from(8_i8)).unwrap()),
                    root.clone(),
                    (Real::pi() / Real::from(8_i8)).unwrap(),
                    rational(1, 2).sqrt().unwrap(),
                ),
                (
                    root,
                    BezierParameter2::Exact((Real::pi() / Real::from(4_i8)).unwrap()),
                    rational(1, 2).sqrt().unwrap(),
                    (Real::pi() / Real::from(4_i8)).unwrap(),
                ),
                (
                    BezierParameter2::Exact(rational(1, 2).sqrt().unwrap()),
                    BezierParameter2::Exact(rational(3, 4).sqrt().unwrap()),
                    rational(1, 2).sqrt().unwrap(),
                    rational(3, 4).sqrt().unwrap(),
                ),
            ] {
                for sample in [
                    left.strict_scalar_between(&right, &policy),
                    left.strict_scalar_between_ordered(&right, &policy),
                    crate::CurveParameterRange2::new_validated(
                        left.clone().into(),
                        right.clone().into(),
                    )
                    .strict_interior_scalar(&policy),
                    crate::CurveParameterRange2::new_validated(
                        right.clone().into(),
                        left.clone().into(),
                    )
                    .strict_interior_scalar(&policy),
                ] {
                    let gap = decided(sample.unwrap(), "mixed exact/algebraic interior");
                    assert_eq!(compare_reals(&lower, &gap, &policy), Some(Ordering::Less));
                    assert_eq!(compare_reals(&gap, &upper, &policy), Some(Ordering::Less));
                }
            }
        }
    }

    /// Keep a large rational parameter isolated until projection requests its scalar witness.
    #[test]
    fn isolation_retains_large_rational_roots_until_projection_is_requested() {
        let denominator = (BigUint::one() << 96_usize) + BigUint::one();
        let numerator = (BigInt::one() << 95_usize) + BigInt::one();
        let expected = Real::new(
            HyperRational::from_bigint_fraction(numerator.clone(), denominator.clone()).unwrap(),
        );
        let numerator = Real::new(HyperRational::from_bigint(numerator));
        let denominator = Real::new(HyperRational::from_bigint(BigInt::from(denominator)));
        // (D*t-N)*(t^2-2) has exactly one root in [0,1]: N/D.
        // It is neither a dyadic subdivision point nor a linear carrier.
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for scale in [Real::one(), rational(-7, 97)] {
                let defining = decided(
                    BezierParameterPolynomial::try_new_power_basis_with_policy(
                        [
                            Real::from(2_i8) * &numerator,
                            Real::from(-2_i8) * &denominator,
                            -numerator.clone(),
                            denominator.clone(),
                        ]
                        .into_iter()
                        .map(|value| value * &scale)
                        .collect(),
                        &policy,
                    )
                    .unwrap(),
                    "large rational root polynomial",
                );
                let result = decided(
                    defining
                        .isolate_unit_interval_roots_with_trace_with_policy(&policy)
                        .unwrap(),
                    "large rational root isolation",
                );
                assert_eq!(result.roots().len(), 1);
                assert_eq!(result.trace().rational_reconstruction_refinements(), 0);
                let BezierParameter2::Algebraic(root) = &result.roots()[0] else {
                    panic!("optional rational reconstruction must remain demand-driven")
                };
                assert!(root.data.shared.represented_exact_point.get().is_none());
                assert_eq!(
                    root.represented_exact_point_with_policy(&policy).unwrap(),
                    Classification::Decided(Some(expected.clone()))
                );
                assert_eq!(
                    result.roots()[0]
                        .same_value(&BezierParameter2::Exact(expected.clone()), &policy)
                        .unwrap(),
                    Classification::Decided(true)
                );
            }
        }
    }

    /// Follow rational reconstruction into either child and check the recorded refinement
    /// counts.
    #[test]
    fn rational_reconstruction_reuses_sturm_ownership_across_both_children() {
        let cases = [
            (&[1, -3, -2, 6][..], [1, 4], [1, 2], Some([1, 3])),
            (&[-1, -3, 2, 6][..], [-1, 2], [-1, 4], Some([-1, 3])),
            (&[4, -5, -8, 10][..], [3, 4], [7, 8], Some([4, 5])),
            (&[-1, 6, -7, -12, 18][..], [1, 4], [1, 2], Some([1, 3])),
            // This isolator owns sqrt(1/2), not the rational root 1/3.
            (&[1, -3, -2, 6][..], [2, 3], [3, 4], None),
            // A midpoint root must return before treating it as a new bound.
            (&[1, -2, -2, 4][..], [3, 8], [5, 8], Some([1, 2])),
        ];
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for scale in [Real::one(), rational(-7, 97)] {
                for (coefficients, lower, upper, expected) in cases {
                    let Classification::Decided(polynomial) =
                        BezierParameterPolynomial::try_new_power_basis_with_policy(
                            coefficients
                                .iter()
                                .map(|value| Real::from(*value) * &scale)
                                .collect(),
                            &policy,
                        )
                        .unwrap()
                    else {
                        panic!("exact rational polynomial");
                    };
                    let Classification::Decided(interval) =
                        BezierParameterInterval::try_new_with_policy(
                            rational(lower[0], lower[1]),
                            rational(upper[0], upper[1]),
                            &policy,
                        )
                        .unwrap()
                    else {
                        panic!("exact ordered interval");
                    };
                    let Classification::Decided(root) =
                        BezierAlgebraicParameter2::try_isolate_with_policy(
                            polynomial.clone(),
                            interval,
                            &policy,
                        )
                        .unwrap()
                    else {
                        panic!("one exact isolated root");
                    };
                    let Classification::Decided(sequence) =
                        root.retained_sturm_sequence(&policy).unwrap()
                    else {
                        panic!("exact rational Sturm chain");
                    };
                    let mut trace = BezierRootIsolationTrace2::default();
                    let result = root
                        .represented_rational_root_with_sequence(
                            &policy,
                            rational_root_denominator_bound(&polynomial).unwrap(),
                            &sequence,
                            Some(&mut trace),
                        )
                        .unwrap();
                    assert_eq!(
                        result,
                        Classification::Decided(expected.map(|value| rational(value[0], value[1])))
                    );
                    assert_eq!(
                        trace.interval_root_counts,
                        trace.rational_reconstruction_refinements
                    );
                    if expected == Some([1, 2]) {
                        assert_eq!(trace.rational_reconstruction_refinements, 0);
                    } else {
                        assert!(trace.rational_reconstruction_refinements >= 2);
                    }
                }
            }
        }
    }

    /// Reject reconstruction only when a modular reduction excludes all rational roots.
    #[test]
    fn modular_sieve_rejects_only_rootless_rational_reductions() {
        assert_eq!(
            rational_root_denominator_bound(&polynomial(&[-1, 0, 2])),
            None
        );
        assert_eq!(
            rational_root_denominator_bound(&polynomial(&[1, -4, 4])),
            Some(BigUint::from(4_u8))
        );
        // (2t - 1)(2t² - 1) retains reconstruction because one of its
        // three roots is rational.
        assert_eq!(
            rational_root_denominator_bound(&polynomial(&[1, -2, -2, 4])),
            Some(BigUint::from(4_u8))
        );
    }

    /// Compare small-modulus arithmetic with floor remainders for signed values including a
    /// 200-bit input.
    #[test]
    fn native_small_modulus_matches_bigint_floor_remainder() {
        let wide = (BigInt::one() << 200_usize) + BigInt::from(123_456_789_u64);
        let values = [
            BigInt::zero(),
            BigInt::from(1_i8),
            BigInt::from(-1_i8),
            BigInt::from(i128::MAX),
            BigInt::from(i128::MIN),
            wide.clone(),
            -wide,
        ];
        for prime in [2_u32, 3, 5, 7, 11, 13, 17, 19, 23, 29, 31] {
            let modulus = BigInt::from(prime);
            for value in &values {
                assert_eq!(
                    bigint_modulo_u32(value, prime),
                    value
                        .mod_floor(&modulus)
                        .to_u32()
                        .expect("small-prime residue fits u32")
                );
            }
        }
    }

    /// Check endpoint values of a polynomial with transcendental and radical coefficients.
    #[test]
    fn nonrational_power_evaluation_uses_exact_endpoint_identities() {
        let coefficients = [
            Real::pi(),
            Real::e(),
            Real::from(2_i32).sqrt().unwrap(),
            Real::from(3_i32).ln().unwrap(),
            Real::from(5_i32).sqrt().unwrap(),
        ];

        assert_eq!(
            Real::eval_poly(&coefficients, &Real::zero()),
            coefficients[0]
        );
        assert_eq!(
            Real::eval_poly(&coefficients, &Real::one()),
            Real::sum_refs(&coefficients)
        );
    }

    /// Recover low-degree scalar roots and verify that the Sturm construction count stays
    /// zero.
    #[test]
    fn nonrational_low_degree_roots_materialize_without_sturm_work() {
        let alpha = r!(1 / 8).sqrt().unwrap();
        let half = rational(1, 2);
        let quarter = rational(1, 4);
        let cases = [
            (
                vec![-(&alpha * &half), alpha.clone()],
                vec![half.clone()],
                vec![Classification::Decided(true)],
            ),
            (
                vec![rational(1, 16), Real::from(-2_i8) * &alpha, Real::one()],
                vec![&alpha - &quarter, &alpha + &quarter],
                vec![Classification::Decided(true), Classification::Decided(true)],
            ),
            (
                vec![rational(1, 8), Real::from(-2_i8) * &alpha, Real::one()],
                vec![alpha.clone()],
                vec![Classification::Decided(false)],
            ),
            (
                vec![rational(3, 16), Real::from(-2_i8) * &alpha, Real::one()],
                Vec::new(),
                Vec::new(),
            ),
            (
                vec![rational(-7, 8), Real::from(-2_i8) * &alpha, Real::one()],
                Vec::new(),
                Vec::new(),
            ),
        ];

        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (coefficients, expected_roots, expected_simple) in &cases {
                let polynomial = decided(
                    BezierParameterPolynomial::try_new_power_basis_with_policy(
                        coefficients.clone(),
                        &policy,
                    )
                    .unwrap(),
                    "non-rational low-degree polynomial",
                );
                let result = decided(
                    polynomial
                        .isolate_unit_interval_roots_with_trace_with_policy(&policy)
                        .unwrap(),
                    "non-rational low-degree roots",
                );
                assert_eq!(result.trace(), &BezierRootIsolationTrace2::default());
                assert_eq!(result.roots().len(), expected_roots.len());
                for (root, expected) in result.roots().iter().zip(expected_roots) {
                    let BezierParameter2::Exact(root) = root else {
                        panic!("a scalar-tower root retained an algebraic wrapper");
                    };
                    assert_eq!(real_sign(&(root - expected), &policy), Some(RealSign::Zero));
                    assert_eq!(
                        real_sign(&polynomial.evaluate(root), &policy),
                        Some(RealSign::Zero)
                    );
                }
                assert_eq!(
                    polynomial
                        .simple_root_classifications(result.roots(), &policy)
                        .unwrap(),
                    *expected_simple
                );
            }
        }
    }

    /// Verify the represented unit root of t²+t−√(1/2) against its original equation.
    #[test]
    fn nested_nonrational_quadratic_root_materializes_exactly() {
        let alpha = r!(1 / 2).sqrt().unwrap();
        let coefficients = vec![-alpha, Real::one(), Real::one()];

        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let polynomial = decided(
                BezierParameterPolynomial::try_new_power_basis_with_policy(
                    coefficients.clone(),
                    &policy,
                )
                .unwrap(),
                "nested-radical polynomial",
            );
            let roots = decided(
                polynomial
                    .isolate_unit_interval_roots_with_policy(&policy)
                    .unwrap(),
                "nested-radical root",
            );
            let [root] = roots.as_slice() else {
                panic!("the nested-radical polynomial must have one unit root");
            };
            let BezierParameter2::Exact(root) = root else {
                panic!("a scalar-tower root retained an algebraic wrapper");
            };
            assert_eq!(
                real_sign(&polynomial.evaluate(root), &policy),
                Some(RealSign::Zero)
            );
            assert_eq!(
                polynomial
                    .simple_root_classifications(&roots, &policy)
                    .unwrap(),
                vec![Classification::Decided(true)]
            );
        }
    }

    /// Parameter import rechecks the live point equation in both supported
    /// domains. Removing a stale witness still leaves a false singleton.
    #[test]
    fn imported_point_equations_must_hold_before_parameter_publication() {
        let half = (Real::one() / Real::from(2)).unwrap();
        let cube_root = half.clone().cbrt().unwrap();
        let mut cubic = AlgebraicRootRepresentation::from_exact_value(&cube_root).unwrap();
        cubic.polynomial_coefficients = [-1, 0, 0, 2].map(Real::from).to_vec();
        cubic.interval.exact_root = None;
        let mut source = AlgebraicRootRepresentation::from_exact_value(&half).unwrap();
        source.polynomial_coefficients[0] = -Real::one();
        for witness in [Some(half), None] {
            source.interval.exact_root = witness;
            for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
                for unit_domain in [true, false] {
                    assert_eq!(
                        BezierParameter2::from_algebraic_root_representation_with_domain(
                            &cubic,
                            unit_domain,
                            &policy
                        )
                        .unwrap(),
                        Classification::Decided(BezierParameter2::Exact(cube_root.clone()))
                    );
                    assert_eq!(
                        BezierParameter2::from_algebraic_root_representation_with_domain(
                            &source,
                            unit_domain,
                            &policy
                        )
                        .unwrap(),
                        Classification::Uncertain(UncertaintyReason::Predicate)
                    );
                }
            }
        }
    }

    /// Import factored rational and symbolic equations after counting their
    /// owned roots. Keep the selected value and excluded endpoint for exact
    /// comparison tests in both evaluation policies.
    fn imported_parameters_with_excluded_endpoint_roots(
        policy: &CurveContext,
    ) -> Vec<(BezierParameter2, Real, Real)> {
        let square_root = Real::from(2).sqrt().unwrap();
        let pi = Real::pi();
        let cases = [
            (
                vec![Real::zero(), -Real::one(), Real::one()],
                Real::zero(),
                Real::one(),
                Real::one(),
            ),
            (
                vec![Real::zero(), -Real::one(), Real::one()],
                Real::zero(),
                Real::from(2),
                Real::one(),
            ),
            (
                [2, -2, -1, 1].map(Real::from).to_vec(),
                Real::one(),
                Real::from(2),
                square_root.clone(),
            ),
            (
                [4, -8, 0, 8, -3, -2, 1].map(Real::from).to_vec(),
                Real::one(),
                Real::from(2),
                square_root,
            ),
            (
                vec![Real::zero(), -pi.clone(), Real::one()],
                Real::zero(),
                &pi + Real::one(),
                pi,
            ),
        ];
        cases
            .into_iter()
            .map(|(coefficients, lower, upper, selected)| {
                let sequence = UnivariateSturmSequence::from_coefficients(
                    &coefficients,
                    hypersolve::PredicatePolicy::STRICT,
                )
                .unwrap();
                assert_eq!(
                    sequence.root_count(&lower, &upper, hypersolve::PredicatePolicy::STRICT,),
                    Ok(1)
                );
                let mut representation = AlgebraicRootRepresentation {
                    constraint_index: 0,
                    symbol: hypersolve::SymbolId(0),
                    interval_index: 0,
                    polynomial_coefficients: coefficients,
                    interval: hypersolve::IsolatedRootInterval {
                        lower: lower.clone(),
                        upper,
                        exact_root: None,
                        distinct_root_count: 1,
                    },
                    validation: hypersolve::AlgebraicRootValidationReport {
                        status: hypersolve::AlgebraicRootValidationStatus::Valid,
                        message: None,
                    },
                };
                representation.validation = hypersolve::validate_algebraic_root_representation(
                    &representation,
                    hypersolve::PredicatePolicy::STRICT,
                );
                assert!(representation.is_valid());
                let parameter = decided(
                    BezierParameter2::from_algebraic_root_representation_unbounded(
                        &representation,
                        policy,
                    )
                    .unwrap(),
                    "imported half-open singleton",
                );
                (parameter, selected, lower)
            })
            .collect()
    }

    /// Compare imported selections against both included and excluded roots at partition
    /// boundaries.
    #[test]
    fn imported_root_comparisons_preserve_owned_and_excluded_endpoints() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            policy.strict_predicate_pass(|| {
                let mut failures = Vec::new();
                for (case, (parameter, selected, excluded)) in
                    imported_parameters_with_excluded_endpoint_roots(&policy)
                        .into_iter()
                        .enumerate()
                {
                    let selected_parameter = BezierParameter2::Exact(selected.clone());
                    let excluded_parameter = BezierParameter2::Exact(excluded.clone());
                    for (label, correct) in [
                        (
                            "owned equality",
                            matches!(
                                parameter.same_value(&selected_parameter, &policy),
                                Ok(Classification::Decided(true))
                            ),
                        ),
                        (
                            "excluded inequality",
                            matches!(
                                parameter.same_value(&excluded_parameter, &policy),
                                Ok(Classification::Decided(false))
                            ),
                        ),
                        (
                            "owned interval order",
                            matches!(
                                parameter.cmp_by_interval_with_policy(&selected_parameter, &policy),
                                Ok(Classification::Decided(Ordering::Equal))
                            ),
                        ),
                        (
                            "owned refined order",
                            matches!(
                                parameter
                                    .cmp_by_refinement_with_policy(&selected_parameter, &policy),
                                Ok(Classification::Decided(Ordering::Equal))
                            ),
                        ),
                        (
                            "excluded order",
                            matches!(
                                parameter
                                    .cmp_by_refinement_with_policy(&excluded_parameter, &policy),
                                Ok(Classification::Decided(Ordering::Greater))
                            ),
                        ),
                        (
                            "selected residual",
                            matches!(
                                signed_coefficients_at_parameter(
                                    &[-selected, Real::one()],
                                    &parameter,
                                    &policy
                                ),
                                Ok(Classification::Decided(RealSign::Zero))
                            ),
                        ),
                        (
                            "excluded residual",
                            matches!(
                                signed_coefficients_at_parameter(
                                    &[-excluded, Real::one()],
                                    &parameter,
                                    &policy
                                ),
                                Ok(Classification::Decided(RealSign::Positive))
                            ),
                        ),
                    ] {
                        if !correct {
                            failures.push((case, label));
                        }
                    }
                }
                assert!(
                    failures.is_empty(),
                    "imported root ownership under {policy:?}: {failures:?}"
                );
            });
        }
    }

    /// Reverse the chart and verify that the selected endpoint follows the source ownership
    /// rule.
    #[test]
    fn decreasing_root_charts_preserve_owned_and_excluded_endpoints() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            policy.strict_predicate_pass(|| {
                let mut failures = Vec::new();
                for (case, (parameter, selected, excluded)) in
                    imported_parameters_with_excluded_endpoint_roots(&policy)
                        .into_iter()
                        .enumerate()
                {
                    let maps = [
                        (
                            "complement",
                            parameter.unit_complement().map(Classification::Decided),
                            Real::one() - &selected,
                            Real::one() - &excluded,
                        ),
                        (
                            "affine",
                            parameter.affine_image_unbounded(
                                &Real::from(-2),
                                &Real::from(3),
                                &policy,
                            ),
                            Real::from(3) - Real::from(2) * &selected,
                            Real::from(3) - Real::from(2) * &excluded,
                        ),
                        (
                            "projective",
                            parameter.projective_image_unbounded(
                                &[Real::one(), Real::zero()],
                                &[Real::one(), Real::one()],
                                &policy,
                            ),
                            (Real::one() / (Real::one() + &selected)).unwrap(),
                            (Real::one() / (Real::one() + &excluded)).unwrap(),
                        ),
                    ];
                    for (chart, mapped, selected, excluded) in maps {
                        let Ok(Classification::Decided(mapped)) = mapped else {
                            failures.push((case, chart, "construction"));
                            continue;
                        };
                        for (label, correct) in [
                            (
                                "owned equality",
                                matches!(
                                    mapped.same_value(
                                        &BezierParameter2::Exact(selected.clone()),
                                        &policy
                                    ),
                                    Ok(Classification::Decided(true))
                                ),
                            ),
                            (
                                "excluded inequality",
                                matches!(
                                    mapped.same_value(
                                        &BezierParameter2::Exact(excluded.clone()),
                                        &policy
                                    ),
                                    Ok(Classification::Decided(false))
                                ),
                            ),
                            (
                                "owned interval order",
                                matches!(
                                    mapped.cmp_by_interval_with_policy(
                                        &BezierParameter2::Exact(selected.clone()),
                                        &policy
                                    ),
                                    Ok(Classification::Decided(Ordering::Equal))
                                ),
                            ),
                            (
                                "owned refined order",
                                matches!(
                                    mapped.cmp_by_refinement_with_policy(
                                        &BezierParameter2::Exact(selected.clone()),
                                        &policy
                                    ),
                                    Ok(Classification::Decided(Ordering::Equal))
                                ),
                            ),
                            (
                                "selected residual",
                                matches!(
                                    signed_coefficients_at_parameter(
                                        &[-selected, Real::one()],
                                        &mapped,
                                        &policy
                                    ),
                                    Ok(Classification::Decided(RealSign::Zero))
                                ),
                            ),
                            (
                                "excluded residual",
                                matches!(
                                    signed_coefficients_at_parameter(
                                        &[-excluded, Real::one()],
                                        &mapped,
                                        &policy
                                    ),
                                    Ok(Classification::Decided(RealSign::Negative))
                                ),
                            ),
                        ] {
                            if !correct {
                                failures.push((case, chart, label));
                            }
                        }
                    }
                }
                assert!(
                    failures.is_empty(),
                    "decreasing chart ownership under {policy:?}: {failures:?}"
                );
            });
        }
    }

    /// Attach a witness from a strict linear sign proof while retaining the source
    /// coefficients for replay.
    #[test]
    fn strict_linear_queries_retain_witnesses_after_rational_reconstruction_declines() {
        let alpha = rational(1, 2).sqrt().unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for scale in [Real::one(), Real::from(-7), Real::pi()] {
                let parameter = algebraic_parameter(&polynomial(&[-1, 0, 2]));
                let BezierParameter2::Algebraic(owner) = &parameter else {
                    unreachable!()
                };
                assert!(matches!(
                    owner.represented_exact_point_with_policy(&policy).unwrap(),
                    Classification::Decided(None)
                ));
                let refined = crate::test_support::decided_ok(
                    parameter.clone().refined_isolating_interval(3, &policy),
                );
                assert!(parameter.scalar().is_none());
                policy.strict_predicate_pass(|| {
                    assert_eq!(
                        signed_coefficients_at_parameter(
                            &[-(&scale * &alpha), scale.clone(), Real::zero()],
                            &parameter,
                            &policy,
                        )
                        .unwrap(),
                        Classification::Decided(RealSign::Zero)
                    );
                });
                for retained in [&parameter, &refined] {
                    let scalar = retained
                        .scalar()
                        .expect("a proved linear zero must retain its exact scalar witness");
                    assert_eq!(
                        compare_reals(scalar, &alpha, &policy),
                        Some(Ordering::Equal)
                    );
                    let interval = decided(
                        retained.known_interval_with_policy(&policy).unwrap(),
                        "the witnessed parameter's enclosure",
                    );
                    assert_eq!(
                        compare_reals(interval.start(), interval.end(), &policy),
                        Some(Ordering::Equal)
                    );
                }
                let Classification::Decided(Some(recovered)) =
                    owner.represented_exact_point_with_policy(&policy).unwrap()
                else {
                    panic!("failed rational reconstruction must not reject an irrational witness");
                };
                assert_eq!(
                    compare_reals(&recovered, &alpha, &policy),
                    Some(Ordering::Equal)
                );
                let replay = crate::bezier_algebraic_image::certified_parameter_representation(
                    owner, &policy,
                )
                .unwrap();
                assert_eq!(
                    compare_reals(
                        replay
                            .exact_point_witness()
                            .expect("replay must reuse the witness"),
                        &alpha,
                        &policy,
                    ),
                    Some(Ordering::Equal)
                );
                assert!(replay.polynomial_coefficients == owner.polynomial().coefficients());
            }
        }
    }

    /// Reuse certified equality witnesses for parameters including radicals and
    /// transcendental expressions.
    #[test]
    fn strict_scalar_equalities_retain_arbitrary_real_parameter_witnesses() {
        let alpha = rational(1, 2).sqrt().unwrap();
        let pi_quarter = (Real::pi() / Real::from(4)).unwrap();
        let linear = decided(
            BezierParameterPolynomial::try_new_power_basis_with_policy(
                vec![-pi_quarter.clone(), Real::one()],
                &CurveContext::STRICT,
            )
            .unwrap(),
            "an arbitrary Real linear root",
        );
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (defining, expected) in [
                (polynomial(&[-1, 0, 2]), alpha.clone()),
                (linear.clone(), pi_quarter.clone()),
            ] {
                let parameter = algebraic_parameter(&defining);
                let shared = parameter.clone();
                for rejected in [Real::zero(), rational(3, 5), -expected.clone()] {
                    assert_eq!(
                        parameter
                            .same_value(&BezierParameter2::Exact(rejected), &policy)
                            .unwrap(),
                        Classification::Decided(false)
                    );
                    assert!(parameter.scalar().is_none());
                }
                policy.strict_predicate_pass(|| {
                    assert_eq!(
                        parameter
                            .same_value(&BezierParameter2::Exact(expected.clone()), &policy)
                            .unwrap(),
                        Classification::Decided(true)
                    );
                });
                let scalar = shared
                    .scalar()
                    .expect("strict equality must retain the shared exact scalar witness");
                assert_eq!(
                    compare_reals(scalar, &expected, &policy),
                    Some(Ordering::Equal)
                );
                let general = crate::CurveParameter2::from(shared.clone());
                assert_eq!(
                    compare_reals(
                        general
                            .scalar()
                            .expect("the general view must reuse the witness"),
                        &expected,
                        &policy
                    ),
                    Some(Ordering::Equal)
                );
                let reversed = shared.unit_complement().unwrap();
                assert_eq!(
                    reversed
                        .same_value(&BezierParameter2::Exact(Real::one() - expected), &policy)
                        .unwrap(),
                    Classification::Decided(true)
                );
            }
        }
    }

    /// Refine the witnessed positive root of 2t² = 1 without losing
    /// the shared root identity or replacing its definition.
    #[test]
    fn cached_scalar_refinement_preserves_the_selected_root_authority() {
        let half = rational(1, 2);
        let root = half.clone().sqrt().unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let polynomial = match BezierParameterPolynomial::try_new_power_basis_with_policy(
                vec![-half.clone(), Real::zero(), Real::one()],
                &policy,
            )
            .unwrap()
            {
                Classification::Decided(polynomial) => polynomial,
                Classification::Uncertain(reason) => panic!("polynomial: {reason:?}"),
            };
            let interval = match BezierParameterInterval::try_new_with_policy(
                Real::zero(),
                Real::one(),
                &policy,
            )
            .unwrap()
            {
                Classification::Decided(interval) => interval,
                Classification::Uncertain(reason) => panic!("interval: {reason:?}"),
            };
            let selected =
                BezierAlgebraicParameter2::from_certified_singleton(polynomial, interval);
            let parameter = BezierParameter2::Algebraic(selected.clone());
            assert_eq!(
                parameter
                    .same_value(&BezierParameter2::Exact(root.clone()), &policy)
                    .unwrap(),
                Classification::Decided(true)
            );
            let mut refinement = BezierParameterRefinement2::new(&parameter, &policy);
            for steps in [1, 8, 32] {
                let refined = crate::test_support::decided_ok(refinement.refine_to(steps));
                let BezierParameter2::Algebraic(retained) = refined else {
                    panic!("a scalar view must not replace its selected-root authority");
                };
                assert!(Arc::ptr_eq(&selected.data.shared, &retained.data.shared));
                assert_eq!(retained.polynomial(), selected.polynomial());
                assert_eq!(refined.scalar(), Some(&root));
                assert_eq!(
                    signed_coefficients_at_parameter(
                        selected.polynomial().coefficients(),
                        refined,
                        &policy
                    )
                    .unwrap(),
                    Classification::Decided(RealSign::Zero)
                );
            }
        }
    }

    /// Refine simple and repeated selections of √(1/2) without embedding unrelated irrational
    /// bracket expressions.
    #[test]
    fn root_refinement_does_not_embed_irrational_isolator_bounds() {
        // Both the sign-change path and repeated-root Sturm path select
        // sqrt(1/2). Their bounds deliberately come from unrelated exact
        // scalar expressions, not just rational input coordinates.
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for defining in [polynomial(&[-1, 0, 2]), polynomial(&[1, 0, -4, 0, 4])] {
                for (lower, upper) in [
                    (
                        (Real::pi() / Real::from(8_i8)).unwrap(),
                        rational(3, 4).sqrt().unwrap(),
                    ),
                    (
                        rational(3, 8).sqrt().unwrap(),
                        (Real::pi() / Real::from(4_i8)).unwrap(),
                    ),
                ] {
                    let interval = decided(
                        BezierParameterInterval::try_new_with_policy(lower, upper, &policy)
                            .unwrap(),
                        "ordered irrational root bounds",
                    );
                    let selected = decided(
                        BezierAlgebraicParameter2::try_isolate_with_policy(
                            defining.clone(),
                            interval,
                            &policy,
                        )
                        .unwrap(),
                        "one positive square root",
                    );
                    let parameter = BezierParameter2::Algebraic(selected.clone());
                    let mut refinement = BezierParameterRefinement2::new(&parameter, &policy);
                    for steps in [8, 32, 128] {
                        let BezierParameter2::Algebraic(refined) =
                            crate::test_support::decided_ok(refinement.refine_to(steps))
                        else {
                            panic!("an irrational root retains its original algebraic owner");
                        };
                        assert!(Arc::ptr_eq(&refined.data.shared, &selected.data.shared));
                        assert_eq!(refined.polynomial(), selected.polynomial());
                        let interval = refined.interval();
                        assert!(interval.start().exact_rational_ref().is_some());
                        assert!(interval.end().exact_rational_ref().is_some());
                        // Independent signs of 2t²-1 prove the selected
                        // positive root is still strictly inside its bounds.
                        assert_eq!(
                            real_sign(
                                &(Real::from(2_i8) * interval.start() * interval.start()
                                    - Real::one()),
                                &policy
                            ),
                            Some(RealSign::Negative)
                        );
                        assert_eq!(
                            real_sign(
                                &(Real::from(2_i8) * interval.end() * interval.end() - Real::one()),
                                &policy
                            ),
                            Some(RealSign::Positive)
                        );
                    }
                }
            }
        }
    }

    /// Require a rational interior probe even when the endpoint already has a nonrational
    /// scalar witness.
    #[test]
    fn interior_probes_do_not_embed_endpoint_expressions() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let alpha = rational(1, 2).sqrt().unwrap();
            let selected = algebraic_parameter(&polynomial(&[-1, 0, 2]));
            assert_eq!(
                selected
                    .same_value(&BezierParameter2::Exact(alpha.clone()), &policy)
                    .unwrap(),
                Classification::Decided(true)
            );
            assert!(selected.scalar().is_some());
            let pi_quarter = (Real::pi() / Real::from(4_i8)).unwrap();
            let narrow_upper = &pi_quarter + Real::from(2_i8).powi_i64(-600).unwrap();
            for (lower, upper, lower_value, upper_value) in [
                (
                    selected,
                    BezierParameter2::Exact(Real::one()),
                    alpha.clone(),
                    Real::one(),
                ),
                (
                    BezierParameter2::Exact(alpha.clone()),
                    BezierParameter2::Exact(pi_quarter.clone()),
                    alpha,
                    pi_quarter.clone(),
                ),
                (
                    BezierParameter2::Exact(pi_quarter.clone()),
                    BezierParameter2::Exact(narrow_upper.clone()),
                    pi_quarter,
                    narrow_upper,
                ),
            ] {
                for result in [
                    lower.strict_scalar_between(&upper, &policy),
                    lower.strict_scalar_between_ordered(&upper, &policy),
                    crate::CurveParameterRange2::new_validated(
                        lower.clone().into(),
                        upper.clone().into(),
                    )
                    .strict_interior_scalar(&policy),
                    crate::CurveParameterRange2::new_validated(
                        upper.clone().into(),
                        lower.clone().into(),
                    )
                    .strict_interior_scalar(&policy),
                ] {
                    let probe = decided(result.unwrap(), "a probe inside the proved gap");
                    assert!(probe.exact_rational_ref().is_some());
                    for difference in [&probe - &lower_value, &upper_value - &probe] {
                        assert!(matches!(
                            difference.certified_sign_until(-2048),
                            CertifiedRealSign::Known {
                                sign: RealSign::Positive,
                                ..
                            }
                        ));
                    }
                }
            }
        }
    }

    /// Keep scalar evidence absent after a nonlinear zero or a policy-qualified linear
    /// comparison.
    #[test]
    fn nonlinear_and_approximate_zeroes_do_not_create_scalar_witnesses() {
        let alpha = rational(1, 2).sqrt().unwrap();
        let epsilon = Real::one() - Real::from(2_i8).powi_i64(-600).unwrap().cos();
        assert_eq!(real_sign(&epsilon, &CurveContext::STRICT), None);

        let parameter = algebraic_parameter(&polynomial(&[-1, 0, 2]));
        assert_eq!(
            signed_coefficients_at_parameter(
                &[Real::from(-1), Real::zero(), Real::from(2)],
                &parameter,
                &CurveContext::STRICT,
            )
            .unwrap(),
            Classification::Decided(RealSign::Zero)
        );
        assert!(parameter.scalar().is_none());

        let approximate =
            crate::policy::resolve_certified_operation(&CurveContext::APPROXIMATE_512, |attempt| {
                signed_coefficients_at_parameter(
                    &[-alpha.clone(), Real::one(), epsilon.clone()],
                    &parameter,
                    attempt,
                )
            })
            .unwrap();
        assert_eq!(approximate.value, Classification::Decided(RealSign::Zero));
        assert_eq!(
            approximate.certainty,
            crate::CurveCertainty::Approximate512Consumed
        );
        assert!(parameter.scalar().is_none());

        let nearby = BezierParameter2::Exact(&alpha + epsilon);
        let approximate =
            crate::policy::resolve_certified_operation(&CurveContext::APPROXIMATE_512, |attempt| {
                parameter.same_value(&nearby, attempt)
            })
            .unwrap();
        assert_eq!(approximate.value, Classification::Decided(true));
        assert_eq!(
            approximate.certainty,
            crate::CurveCertainty::Approximate512Consumed
        );
        assert!(parameter.scalar().is_none());

        assert_eq!(
            parameter
                .same_value(
                    &BezierParameter2::Exact(alpha.clone()),
                    &CurveContext::STRICT
                )
                .unwrap(),
            Classification::Decided(true)
        );
        assert_eq!(
            compare_reals(
                parameter
                    .scalar()
                    .expect("the later strict witness must be retained"),
                &alpha,
                &CurveContext::STRICT,
            ),
            Some(Ordering::Equal)
        );
    }

    /// Import a collapsed interval at 1/π as a direct value and verify the exact scalar.
    #[test]
    fn collapsed_exact_real_representation_imports_as_an_exact_parameter() {
        let value = (Real::one() / Real::pi()).unwrap();
        let mut representation = AlgebraicRootRepresentation {
            constraint_index: 0,
            symbol: hypersolve::SymbolId(0),
            interval_index: 0,
            polynomial_coefficients: vec![-value.clone(), Real::one()],
            interval: hypersolve::IsolatedRootInterval {
                lower: value.clone(),
                upper: value.clone(),
                exact_root: None,
                distinct_root_count: 1,
            },
            validation: hypersolve::AlgebraicRootValidationReport {
                status: hypersolve::AlgebraicRootValidationStatus::Valid,
                message: None,
            },
        };
        representation.validation = hypersolve::validate_algebraic_root_representation(
            &representation,
            hypersolve::PredicatePolicy::STRICT,
        );
        assert!(representation.is_valid());

        let imported = decided(
            BezierParameter2::from_algebraic_root_representation(
                &representation,
                &CurveContext::STRICT,
            )
            .unwrap(),
            "collapsed exact-Real representation",
        );
        let BezierParameter2::Exact(imported) = imported else {
            panic!("a collapsed exact-Real isolator retained an algebraic wrapper");
        };
        assert_eq!(
            compare_reals(&imported, &value, &CurveContext::STRICT),
            Some(Ordering::Equal)
        );
    }

    /// Multiply several factors by known rational-root factors and require the reconstruction
    /// sieve to retain them.
    #[test]
    fn modular_sieve_retains_polynomials_with_known_rational_roots() {
        for denominator in 1_i32..=8 {
            for numerator in 0_i32..=denominator {
                for quotient in [[3, -5, 2].as_slice(), &[-7, 0, 4], &[1]] {
                    let mut coefficients = vec![0_i32; quotient.len() + 1];
                    for (degree, coefficient) in quotient.iter().enumerate() {
                        coefficients[degree] -= numerator * coefficient;
                        coefficients[degree + 1] += denominator * coefficient;
                    }
                    assert!(
                        rational_root_denominator_bound(&polynomial(&coefficients)).is_some(),
                        "known root {numerator}/{denominator} was rejected for {coefficients:?}"
                    );
                }
            }
        }
    }

    /// Convert a degree-80 affine control sequence and check every coefficient above degree
    /// one vanishes.
    #[test]
    fn bernstein_to_power_remains_exact_beyond_u64_binomials() {
        let degree = 80_usize;
        let coefficients = bernstein_to_power_coefficients(
            (0..=degree)
                .map(|index| Real::from(u64::try_from(index).unwrap()))
                .collect(),
        )
        .unwrap();
        let policy = CurveContext::STRICT;

        assert_eq!(coefficients.len(), degree + 1);
        assert_eq!(
            compare_reals(&coefficients[0], &Real::zero(), &policy),
            Some(Ordering::Equal)
        );
        assert_eq!(
            compare_reals(
                &coefficients[1],
                &Real::from(u64::try_from(degree).unwrap()),
                &policy
            ),
            Some(Ordering::Equal)
        );
        assert!(coefficients[2..].iter().all(|coefficient| {
            compare_reals(coefficient, &Real::zero(), &policy) == Some(Ordering::Equal)
        }));
    }
}

#[cfg(test)]
/// Finite-domain isolation with irrational coefficients, repeated roots
/// and contacts near the original interval boundaries.
mod finite_field_bernstein_regression {
    use super::*;

    /// Require a finite isolation decision and report the blocker on failure.
    fn decided<T>(value: Classification<T>) -> T {
        match value {
            Classification::Decided(value) => value,
            Classification::Uncertain(reason) => {
                panic!("exact finite isolation declined: {reason:?}")
            }
        }
    }

    /// Check finite-interval simple selections against the original polynomial and inspect
    /// their Sturm caches.
    #[test]
    fn finite_field_isolation_reuses_original_polynomial_and_simple_root_proof() {
        let integers = [-3, -2, -1, 1, 2, 3];
        let coefficients = integers
            .iter()
            .fold(vec![Real::one()], |coefficients, root| {
                let mut product = vec![Real::zero(); coefficients.len() + 1];
                for (degree, coefficient) in coefficients.iter().enumerate() {
                    product[degree] -= coefficient * Real::from(*root);
                    product[degree + 1] += coefficient;
                }
                product
            });
        let extent = Real::from(10).sqrt().unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for scale in [Real::pi(), -Real::pi()] {
                let defining = decided(
                    BezierParameterPolynomial::try_new_power_basis_with_policy(
                        coefficients.iter().map(|c| c * &scale).collect(),
                        &policy,
                    )
                    .unwrap(),
                );
                let result = decided(
                    isolate_roots_in_interval(
                        defining.coefficients().to_vec(),
                        &(-&extent),
                        &extent,
                        false,
                        BezierRootIsolationTrace2::default(),
                        &policy,
                    )
                    .unwrap(),
                );
                assert_eq!(result.trace().sturm_sequence_builds(), 0);
                assert_eq!(result.roots().len(), integers.len());
                for (root, expected) in result.roots().iter().zip(integers) {
                    let BezierParameter2::Algebraic(root) = root else {
                        panic!("nondyadic roots retain their original polynomial authority");
                    };
                    assert!(root.polynomial() == &defining);
                    assert_eq!(
                        compare_reals(root.interval().start(), &Real::from(expected), &policy),
                        Some(Ordering::Less)
                    );
                    assert_eq!(
                        compare_reals(root.interval().end(), &Real::from(expected), &policy),
                        Some(Ordering::Greater)
                    );
                    assert!(root.data.shared.sturm_sequence.get().is_none());
                }
                assert_eq!(
                    defining
                        .simple_root_classifications(result.roots(), &policy)
                        .unwrap(),
                    vec![Classification::Decided(true); 6]
                );
                for root in result.roots() {
                    let BezierParameter2::Algebraic(root) = root else {
                        unreachable!()
                    };
                    assert!(root.data.shared.sturm_sequence.get().is_none());
                }
                let empty = decided(
                    defining
                        .isolate_interval_roots(&extent, &Real::from(11).sqrt().unwrap(), &policy)
                        .unwrap(),
                );
                assert!(empty.is_empty());
            }
        }
    }

    /// Include repeated roots and closed endpoints under irrational scaling.
    #[test]
    fn finite_field_isolation_keeps_repeated_roots_and_closed_boundaries() {
        let scale = Real::from(3).sqrt().unwrap();
        let alpha = Real::from(2).sqrt().unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            // sqrt(3) * (t² - 2)² has just the two repeated roots ±sqrt(2).
            let defining = decided(
                BezierParameterPolynomial::try_new_power_basis_with_policy(
                    [4, 0, -4, 0, 1].map(|c| Real::from(c) * &scale).to_vec(),
                    &policy,
                )
                .unwrap(),
            );
            for (lower, upper) in [(-&alpha, alpha.clone()), (Real::from(-2), Real::from(2))] {
                let roots = decided(
                    defining
                        .isolate_interval_roots(&lower, &upper, &policy)
                        .unwrap(),
                );
                assert_eq!(roots.len(), 2);
                for (root, expected) in roots.iter().zip([-&alpha, alpha.clone()]) {
                    assert_eq!(
                        root.cmp_by_refinement_with_policy(
                            &BezierParameter2::Exact(expected),
                            &policy
                        )
                        .unwrap(),
                        Classification::Decided(Ordering::Equal)
                    );
                }
                assert_eq!(
                    defining
                        .simple_root_classifications(&roots, &policy)
                        .unwrap(),
                    vec![Classification::Decided(false); 2]
                );
            }
        }
    }

    /// Retain directly represented contacts near a finite interval boundary without
    /// introducing an artificial root.
    #[test]
    fn finite_field_isolation_preserves_represented_contacts_near_domain_boundaries() {
        let gap = r!(1 / 4095);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for contact in [Real::from(-2), Real::zero(), Real::one(), r!(7 / 5)] {
                // pi * (t - contact) * (t² + 1) has one simple real root.
                // The finite chart extends slightly past the contact. Keeping
                // a wide singleton here would introduce an avoidable selected
                // root into all later contact, circle and offset expressions.
                let coefficients = [-&contact, Real::one(), -&contact, Real::one()]
                    .map(|coefficient| coefficient * Real::pi())
                    .to_vec();
                let defining = decided(
                    BezierParameterPolynomial::try_new_power_basis_with_policy(
                        coefficients,
                        &policy,
                    )
                    .unwrap(),
                );
                for (lower, upper) in [
                    (&contact - &gap, &contact + Real::one()),
                    (&contact - Real::one(), &contact + &gap),
                ] {
                    let roots = decided(
                        defining
                            .isolate_interval_roots(&lower, &upper, &policy)
                            .unwrap(),
                    );
                    assert_eq!(roots.len(), 1);
                    let BezierParameter2::Exact(root) = &roots[0] else {
                        panic!("a represented contact must retain its scalar identity");
                    };
                    assert_eq!(
                        compare_reals(root, &contact, &policy),
                        Some(Ordering::Equal)
                    );
                }
            }
        }
    }
}

#[cfg(test)]
/// Compare imports on the entire affine chart with unit-segment admission.
mod finite_interval_import_regression {
    use super::*;

    /// Exercise direct scalar imports on both the restricted and extended parameter domains.
    #[test]
    fn represented_root_imports_admit_exact_values_in_the_requested_domain() {
        let quarter = r!(1 / 4);
        let values = [
            (-Real::one(), false),
            (Real::from(2), false),
            (-Real::from(2).sqrt().unwrap(), false),
            (Real::from(2).sqrt().unwrap(), false),
            (Real::pi() * &quarter, true),
        ];
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (value, in_unit_domain) in &values {
                for form in 0..3 {
                    let mut representation =
                        AlgebraicRootRepresentation::from_exact_value(value).unwrap();
                    if form != 0 {
                        // The solver owns (lower, upper]. Its lower endpoint
                        // is a different root, which the importer must deflate.
                        // Form 1 owns value at the upper endpoint; form 2 owns
                        // the same root strictly inside the deflated interval.
                        let lower = value - Real::one();
                        representation.polynomial_coefficients =
                            vec![&lower * value, -(&lower + value), Real::one()];
                        representation.interval = hypersolve::IsolatedRootInterval {
                            lower,
                            upper: if form == 1 {
                                value.clone()
                            } else {
                                value + &quarter
                            },
                            exact_root: None,
                            distinct_root_count: 1,
                        };
                        representation.validation =
                            hypersolve::validate_algebraic_root_representation(
                                &representation,
                                hypersolve::PredicatePolicy::STRICT,
                            );
                    }
                    assert!(representation.is_valid());
                    let generic = BezierParameter2::from_algebraic_root_representation_unbounded(
                        &representation,
                        &policy,
                    )
                    .unwrap();
                    let Classification::Decided(BezierParameter2::Exact(actual)) = generic else {
                        panic!("an explicitly represented root retains its exact scalar");
                    };
                    assert_eq!(
                        compare_reals(&actual, value, &CurveContext::STRICT),
                        Some(std::cmp::Ordering::Equal)
                    );
                    let native = BezierParameter2::from_algebraic_root_representation(
                        &representation,
                        &policy,
                    );
                    if *in_unit_domain {
                        let Ok(Classification::Decided(BezierParameter2::Exact(actual))) = native
                        else {
                            panic!("the native chart admits the selected interior value");
                        };
                        assert_eq!(
                            compare_reals(&actual, value, &CurveContext::STRICT),
                            Some(std::cmp::Ordering::Equal)
                        );
                    } else {
                        assert!(matches!(native, Err(CurveError::InvalidBezierParameter)));
                    }
                }
            }
        }
    }

    /// Reject exterior solver intervals on the unit chart even after successful general
    /// interval construction.
    #[test]
    fn unit_import_keeps_its_domain_after_generic_interval_construction() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (lower, upper) in [(-2, -1), (1, 2)] {
                let mut representation = AlgebraicRootRepresentation {
                    constraint_index: 0,
                    symbol: hypersolve::SymbolId(0),
                    interval_index: 0,
                    polynomial_coefficients: vec![Real::from(-2), Real::zero(), Real::one()],
                    interval: hypersolve::IsolatedRootInterval {
                        lower: Real::from(lower),
                        upper: Real::from(upper),
                        exact_root: None,
                        distinct_root_count: 1,
                    },
                    validation: hypersolve::AlgebraicRootValidationReport {
                        status: hypersolve::AlgebraicRootValidationStatus::Valid,
                        message: None,
                    },
                };
                representation.validation = hypersolve::validate_algebraic_root_representation(
                    &representation,
                    hypersolve::PredicatePolicy::STRICT,
                );
                assert!(representation.is_valid());
                assert!(matches!(
                    BezierParameter2::from_algebraic_root_representation(&representation, &policy),
                    Err(CurveError::InvalidBezierParameter)
                ));
                assert!(matches!(
                    BezierParameter2::from_algebraic_root_representation_unbounded(
                        &representation,
                        &policy
                    ),
                    Ok(Classification::Decided(BezierParameter2::Algebraic(_)))
                ));
            }
        }
    }
}

#[cfg(test)]
/// Check the integer sign filter against direct rational basis conversion
/// and interval Horner bounds on the same parameter bracket.
mod rational_bernstein_sign_regression {
    use super::*;

    /// Form an exact signed endpoint or coefficient with a nonzero denominator.
    fn fraction(numerator: i64, denominator: i64) -> Real {
        (Real::from(numerator) / Real::from(denominator)).unwrap()
    }

    /// The Bernstein decision through the exact rational basis change.
    fn reference(coefficients: &[Real], lower: &Real, upper: &Real) -> Option<RealSign> {
        univariate_unit_interval_strict_bernstein_sign(
            &polynomial_restrict_to_interval(coefficients, lower, upper).unwrap(),
            &CurveContext::STRICT,
        )
        .unwrap()
    }

    /// Interval Horner in exact `Real` arithmetic.
    fn horner_reference(coefficients: &[Real], lower: &Real, upper: &Real) -> Option<RealSign> {
        let (leading, rest) = coefficients.split_last()?;
        let (mut low, mut high) = (leading.clone(), leading.clone());
        let strict = |left: &Real, right: &Real| {
            compare_reals(left, right, &CurveContext::STRICT).expect("exact rationals")
        };
        for coefficient in rest.iter().rev() {
            let products = [&low * lower, &low * upper, &high * lower, &high * upper];
            let mut minimum = products[0].clone();
            let mut maximum = products[0].clone();
            for product in &products[1..] {
                if strict(product, &minimum) == Ordering::Less {
                    minimum = product.clone();
                }
                if strict(product, &maximum) == Ordering::Greater {
                    maximum = product.clone();
                }
            }
            low = minimum + coefficient;
            high = maximum + coefficient;
        }
        if strict(&low, &Real::zero()) == Ordering::Greater {
            Some(RealSign::Positive)
        } else if strict(&high, &Real::zero()) == Ordering::Less {
            Some(RealSign::Negative)
        } else {
            None
        }
    }

    /// Compare the integer sign filter with rational basis conversion over varied brackets
    /// and check nonrational fallback.
    #[test]
    fn integer_bernstein_sign_decides_as_the_rational_basis_change() {
        // Small rational polynomials, including zero and vanishing leading
        // coefficients, on wide, narrow, negative and root-containing
        // brackets with unrelated denominators.
        let brackets = [
            (fraction(-3, 2), fraction(5, 3)),
            (fraction(0, 1), fraction(1, 1)),
            (fraction(1, 3), fraction(1, 2)),
            (fraction(-7, 5), fraction(-1, 7)),
            (fraction(63, 64), fraction(127, 128)),
            (
                fraction(1_000_001, 1_000_000),
                fraction(1_000_003, 1_000_000),
            ),
        ];
        let mut decided = [0_usize; 2];
        let mut horner_decided = [0_usize; 2];
        for degree in 0..=7_i64 {
            for salt in 0..24_i64 {
                let coefficients: Vec<_> = (0..=degree)
                    .map(|index| {
                        let numerator = ((index * 7 + salt * 5 + 3) % 13) - 6;
                        if (index + salt) % 5 == 0 {
                            Real::zero()
                        } else {
                            fraction(numerator, (index + salt) % 4 + 1)
                        }
                    })
                    .collect();
                for (lower, upper) in &brackets {
                    let expected = reference(&coefficients, lower, upper);
                    let actual =
                        rational_interval_strict_bernstein_sign(&coefficients, lower, upper)
                            .expect("rational inputs take the integer route");
                    assert_eq!(actual, expected, "{coefficients:?} on [{lower}, {upper}]");
                    decided[usize::from(actual.is_some())] += 1;
                    let horner = rational_horner_interval_strict_sign(&coefficients, lower, upper);
                    assert_eq!(
                        horner,
                        horner_reference(&coefficients, lower, upper),
                        "Horner {coefficients:?} on [{lower}, {upper}]"
                    );
                    horner_decided[usize::from(horner.is_some())] += 1;
                }
            }
        }
        // Both outcomes are exercised.
        assert!(decided[0] > 0 && decided[1] > 0, "{decided:?}");
        assert!(
            horner_decided[0] > 0 && horner_decided[1] > 0,
            "{horner_decided:?}"
        );
        // (x - 1/3)^2 + 2^-200 is positive near 1/3, but only a narrow bracket
        // separates it; the zero polynomial never has a strict sign.
        let tiny = Real::from(2_i8).powi_i64(-200).unwrap();
        let near_square = [&fraction(1, 9) + &tiny, fraction(-2, 3), Real::one()];
        for (lower, upper) in [
            (fraction(0, 1), fraction(1, 1)),
            (fraction(1, 3) - &tiny, fraction(1, 3) + &tiny),
        ] {
            assert_eq!(
                rational_interval_strict_bernstein_sign(&near_square, &lower, &upper),
                Some(reference(&near_square, &lower, &upper)),
            );
        }
        assert_eq!(
            rational_interval_strict_bernstein_sign(&near_square, &fraction(1, 3), &fraction(1, 3)),
            Some(Some(RealSign::Positive)),
        );
        assert_eq!(
            rational_interval_strict_bernstein_sign(
                &[Real::zero(), Real::zero()],
                &fraction(0, 1),
                &fraction(1, 1)
            ),
            Some(None),
        );
        // Nonrational inputs decline to the exact basis change.
        let root = Real::from(2_i8).sqrt().unwrap();
        assert_eq!(
            rational_interval_strict_bernstein_sign(
                &[root.clone(), Real::one()],
                &fraction(0, 1),
                &fraction(1, 1)
            ),
            None,
        );
        assert_eq!(
            rational_interval_strict_bernstein_sign(
                &[Real::one(), Real::one()],
                &fraction(0, 1),
                &root
            ),
            None,
        );
    }
}

/// Resource refusals during root ordering and basis conversion must survive
/// even when every coefficient has a cheap rational representation.
#[cfg(test)]
mod storage_tests {
    use super::*;
    use crate::UncertaintyReason::{BudgetExhausted, StorageUnavailable};
    use crate::test_support::{after_denial, decided_ok, terminally_unresolved_zero};

    /// No roots is a complete result and still needs a live operation.
    #[test]
    fn refused_empty_list() {
        let query = || {
            ordered_root_isolation_result(
                vec![],
                BezierRootIsolationTrace2::default(),
                &CurveContext::STRICT,
            )
        };
        after_denial(|| {
            assert!(matches!(
                query(),
                Ok(Classification::Uncertain(BudgetExhausted))
            ))
        });
        assert!(decided_ok(query()).roots.is_empty());
    }

    /// Distinct representations with unresolved order cannot be labelled invalid topology.
    #[test]
    fn unresolved_roots() {
        let roots = vec![
            BezierParameter2::Exact(terminally_unresolved_zero()),
            BezierParameter2::Exact(r!(0)),
        ];
        let result = ordered_root_isolation_result(
            roots,
            BezierRootIsolationTrace2::default(),
            &CurveContext::STRICT,
        );
        assert!(
            matches!(
                result,
                Ok(Classification::Uncertain(UncertaintyReason::Ordering))
            ),
            "{result:?}"
        );
    }

    /// A refused affine row blocks the entire enclosure. For 1 + 2t + 3t²
    /// on [1, 0], the reversed Bernstein controls are 6, 2 and 1.
    #[test]
    fn bernstein_enclosure_storage_and_retry() {
        let source = [r!(1), r!(2), r!(3)];
        let bounds = || coefficients_value_interval_on_real_interval(&source, &r!(1), &r!(0), -64);
        assert_eq!(
            crate::bezier_offset::refuse_matching_row::<Real, _>(3, 0, bounds),
            Err(CurveError::StorageUnavailable)
        );
        assert_eq!(bounds().unwrap().unwrap().map(Real::new), [r!(1), r!(6)]);
        let point = BezierParameter2::Exact(r!(1));
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let run = || deep_exact_coefficients_sign_at_parameter(&source, &point, &policy);
            assert_eq!(
                crate::storage::refuse_workspace_for::<Real, _>(1, run),
                Ok(Classification::Uncertain(StorageUnavailable))
            );
            assert_eq!(run(), Ok(Classification::Decided(Some(RealSign::Positive))));
        }
    }

    /// Exercise all three closed forms, then refuse the output, denominator,
    /// reference, weighted term, Pascal and partial-sum rows for degree eight.
    /// The reference controls use bᵢ = Σ (k + 1) C(i,k) / C(8,k).
    #[test]
    fn bernstein_basis_storage_and_retry() {
        use crate::storage::{refuse_workspace_for, with_refused_workspace};
        let source: Vec<_> = (1..=9).map(Real::from).collect();
        let refused = Err(CurveError::UncertainFiniteCurveProjection {
            reason: StorageUnavailable,
        });
        for (degree, expected) in [vec![r!(1)], vec![r!(1), r!(3)], vec![r!(1), r!(2), r!(6)]]
            .into_iter()
            .enumerate()
        {
            let run = || power_to_bernstein_coefficients(&source[..=degree], degree);
            assert_eq!(refuse_workspace_for::<Real, _>(degree + 1, run), refused);
            assert_eq!(run().unwrap(), expected);
        }
        let run = || power_to_bernstein_coefficients(&source, 8);
        for skip in 0..5 {
            assert_eq!(with_refused_workspace(9, skip, run), refused);
        }
        assert_eq!(refuse_workspace_for::<HyperRational, _>(3, run), refused);
        let expected = vec![
            r!(1),
            r!(5 / 4),
            r!(45 / 28),
            r!(15 / 7),
            r!(3),
            r!(9 / 2),
            r!(15 / 2),
            r!(15),
            r!(45),
        ];
        assert_eq!(run().unwrap(), expected);
        #[cfg(feature = "dispatch-trace")]
        {
            use hyperreal::dispatch_trace;
            dispatch_trace::reset();
            let controls = dispatch_trace::with_recording(run).unwrap();
            let trace = dispatch_trace::take_trace();
            assert_eq!(controls, expected);
            assert_eq!(trace.path_count("real", "div", "same-class"), 45);
        }
    }

    /// The requested control count may exceed usize before the first row exists.
    #[test]
    fn bernstein_order() {
        for degree in [usize::MAX, usize::MAX - 1] {
            assert_eq!(
                power_to_bernstein_coefficients(&[r!(2)], degree),
                Err(CurveError::UncertainFiniteCurveProjection {
                    reason: StorageUnavailable
                })
            );
        }
        assert_eq!(
            power_to_bernstein_coefficients(&[r!(2), r!(4)], 3).unwrap(),
            vec![r!(2), r!(10 / 3), r!(14 / 3), r!(6)]
        );
        assert_eq!(
            power_to_bernstein_coefficients(&[r!(1), r!(2)], 0),
            Err(CurveError::InvalidDegreeElevation)
        );
    }

    /// Reject unaddressable matrix dimensions before initializing any basis row.
    #[test]
    fn basis_order() {
        for degree in [usize::MAX, usize::MAX - 1] {
            assert_eq!(
                power_to_rational_bernstein_basis(degree),
                Err(CurveError::UncertainFiniteCurveProjection {
                    reason: StorageUnavailable
                })
            );
        }
        let rows = power_to_rational_bernstein_basis(2).unwrap();
        assert_eq!(
            rational_bernstein_basis_value(&[r!(1), r!(4), r!(7)], &rows[1]),
            r!(3)
        );
    }
}
