//! Rational-function images of represented algebraic roots.
//!
//! This module constructs exact evidence for `beta = p(alpha) / q(alpha)`,
//! where `alpha` is a represented real algebraic root and `p`, `q` are exact
//! polynomials. An explicit point witness can be evaluated directly. Constant
//! and linear-fractional maps can also use general exact [`Real`] coefficients
//! on interval selections. Nonlinear elimination requires rational storage.
//! A successful image carries a [`crate::AlgebraicRootRepresentation`].
//!
//! After proving that the authored denominator does not vanish at the selected
//! root, the nonlinear path can reduce the map modulo the defining source
//! relation and eliminate the source coordinate with
//! `Res_x(P(x), p(x) - y*q(x))`.  This is the rational analogue of the
//! polynomial-image construction. The reduced map agrees with the original at
//! the selected source. Endpoint transport additionally requires a continuous
//! monotone branch across the interval. If the reduced quotient cannot supply
//! an enclosure, the selector can enclose the original branch and refine the
//! source. A further construction path builds the numerator and denominator
//! polynomial images and divides them with the bounded arithmetic package.

use std::cmp::Ordering;
use std::sync::OnceLock;

use hyperlimit::{PredicatePolicy, compare_reals};

use crate::RealInterval;

use crate::algebraic::sort_reals_with_policy;
use hyperreal::{Rational, Real};

use crate::algebraic::{
    AlgebraicPolynomialValueInterval, AlgebraicRootArithmeticOp, AlgebraicRootArithmeticReport,
    AlgebraicRootArithmeticStatus, AlgebraicRootPolynomialEvaluationReport,
    AlgebraicRootRationalEvaluationReport, AlgebraicRootRationalEvaluationStatus,
    AlgebraicRootRepresentation, AlgebraicRootValidationReport, AlgebraicRootValidationStatus,
    arithmetic_algebraic_root_representations, canonical_linear_value_representation,
    evaluate_rational_expression_at_algebraic_root,
    evaluate_rational_expression_with_denominator_evaluation,
    validate_algebraic_root_representation,
};
use crate::algebraic_mobius::{
    AlgebraicRootMobiusTransformStatus, transform_algebraic_root_mobius,
};
use crate::algebraic_polynomial_image::{
    AlgebraicRootPolynomialImageReport, AlgebraicRootPolynomialImageStatus,
    transform_algebraic_root_polynomial_image,
};
use crate::integer_interpolation::{
    interpolate_integer_samples_up_to_scale, primitive_gcd_rows, reserved_row, sturm_primitive_row,
};
use crate::interval::rational_interval_product;
use crate::represented_root::copy_represented_root;
use crate::resultant::{quotient_ring_resultant_polynomial, resultant_univariate_polynomials};
use crate::root_isolation::{
    AlgebraicImageEnclosure, IsolatedRootInterval, IsolatedRootRefinementStatus,
    RootIsolationConfig, SturmError, certify_algebraic_image_interval, copy_row, derivative_row,
    divide_for_proof, polynomial_vanishes_at_owned_root,
    refine_isolated_univariate_polynomial_interval, square_free_part,
};

/// Maximum combined degree admitted by the direct nonlinear rational-image elimination.
const MAX_RATIONAL_IMAGE_SYLVESTER_DIMENSION: usize = 16;

/// Status for constructing a rational-function image of a represented root.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum AlgebraicRootRationalImageStatus {
    /// The rational image was represented exactly.
    Transformed,
    /// Evaluation certified that the image is disjoint from a requested
    /// closed target interval, so no representation was constructed.
    ImageIntervalDisjoint,
    /// The lower endpoint of the requested closed target exceeds its upper endpoint.
    InvalidTargetInterval,
    /// The input represented root failed structural validation.
    InvalidEvidence,
    /// The numerator polynomial is empty or unsupported.
    InvalidNumeratorPolynomial,
    /// The denominator polynomial is empty or unsupported.
    InvalidDenominatorPolynomial,
    /// The authored denominator is exactly zero at the selected root.
    CertifiedZeroDenominator,
    /// Bounded exact refinement could not separate the denominator from zero
    /// on a source isolating interval.
    DenominatorMayContainZero,
    /// The numerator value could not be represented by the bounded polynomial
    /// image package.
    NumeratorImageFailed,
    /// The denominator value could not be represented by the bounded
    /// polynomial image package.
    DenominatorImageFailed,
    /// The quotient image could not be represented by the bounded arithmetic
    /// package.
    QuotientConstructionFailed,
    /// The transformed evidence failed structural validation.
    InvalidTransformedEvidence,
    /// Exact comparison or scalar arithmetic did not decide.
    Undecided,
    /// The enclosing operation declined required promotion or refinement work.
    BudgetExhausted,
    /// A required component image encountered exact scalar data outside its
    /// rational-storage domain. Its nested report identifies the component.
    UnsupportedScalarRepresentation,
    /// Storage for the domain, map, image, quotient matrix or report
    /// could not be reserved. A refused norm cannot trigger interpolation.
    /// A refused selection cannot trigger quotient fallback.
    StorageUnavailable,
}

/// Report for `beta = p(alpha) / q(alpha)`.
///
/// Only [`AlgebraicRootRationalImageStatus::Transformed`] authorizes use
/// of the selected root. A direct proof can leave all three component
/// reports absent. Conversely a failed final copy or an interrupted work
/// scope can leave successful component reports without a usable image.
/// Equality compares the stored evidence, including the authored rows and
/// diagnostic. Compare successful roots with
/// [`crate::compare_algebraic_root_representations`] to ask about value equality.
#[derive(Clone, Debug, PartialEq)]
pub struct AlgebraicRootRationalImageReport {
    /// Final rational-image construction status.
    pub status: AlgebraicRootRationalImageStatus,
    /// Exact numerator coefficients in ascending powers of `alpha`.
    /// Both map rows are empty if either report copy was refused.
    pub numerator_coefficients: Vec<Real>,
    /// Exact denominator coefficients in ascending powers of `alpha`.
    /// Check the status before interpreting an empty denominator.
    pub denominator_coefficients: Vec<Real>,
    /// Domain-checking evidence for the rational expression, possibly over an
    /// exactly refined source interval.
    pub evaluation: AlgebraicRootRationalEvaluationReport,
    /// Numerator construction evidence, including its failure status if it stopped the quotient.
    pub numerator_image: Option<AlgebraicRootPolynomialImageReport>,
    /// Denominator construction evidence when this component was attempted.
    pub denominator_image: Option<AlgebraicRootPolynomialImageReport>,
    /// Exact quotient construction report when construction reached it.
    pub quotient: Option<AlgebraicRootArithmeticReport>,
    /// Resulting represented root when construction succeeds or failed
    /// validation has useful evidence to inspect.
    pub representation: Option<AlgebraicRootRepresentation>,
    /// Compact diagnostic reason.
    pub message: Option<String>,
}

/// Evidence shared by several numerators evaluated on the same selected source and authored denominator.
struct RationalImageBatchContext<'a> {
    /// Selection shared by all component maps.
    root: &'a AlgebraicRootRepresentation,
    /// Original denominator whose zeros constrain every component.
    denominator_coefficients: &'a [Real],
    /// Denominator value or enclosure computed once on the original selection.
    denominator_evaluation: AlgebraicRootPolynomialEvaluationReport,
    /// Reuse the denominator check after a completed attempt. A refused
    /// proof row leaves this slot empty so a later numerator can retry.
    strengthened_domain: Option<RationalImageDomainEvidence>,
    /// Lazy primitive source coefficients for direct elimination.
    source_polynomial: OnceLock<Vec<Real>>,
    /// Certified predicate stages used for evaluation and selection.
    policy: PredicatePolicy,
}

#[derive(Clone, Copy, Default)]
/// Optional borrowed caches for map algebra that can be reused independently of the selected interval.
struct RationalImageRetention<'a> {
    /// Optional cache of coefficient normalization and reduction.
    direct_map: Option<&'a OnceLock<DirectRationalMap>>,
    /// Optional cache of the prepared source coefficients.
    source_polynomial: Option<&'a OnceLock<Vec<Real>>>,
    /// Optional cache of the image eliminant before selecting a real root.
    resultant_polynomial: Option<&'a OnceLock<Vec<Real>>>,
}

/// Outcome of checking the original denominator more closely on the selected source root.
enum RationalImageDomainEvidence {
    /// Keep the existing denominator evaluation.
    Unchanged,
    /// The denominator vanishes at the selected source value.
    CertifiedPole,
    /// A narrower source bracket yielded usable denominator evidence.
    Refined(
        /// Replacement selection and its matching evaluation.
        Box<[RefinedRationalImageDomain; 1]>,
    ),
}

/// A narrowed selection paired with the denominator evaluation on those same bounds.
struct RefinedRationalImageDomain {
    /// Refined interval selecting the same source root.
    root: AlgebraicRootRepresentation,
    /// Replacement denominator report evaluated on the refined bounds.
    denominator_evaluation: AlgebraicRootPolynomialEvaluationReport,
}

/// Reduced map algebra used only after checking the domain of the authored denominator.
struct DirectRationalMap {
    /// Normalized numerator in increasing power order.
    numerator: Vec<Real>,
    /// Normalized denominator on the admitted source domain.
    denominator: Vec<Real>,
    /// Proved constant quotient when the coefficient vectors are proportional.
    constant_value: Option<Real>,
    /// Lazy numerator and denominator reduced modulo the defining source polynomial.
    source_reduced_map: OnceLock<Box<[DirectRationalMap; 1]>>,
    /// Shared coefficients of p′q−pq′ for derivative bounds.
    derivative_numerator: OnceLock<Vec<Real>>,
    /// Numerator and denominator scaled together to integer coefficients.
    cleared_coefficients: OnceLock<(Vec<Real>, Vec<Real>)>,
}

/// Reserve a single owner before publishing a refined domain or a
/// source reduction. The fixed length makes the move out infallible.
/// A failed reservation drops the stage and leaves the cache vacant.
fn boxed_stage<T>(stage: T) -> Result<Box<[T; 1]>, SturmError> {
    let row = crate::integer_interpolation::array_row([stage])?;
    Ok(row
        .into_boxed_slice()
        .try_into()
        .unwrap_or_else(|_| unreachable!("one stage")))
}

/// Publish a completed stage only. Callers racing on a cold slot can
/// compute concurrently. They share the first successful publication,
/// and a caller whose own computation failed still reports that error.
fn retained_stage<T, E>(slot: &OnceLock<T>, build: impl FnOnce() -> Result<T, E>) -> Result<&T, E> {
    if let Some(value) = slot.get() {
        return Ok(value);
    }
    let value = build()?;
    Ok(slot.get_or_init(|| value))
}

impl DirectRationalMap {
    /// Retain p′q−pq′ for monotonicity checks on pole-free intervals.
    /// A failed product leaves the slot available for a later retry.
    fn derivative_numerator(&self, policy: PredicatePolicy) -> Result<&[Real], SturmError> {
        retained_stage(&self.derivative_numerator, || {
            rational_derivative_numerator(&self.numerator, &self.denominator, policy)
        })
        .map(Vec::as_slice)
    }
}

impl<'a> RationalImageBatchContext<'a> {
    /// Evaluate the common denominator once before visiting component numerators.
    fn new(
        root: &'a AlgebraicRootRepresentation,
        denominator_coefficients: &'a [Real],
        policy: PredicatePolicy,
    ) -> Self {
        let policy = policy.certified_only();
        Self {
            root,
            denominator_coefficients,
            denominator_evaluation: crate::algebraic::evaluate_polynomial_at_algebraic_root(
                root,
                denominator_coefficients,
                policy,
            ),
            strengthened_domain: None,
            source_polynomial: OnceLock::new(),
            policy,
        }
    }

    /// Evaluate one component on the shared domain, reusing a refined denominator proof when available.
    fn transform(&mut self, numerator_coefficients: &[Real]) -> AlgebraicRootRationalImageReport {
        let mut root = self.root;
        let mut evaluation = evaluate_rational_expression_with_denominator_evaluation(
            self.root,
            numerator_coefficients,
            self.denominator_evaluation.clone(),
            self.policy,
        );
        if evaluation.status == AlgebraicRootRationalEvaluationStatus::DenominatorMayContainZero {
            let evidence = match &mut self.strengthened_domain {
                Some(evidence) => evidence,
                slot @ None => match strengthen_rational_image_denominator(
                    self.root,
                    self.denominator_coefficients,
                    self.policy,
                    &self.denominator_evaluation,
                ) {
                    Ok(evidence) => slot.insert(evidence),
                    Err(status) => {
                        return rational_image_report(
                            status,
                            numerator_coefficients,
                            self.denominator_coefficients,
                            evaluation,
                            RationalImageArtifacts::default(),
                            None,
                        );
                    }
                },
            };
            match evidence {
                RationalImageDomainEvidence::Unchanged => {}
                RationalImageDomainEvidence::CertifiedPole => {
                    mark_rational_image_evaluation_as_certified_pole(&mut evaluation);
                }
                RationalImageDomainEvidence::Refined(refined) => {
                    let refined = &refined[0];
                    root = &refined.root;
                    evaluation = evaluate_rational_expression_with_denominator_evaluation(
                        &refined.root,
                        numerator_coefficients,
                        refined.denominator_evaluation.clone(),
                        self.policy,
                    );
                }
            }
        }
        transform_algebraic_root_rational_image_with_domain_evaluation(
            root,
            numerator_coefficients,
            self.denominator_coefficients,
            None,
            self.policy,
            evaluation,
            RationalImageRetention {
                source_polynomial: Some(&self.source_polynomial),
                ..RationalImageRetention::default()
            },
        )
    }
}

/// Transform several rational expressions with one shared denominator.
///
/// The batch evaluates the original denominator once. It can reuse a
/// selected-root pole proof, a narrower source interval and a prepared
/// source polynomial. Each numerator still needs its own image selection.
/// Reports follow input order. With sufficient work each agrees with the
/// corresponding [singleton construction](transform_algebraic_root_rational_image).
/// A work budget covers the entire batch. Later components can encounter a
/// limit reached after an earlier component succeeded. An empty batch performs
/// no evaluation. A refused denominator-refinement row affects that component
/// only. It leaves the shared denominator proof open for a later retry.
pub fn transform_algebraic_root_rational_images<const N: usize>(
    root: &AlgebraicRootRepresentation,
    numerator_coefficients: [&[Real]; N],
    denominator_coefficients: &[Real],
    policy: PredicatePolicy,
) -> [AlgebraicRootRationalImageReport; N] {
    if N == 0 {
        return numerator_coefficients.map(|_| unreachable!("an empty batch has no numerator"));
    }
    let mut context = RationalImageBatchContext::new(root, denominator_coefficients, policy);
    numerator_coefficients.map(|numerator| context.transform(numerator))
}

/// Reusable rational map for several roots of one source polynomial.
///
/// The exact resultant polynomial of a rational map depends on the source
/// polynomial and map coefficients, but not on which real root interval is
/// selected. This carrier retains source-modulo map reduction and any remaining
/// elimination lazily while every
/// [`Self::transform`] call still evaluates the denominator, constructs a
/// one-root image interval (refining stationary maps when necessary), and
/// validates the represented root independently.
///
/// An explicit [`crate::work_budget`] scope may reuse an existing eliminant,
/// but does not populate the elimination cache. Resource exhaustion therefore
/// cannot become a retained negative result that prevents a later retry.
/// Each map owns one slot each for its normalized map, primitive source
/// and eliminant. A normalized map can retain one reduction modulo the
/// source. Each form can retain its derivative numerator and one pair of
/// jointly scaled rows. Only completed stages are published. Concurrent
/// calls can duplicate cold work and share the first completed value.
/// These counts do not limit coefficient bytes. There is no eviction.
/// Dropping the map releases its slots. Construct a new map to reset them.
///
/// A refused copy, isolation or point-promotion row leaves a completed
/// eliminant reusable. The eliminant alone never proves which image to select.
pub struct AlgebraicRootRationalMap {
    /// Defining coefficients used to match a root to this map’s elimination cache.
    source_polynomial_coefficients: Vec<Real>,
    /// Authored numerator retained for evaluation and diagnostics.
    numerator_coefficients: Vec<Real>,
    /// Authored denominator retained for every pole check.
    denominator_coefficients: Vec<Real>,
    /// Lazy algebraic reduction shared across matched roots.
    direct_map: OnceLock<DirectRationalMap>,
    /// Primitive coefficients for matching source equations.
    source_polynomial: OnceLock<Vec<Real>>,
    /// Eliminant shared across matched roots before interval selection.
    resultant_polynomial: OnceLock<Vec<Real>>,
    /// Certified policy stages retained at map creation.
    policy: PredicatePolicy,
}

impl AlgebraicRootRationalMap {
    /// Take ownership of three ascending power rows without allocating or
    /// changing any coefficient, including trailing zeros and common factors.
    /// The source row identifies the equation whose roots can share elimination
    /// work. The numerator and denominator define the map on every input.
    ///
    /// Preparation keeps only the certified stages of the requested policy.
    /// It does not validate a root, prove a nonzero denominator or guarantee
    /// that elimination will succeed. Inspect the report from [`Self::transform`].
    /// For one selected root, [`transform_algebraic_root_rational_image`]
    /// accepts borrowed rows without building a cache.
    pub fn new(
        source_polynomial_coefficients: Vec<Real>,
        numerator_coefficients: Vec<Real>,
        denominator_coefficients: Vec<Real>,
        policy: PredicatePolicy,
    ) -> Self {
        Self {
            source_polynomial_coefficients,
            numerator_coefficients,
            denominator_coefficients,
            direct_map: OnceLock::new(),
            source_polynomial: OnceLock::new(),
            resultant_polynomial: OnceLock::new(),
            policy: policy.certified_only(),
        }
    }

    /// Borrow the original ascending equation used for cache matching.
    /// Matching coefficients alone do not identify a selected root.
    pub fn source_polynomial_coefficients(&self) -> &[Real] {
        &self.source_polynomial_coefficients
    }

    /// Borrow the ascending numerator before cancellation or reduction
    /// modulo the source equation.
    pub fn numerator_coefficients(&self) -> &[Real] {
        &self.numerator_coefficients
    }

    /// Borrow the ascending denominator that must be nonzero at the selected
    /// root, including factors also present in the numerator.
    pub fn denominator_coefficients(&self) -> &[Real] {
        &self.denominator_coefficients
    }

    /// Construct exact image evidence for one represented source root.
    /// A different defining row bypasses this cache and uses that root's
    /// own equation. Each call checks the original denominator again.
    pub fn transform(
        &self,
        root: &AlgebraicRootRepresentation,
    ) -> AlgebraicRootRationalImageReport {
        self.transform_with_target(root, None)
    }

    /// Skips construction when the certified image enclosure misses the closed target.
    /// A successful image can still lie outside the target when its enclosure overlaps it.
    pub fn transform_in_interval(
        &self,
        root: &AlgebraicRootRepresentation,
        target: &AlgebraicPolynomialValueInterval,
    ) -> AlgebraicRootRationalImageReport {
        self.transform_with_target(root, Some(target))
    }

    /// Apply the prepared map to one selected source. A different defining equation requires fresh elimination data.
    fn transform_with_target(
        &self,
        root: &AlgebraicRootRepresentation,
        target: Option<&AlgebraicPolynomialValueInterval>,
    ) -> AlgebraicRootRationalImageReport {
        if root.polynomial_coefficients != self.source_polynomial_coefficients {
            return transform_algebraic_root_rational_image_with_target(
                root,
                &self.numerator_coefficients,
                &self.denominator_coefficients,
                target,
                self.policy,
            );
        }
        let evaluation = evaluate_rational_expression_at_algebraic_root(
            root,
            &self.numerator_coefficients,
            &self.denominator_coefficients,
            self.policy,
        );
        transform_algebraic_root_rational_image_with_evaluation(
            root,
            &self.numerator_coefficients,
            &self.denominator_coefficients,
            target,
            self.policy,
            evaluation,
            RationalImageRetention {
                direct_map: Some(&self.direct_map),
                source_polynomial: Some(&self.source_polynomial),
                resultant_polynomial: Some(&self.resultant_polynomial),
            },
        )
    }
}

/// Construct exact algebraic evidence for `p(alpha) / q(alpha)`.
///
/// Supply nonempty rows in ascending power order and a root whose isolation
/// has already been proved. Both policies replay local source evidence using
/// certified decisions and rely on the upstream unit count. The constructor
/// proves the authored denominator nonzero at the selected root before
/// cancellation or source-modulo reduction. For rational source and
/// denominator coefficients, a coarse enclosure containing zero can be
/// strengthened by a polynomial GCD test at the selected root and bounded
/// source refinement. A proved pole gives
/// [`AlgebraicRootRationalImageStatus::CertifiedZeroDenominator`].
///
/// An explicit point witness permits direct evaluation with exact [`Real`]
/// coefficients at any finite degree when the division is certified. On an
/// interval selection, constant and Möbius maps can also use general exact
/// coefficients. Direct nonlinear elimination requires stored rational
/// coefficients and a combined degree of at most sixteen after map reduction.
/// Selection checks the branch over the isolator, including pole separation
/// for a reduced denominator and endpoint ownership for decreasing maps.
///
/// Denominator exclusion and nonlinear image selection each start with
/// eight batches of up to eight bisections. For stored rational source
/// data, later batches double the cumulative depth. Image selection
/// needs a finite enclosure and a decisive root count to continue that
/// far. Use [a work scope](crate::work_budget::with_budget) to limit
/// bisections and promotions. Neither limit bounds coefficient growth,
/// scalar allocations or elapsed time. A fresh nonlinear eliminant
/// charges one promotion.
/// If the direct proof is inconclusive, the constructor may build two
/// [polynomial images](transform_algebraic_root_polynomial_image) and
/// divide them using [represented arithmetic](arithmetic_algebraic_root_representations).
/// These attempts share the enclosing work budget. Component images
/// have their own degree and refinement limits.
///
/// Failure to reserve a refined domain, a cached reduction or a row
/// for a derivative, image count, refinement or point promotion reports
/// [`AlgebraicRootRationalImageStatus::StorageUnavailable`]
/// without switching to a quotient of component images. Preparing the
/// map and constructing a determinant have separate allocation costs.
pub fn transform_algebraic_root_rational_image(
    root: &AlgebraicRootRepresentation,
    numerator_coefficients: &[Real],
    denominator_coefficients: &[Real],
    policy: PredicatePolicy,
) -> AlgebraicRootRationalImageReport {
    transform_algebraic_root_rational_image_with_target(
        root,
        numerator_coefficients,
        denominator_coefficients,
        None,
        policy,
    )
}

/// Construct exact algebraic evidence for `p(alpha) / q(alpha)` only when its
/// evaluation may intersect a closed target interval.
///
/// A conservative rational evaluation enclosure is formed before elimination.
/// When that enclosure is provably disjoint from `target`, the report returns
/// [`AlgebraicRootRationalImageStatus::ImageIntervalDisjoint`] without building
/// a resultant. Inconclusive or boundary-touching enclosures continue through
/// the ordinary exact construction. A successful image can lie outside the
/// target when the preliminary bounds overlap it.
pub fn transform_algebraic_root_rational_image_in_interval(
    root: &AlgebraicRootRepresentation,
    numerator_coefficients: &[Real],
    denominator_coefficients: &[Real],
    target: &AlgebraicPolynomialValueInterval,
    policy: PredicatePolicy,
) -> AlgebraicRootRationalImageReport {
    transform_algebraic_root_rational_image_with_target(
        root,
        numerator_coefficients,
        denominator_coefficients,
        Some(target),
        policy,
    )
}

/// Evaluate the original quotient and construct its selected image, optionally pruning against closed bounds.
fn transform_algebraic_root_rational_image_with_target(
    root: &AlgebraicRootRepresentation,
    numerator_coefficients: &[Real],
    denominator_coefficients: &[Real],
    target: Option<&AlgebraicPolynomialValueInterval>,
    policy: PredicatePolicy,
) -> AlgebraicRootRationalImageReport {
    let policy = policy.certified_only();
    let evaluation = evaluate_rational_expression_at_algebraic_root(
        root,
        numerator_coefficients,
        denominator_coefficients,
        policy,
    );
    transform_algebraic_root_rational_image_with_evaluation(
        root,
        numerator_coefficients,
        denominator_coefficients,
        target,
        policy,
        evaluation,
        RationalImageRetention::default(),
    )
}

/// Check the requested target order and strengthen the denominator proof before using the retained map.
fn transform_algebraic_root_rational_image_with_evaluation(
    root: &AlgebraicRootRepresentation,
    numerator_coefficients: &[Real],
    denominator_coefficients: &[Real],
    target: Option<&AlgebraicPolynomialValueInterval>,
    policy: PredicatePolicy,
    mut evaluation: AlgebraicRootRationalEvaluationReport,
    retention: RationalImageRetention<'_>,
) -> AlgebraicRootRationalImageReport {
    if let Some(bounds) = target {
        let failure = match compare_reals(&bounds.lower, &bounds.upper, policy).value() {
            Some(Ordering::Less | Ordering::Equal) => None,
            Some(Ordering::Greater) => Some((
                AlgebraicRootRationalImageStatus::InvalidTargetInterval,
                "rational image target bounds are reversed",
            )),
            None => Some((
                AlgebraicRootRationalImageStatus::Undecided,
                "could not certify rational image target order",
            )),
        };
        if let Some((status, message)) = failure {
            return rational_image_report(
                status,
                numerator_coefficients,
                denominator_coefficients,
                evaluation,
                RationalImageArtifacts::default(),
                Some(message.into()),
            );
        }
    }
    let refined_root = match strengthen_rational_image_domain_evidence(
        root,
        numerator_coefficients,
        denominator_coefficients,
        policy,
        &mut evaluation,
    ) {
        Ok(refined) => refined,
        Err(status) => {
            return rational_image_report(
                status,
                numerator_coefficients,
                denominator_coefficients,
                evaluation,
                RationalImageArtifacts::default(),
                None,
            );
        }
    };
    let root = refined_root.as_ref().unwrap_or(root);
    transform_algebraic_root_rational_image_with_domain_evaluation(
        root,
        numerator_coefficients,
        denominator_coefficients,
        target,
        policy,
        evaluation,
        retention,
    )
}

/// Select a point, direct eliminant or quotient of represented polynomial images, carrying the source domain report through failures.
fn transform_algebraic_root_rational_image_with_domain_evaluation(
    root: &AlgebraicRootRepresentation,
    numerator_coefficients: &[Real],
    denominator_coefficients: &[Real],
    target: Option<&AlgebraicPolynomialValueInterval>,
    policy: PredicatePolicy,
    evaluation: AlgebraicRootRationalEvaluationReport,
    retention: RationalImageRetention<'_>,
) -> AlgebraicRootRationalImageReport {
    if let Some(error) = crate::work_budget::exhaustion() {
        return rational_image_report(
            AlgebraicRootRationalImageStatus::BudgetExhausted,
            numerator_coefficients,
            denominator_coefficients,
            evaluation,
            RationalImageArtifacts::default(),
            Some(error.to_string()),
        );
    }
    if target.is_some_and(|target| rational_evaluation_is_disjoint(&evaluation, target, policy)) {
        return rational_image_report(
            AlgebraicRootRationalImageStatus::ImageIntervalDisjoint,
            numerator_coefficients,
            denominator_coefficients,
            evaluation,
            RationalImageArtifacts::default(),
            Some("rational image evaluation is disjoint from the target interval".into()),
        );
    }
    match evaluation.status {
        AlgebraicRootRationalEvaluationStatus::InvalidEvidence => {
            return rational_image_report(
                AlgebraicRootRationalImageStatus::InvalidEvidence,
                numerator_coefficients,
                denominator_coefficients,
                evaluation,
                RationalImageArtifacts::default(),
                Some("algebraic root representation must be valid before transformation".into()),
            );
        }
        AlgebraicRootRationalEvaluationStatus::InvalidPolynomial => {
            let status = if matches!(
                evaluation.numerator.status,
                crate::AlgebraicRootPolynomialEvaluationStatus::InvalidPolynomial
            ) {
                AlgebraicRootRationalImageStatus::InvalidNumeratorPolynomial
            } else {
                AlgebraicRootRationalImageStatus::InvalidDenominatorPolynomial
            };
            return rational_image_report(
                status,
                numerator_coefficients,
                denominator_coefficients,
                evaluation,
                RationalImageArtifacts::default(),
                Some(
                    "rational image requires supported numerator and denominator polynomials"
                        .into(),
                ),
            );
        }
        AlgebraicRootRationalEvaluationStatus::CertifiedZeroDenominator => {
            return rational_image_report(
                AlgebraicRootRationalImageStatus::CertifiedZeroDenominator,
                numerator_coefficients,
                denominator_coefficients,
                evaluation,
                RationalImageArtifacts::default(),
                Some("denominator evaluates exactly to zero".into()),
            );
        }
        AlgebraicRootRationalEvaluationStatus::DenominatorMayContainZero => {
            return rational_image_report(
                AlgebraicRootRationalImageStatus::DenominatorMayContainZero,
                numerator_coefficients,
                denominator_coefficients,
                evaluation,
                RationalImageArtifacts::default(),
                Some("denominator is not certified away from zero".into()),
            );
        }
        AlgebraicRootRationalEvaluationStatus::Undecided => {
            return rational_image_report(
                AlgebraicRootRationalImageStatus::Undecided,
                numerator_coefficients,
                denominator_coefficients,
                evaluation,
                RationalImageArtifacts::default(),
                Some("rational expression domain check did not decide".into()),
            );
        }
        AlgebraicRootRationalEvaluationStatus::EvaluatedExactRationalWitness => {
            if let Some(value) = evaluation.exact_value.clone() {
                return selected_image_report(
                    numerator_coefficients,
                    denominator_coefficients,
                    evaluation,
                    RationalImageArtifacts::default(),
                    exact_constant_representation(root, value, policy)
                        .map_err(|_| AlgebraicRootRationalImageStatus::StorageUnavailable),
                );
            }
            return rational_image_report(
                AlgebraicRootRationalImageStatus::Undecided,
                numerator_coefficients,
                denominator_coefficients,
                evaluation,
                RationalImageArtifacts::default(),
                Some("exact rational evaluation did not carry an exact value".into()),
            );
        }
        AlgebraicRootRationalEvaluationStatus::EvaluatedExactRealWitness => {
            if let Some(value) = evaluation.exact_value.clone() {
                return selected_image_report(
                    numerator_coefficients,
                    denominator_coefficients,
                    evaluation,
                    RationalImageArtifacts::default(),
                    canonical_linear_value_representation(root, value)
                        .map_err(|_| AlgebraicRootRationalImageStatus::StorageUnavailable),
                );
            }
            return rational_image_report(
                AlgebraicRootRationalImageStatus::Undecided,
                numerator_coefficients,
                denominator_coefficients,
                evaluation,
                RationalImageArtifacts::default(),
                Some("exact Real evaluation did not carry an exact value".into()),
            );
        }
        AlgebraicRootRationalEvaluationStatus::IntervalEvaluated => {}
    }

    let attempt = direct_rational_image_representation(
        root,
        numerator_coefficients,
        denominator_coefficients,
        policy,
        retention,
    );
    if !matches!(attempt, Err(AlgebraicRootRationalImageStatus::Undecided)) {
        return selected_image_report(
            numerator_coefficients,
            denominator_coefficients,
            evaluation,
            RationalImageArtifacts::default(),
            attempt,
        );
    }

    if let Some(error) = crate::work_budget::exhaustion() {
        return rational_image_report(
            AlgebraicRootRationalImageStatus::BudgetExhausted,
            numerator_coefficients,
            denominator_coefficients,
            evaluation,
            RationalImageArtifacts::default(),
            Some(error.to_string()),
        );
    }
    let numerator_image =
        transform_algebraic_root_polynomial_image(root, numerator_coefficients, policy);
    if numerator_image.status != AlgebraicRootPolynomialImageStatus::Transformed {
        let message = numerator_image.message.clone();
        return rational_image_report(
            polynomial_image_failure_status(
                numerator_image.status.clone(),
                AlgebraicRootRationalImageStatus::InvalidNumeratorPolynomial,
                AlgebraicRootRationalImageStatus::NumeratorImageFailed,
            ),
            numerator_coefficients,
            denominator_coefficients,
            evaluation,
            RationalImageArtifacts {
                numerator_image: Some(numerator_image),
                ..RationalImageArtifacts::default()
            },
            message,
        );
    }

    let denominator_image =
        transform_algebraic_root_polynomial_image(root, denominator_coefficients, policy);
    if denominator_image.status != AlgebraicRootPolynomialImageStatus::Transformed {
        let message = denominator_image.message.clone();
        return rational_image_report(
            polynomial_image_failure_status(
                denominator_image.status.clone(),
                AlgebraicRootRationalImageStatus::InvalidDenominatorPolynomial,
                AlgebraicRootRationalImageStatus::DenominatorImageFailed,
            ),
            numerator_coefficients,
            denominator_coefficients,
            evaluation,
            RationalImageArtifacts {
                numerator_image: Some(numerator_image),
                denominator_image: Some(denominator_image),
                ..RationalImageArtifacts::default()
            },
            message,
        );
    }

    let numerator = numerator_image
        .representation
        .as_ref()
        .expect("transformed polynomial image carries representation");
    let denominator = denominator_image
        .representation
        .as_ref()
        .expect("transformed polynomial image carries representation");
    let quotient = arithmetic_algebraic_root_representations(
        numerator,
        Some(denominator),
        AlgebraicRootArithmeticOp::Divide,
        policy,
    );
    match quotient.status {
        AlgebraicRootArithmeticStatus::StorageUnavailable => rational_image_report(
            AlgebraicRootRationalImageStatus::StorageUnavailable,
            numerator_coefficients,
            denominator_coefficients,
            evaluation,
            RationalImageArtifacts {
                numerator_image: Some(numerator_image),
                denominator_image: Some(denominator_image),
                quotient: Some(quotient),
                representation: None,
            },
            None,
        ),
        AlgebraicRootArithmeticStatus::BudgetExhausted => rational_image_report(
            AlgebraicRootRationalImageStatus::BudgetExhausted,
            numerator_coefficients,
            denominator_coefficients,
            evaluation,
            RationalImageArtifacts {
                numerator_image: Some(numerator_image),
                denominator_image: Some(denominator_image),
                quotient: Some(quotient),
                representation: None,
            },
            Some("the enclosing operation exhausted its work budget".into()),
        ),
        AlgebraicRootArithmeticStatus::ComputedRepresentation => {
            let selection = quotient
                .result_representation
                .as_ref()
                .ok_or(AlgebraicRootRationalImageStatus::InvalidTransformedEvidence)
                .and_then(|root| {
                    copy_represented_root(root)
                        .map_err(|_| AlgebraicRootRationalImageStatus::StorageUnavailable)
                });
            selected_image_report(
                numerator_coefficients,
                denominator_coefficients,
                evaluation,
                RationalImageArtifacts {
                    numerator_image: Some(numerator_image),
                    denominator_image: Some(denominator_image),
                    quotient: Some(quotient),
                    representation: None,
                },
                selection,
            )
        }
        AlgebraicRootArithmeticStatus::ComputedExactRationalWitness => {
            if let Some(value) = quotient.exact_result.clone() {
                selected_image_report(
                    numerator_coefficients,
                    denominator_coefficients,
                    evaluation,
                    RationalImageArtifacts {
                        numerator_image: Some(numerator_image),
                        denominator_image: Some(denominator_image),
                        quotient: Some(quotient),
                        representation: None,
                    },
                    exact_constant_representation(root, value, policy)
                        .map_err(|_| AlgebraicRootRationalImageStatus::StorageUnavailable),
                )
            } else {
                rational_image_report(
                    AlgebraicRootRationalImageStatus::Undecided,
                    numerator_coefficients,
                    denominator_coefficients,
                    evaluation,
                    RationalImageArtifacts {
                        numerator_image: Some(numerator_image),
                        denominator_image: Some(denominator_image),
                        quotient: Some(quotient),
                        ..RationalImageArtifacts::default()
                    },
                    Some("exact quotient did not carry a rational witness".into()),
                )
            }
        }
        AlgebraicRootArithmeticStatus::ComputedExactRealWitness => {
            if let Some(value) = quotient.exact_result.clone() {
                selected_image_report(
                    numerator_coefficients,
                    denominator_coefficients,
                    evaluation,
                    RationalImageArtifacts {
                        numerator_image: Some(numerator_image),
                        denominator_image: Some(denominator_image),
                        quotient: Some(quotient),
                        representation: None,
                    },
                    canonical_linear_value_representation(root, value)
                        .map_err(|_| AlgebraicRootRationalImageStatus::StorageUnavailable),
                )
            } else {
                rational_image_report(
                    AlgebraicRootRationalImageStatus::Undecided,
                    numerator_coefficients,
                    denominator_coefficients,
                    evaluation,
                    RationalImageArtifacts {
                        numerator_image: Some(numerator_image),
                        denominator_image: Some(denominator_image),
                        quotient: Some(quotient),
                        ..RationalImageArtifacts::default()
                    },
                    Some("exact quotient did not carry an exact value witness".into()),
                )
            }
        }
        AlgebraicRootArithmeticStatus::CertifiedZeroDenominator => rational_image_report(
            AlgebraicRootRationalImageStatus::CertifiedZeroDenominator,
            numerator_coefficients,
            denominator_coefficients,
            evaluation,
            RationalImageArtifacts {
                numerator_image: Some(numerator_image),
                denominator_image: Some(denominator_image),
                quotient: Some(quotient),
                ..RationalImageArtifacts::default()
            },
            Some("denominator image selects zero".into()),
        ),
        AlgebraicRootArithmeticStatus::InvalidEvidence => rational_image_report(
            AlgebraicRootRationalImageStatus::InvalidTransformedEvidence,
            numerator_coefficients,
            denominator_coefficients,
            evaluation,
            RationalImageArtifacts {
                numerator_image: Some(numerator_image),
                denominator_image: Some(denominator_image),
                quotient: Some(quotient),
                ..RationalImageArtifacts::default()
            },
            Some("quotient construction produced invalid evidence".into()),
        ),
        AlgebraicRootArithmeticStatus::NonRationalInput
        | AlgebraicRootArithmeticStatus::Undecided => {
            let message = quotient.message.clone();
            rational_image_report(
                AlgebraicRootRationalImageStatus::QuotientConstructionFailed,
                numerator_coefficients,
                denominator_coefficients,
                evaluation,
                RationalImageArtifacts {
                    numerator_image: Some(numerator_image),
                    denominator_image: Some(denominator_image),
                    quotient: Some(quotient),
                    ..RationalImageArtifacts::default()
                },
                message,
            )
        }
    }
}

/// When the denominator bounds include zero, record a proved pole or
/// reevaluate the numerator on the same narrowed domain as the denominator.
fn strengthen_rational_image_domain_evidence(
    root: &AlgebraicRootRepresentation,
    numerator_coefficients: &[Real],
    denominator_coefficients: &[Real],
    policy: PredicatePolicy,
    evaluation: &mut AlgebraicRootRationalEvaluationReport,
) -> Result<Option<AlgebraicRootRepresentation>, AlgebraicRootRationalImageStatus> {
    if evaluation.status != AlgebraicRootRationalEvaluationStatus::DenominatorMayContainZero {
        return Ok(None);
    }
    match strengthen_rational_image_denominator(
        root,
        denominator_coefficients,
        policy,
        &evaluation.denominator,
    )? {
        RationalImageDomainEvidence::Unchanged => Ok(None),
        RationalImageDomainEvidence::CertifiedPole => {
            mark_rational_image_evaluation_as_certified_pole(evaluation);
            Ok(None)
        }
        RationalImageDomainEvidence::Refined(refined) => {
            let [
                RefinedRationalImageDomain {
                    root,
                    denominator_evaluation,
                },
            ] = *refined;
            *evaluation = evaluate_rational_expression_with_denominator_evaluation(
                &root,
                numerator_coefficients,
                denominator_evaluation,
                policy,
            );
            Ok(Some(root))
        }
    }
}

/// Test vanishing at the owned root before refining its denominator
/// enclosure. Only a proved nonpole with rational source data can
/// continue past the short batches. Keep the original domain if the
/// sign remains unresolved. A refusal cannot populate the batch cache.
fn strengthen_rational_image_denominator(
    root: &AlgebraicRootRepresentation,
    denominator_coefficients: &[Real],
    policy: PredicatePolicy,
    denominator_evaluation: &AlgebraicRootPolynomialEvaluationReport,
) -> Result<RationalImageDomainEvidence, AlgebraicRootRationalImageStatus> {
    if !matches!(
        denominator_evaluation.status,
        crate::AlgebraicRootPolynomialEvaluationStatus::IntervalContainsZero
    ) || !has_exact_rational_coefficients(&root.polynomial_coefficients)
        || !has_exact_rational_coefficients(denominator_coefficients)
    {
        return Ok(RationalImageDomainEvidence::Unchanged);
    }
    match polynomial_vanishes_at_owned_root(
        &root.polynomial_coefficients,
        denominator_coefficients,
        &root.interval,
        policy,
    ) {
        Ok(true) => return Ok(RationalImageDomainEvidence::CertifiedPole),
        Ok(false) => {}
        Err(SturmError::StorageUnavailable) => {
            return Err(AlgebraicRootRationalImageStatus::StorageUnavailable);
        }
        Err(_) => return Ok(RationalImageDomainEvidence::Unchanged),
    }
    let mut refined_root = copy_represented_root(root)
        .map_err(|_| AlgebraicRootRationalImageStatus::StorageUnavailable)?;
    // The owned-root test excluded an actual pole. Rational Horner
    // bounds converge to that nonzero value as the source contracts.
    for steps in crate::algebraic::image_refinement_batches(|| {
        crate::algebraic::rational_image_source(&root.interval, &root.polynomial_coefficients)
    }) {
        let refinement = refine_isolated_univariate_polynomial_interval(
            &refined_root.polynomial_coefficients,
            &refined_root.interval,
            RootIsolationConfig {
                policy,
                max_interval_width: None,
                max_refinement_steps: steps,
            },
        );
        if refinement.status == IsolatedRootRefinementStatus::StorageUnavailable {
            return Err(AlgebraicRootRationalImageStatus::StorageUnavailable);
        }
        if crate::work_budget::exhaustion().is_some() {
            return Err(AlgebraicRootRationalImageStatus::BudgetExhausted);
        }
        if !matches!(
            refinement.status,
            IsolatedRootRefinementStatus::Refined | IsolatedRootRefinementStatus::ExactRoot
        ) {
            break;
        }
        let Some(interval) = refinement.refined_interval else {
            break;
        };
        if interval == refined_root.interval {
            break;
        }
        refined_root.interval = interval;
        refined_root.validation = validate_algebraic_root_representation(&refined_root, policy);
        if !refined_root.is_valid() {
            break;
        }
        let refined_denominator = crate::algebraic::evaluate_polynomial_at_algebraic_root(
            &refined_root,
            denominator_coefficients,
            policy,
        );
        if matches!(
            refined_denominator.status,
            crate::AlgebraicRootPolynomialEvaluationStatus::IntervalCertifiedPositive
                | crate::AlgebraicRootPolynomialEvaluationStatus::IntervalCertifiedNegative
        ) || matches!(
            refined_denominator.status,
            crate::AlgebraicRootPolynomialEvaluationStatus::EvaluatedExactRationalWitness
                | crate::AlgebraicRootPolynomialEvaluationStatus::EvaluatedExactRealWitness
        ) && refined_denominator.sign != Some(Ordering::Equal)
        {
            return boxed_stage(RefinedRationalImageDomain {
                root: refined_root,
                denominator_evaluation: refined_denominator,
            })
            .map(RationalImageDomainEvidence::Refined)
            .map_err(|_| AlgebraicRootRationalImageStatus::StorageUnavailable);
        }
        if matches!(
            refined_denominator.status,
            crate::AlgebraicRootPolynomialEvaluationStatus::EvaluatedExactRationalWitness
                | crate::AlgebraicRootPolynomialEvaluationStatus::EvaluatedExactRealWitness
        ) && refined_denominator.sign == Some(Ordering::Equal)
        {
            return Ok(RationalImageDomainEvidence::CertifiedPole);
        }
        if refined_denominator.status
            != crate::AlgebraicRootPolynomialEvaluationStatus::IntervalContainsZero
        {
            break;
        }
    }
    Ok(RationalImageDomainEvidence::Unchanged)
}

/// Replace a provisional quotient evaluation by a pole verdict once source incidence certifies denominator zero.
fn mark_rational_image_evaluation_as_certified_pole(
    evaluation: &mut AlgebraicRootRationalEvaluationReport,
) {
    evaluation.status = AlgebraicRootRationalEvaluationStatus::CertifiedZeroDenominator;
    evaluation.exact_value = None;
    evaluation.interval_value = None;
    evaluation.sign = None;
    evaluation.message =
        Some("the authored denominator vanishes at the selected algebraic root".to_owned());
}

/// Try the constant and Möbius cases, then a source-reduced rational map and bounded elimination with image selection.
/// Only an inconclusive direct proof permits the component quotient path.
fn direct_rational_image_representation(
    root: &AlgebraicRootRepresentation,
    numerator_coefficients: &[Real],
    denominator_coefficients: &[Real],
    policy: PredicatePolicy,
    retention: RationalImageRetention<'_>,
) -> Result<AlgebraicRootRepresentation, AlgebraicRootRationalImageStatus> {
    use AlgebraicRootRationalImageStatus::{BudgetExhausted, StorageUnavailable, Undecided};
    let proof_failure = |error| match error {
        SturmError::StorageUnavailable => StorageUnavailable,
        _ => Undecided,
    };
    let prepare = || {
        direct_rational_map(
            copy_row(numerator_coefficients)?,
            copy_row(denominator_coefficients)?,
            policy,
        )
    };
    let owned_direct_map;
    let direct_map = if let Some(retained) = retention.direct_map {
        retained_stage(retained, prepare).map_err(proof_failure)?
    } else {
        owned_direct_map = prepare().map_err(proof_failure)?;
        &owned_direct_map
    };
    if let Some(value) = &direct_map.constant_value {
        return canonical_linear_value_representation(root, value.clone())
            .map_err(|_| StorageUnavailable);
    }
    if let Some(representation) = direct_mobius_image_representation(root, direct_map, policy) {
        return representation;
    }

    if !has_exact_rational_coefficients(&root.polynomial_coefficients)
        || !has_exact_rational_coefficients(&direct_map.numerator)
        || !has_exact_rational_coefficients(&direct_map.denominator)
    {
        return Err(Undecided);
    }
    let source_degree = root
        .polynomial_coefficients
        .len()
        .checked_sub(1)
        .ok_or(Undecided)?;
    let original_rational_degree = direct_map
        .numerator
        .len()
        .max(direct_map.denominator.len())
        .checked_sub(1)
        .ok_or(Undecided)?;
    let denominator_reduced = direct_map.denominator.len() >= root.polynomial_coefficients.len();
    let reduce_modulo_source =
        direct_map.numerator.len() >= root.polynomial_coefficients.len() || denominator_reduced;
    if !reduce_modulo_source
        && source_degree
            .checked_add(original_rational_degree.max(1))
            .is_none_or(|dimension| dimension > MAX_RATIONAL_IMAGE_SYLVESTER_DIMENSION)
    {
        return Err(Undecided);
    }
    let normalize =
        || sturm_primitive_row(&root.polynomial_coefficients)?.ok_or(SturmError::Undecided);
    let owned_source_polynomial;
    let source_polynomial = if let Some(retained) = retention.source_polynomial {
        retained_stage(retained, normalize).map_err(proof_failure)?
    } else {
        owned_source_polynomial = normalize().map_err(proof_failure)?;
        &owned_source_polynomial
    };
    let owned_reduced_map;
    let original_branch = denominator_reduced.then_some(direct_map);
    let reduce = || reduce_rational_map_modulo_source(direct_map, source_polynomial, policy);
    let direct_map = if reduce_modulo_source && retention.direct_map.is_some() {
        &retained_stage(&direct_map.source_reduced_map, || boxed_stage(reduce()?))
            .map_err(proof_failure)?[0]
    } else if reduce_modulo_source {
        owned_reduced_map = reduce().map_err(proof_failure)?;
        &owned_reduced_map
    } else {
        direct_map
    };
    if let Some(value) = &direct_map.constant_value {
        return canonical_linear_value_representation(root, value.clone())
            .map_err(|_| StorageUnavailable);
    }
    if let Some(representation) = direct_mobius_image_representation(root, direct_map, policy) {
        return representation;
    }
    let rational_degree = direct_map
        .numerator
        .len()
        .max(direct_map.denominator.len())
        .checked_sub(1)
        .ok_or(Undecided)?;
    if source_degree
        .checked_add(rational_degree.max(1))
        .is_none_or(|dimension| dimension > MAX_RATIONAL_IMAGE_SYLVESTER_DIMENSION)
    {
        return Err(Undecided);
    }
    let derivative_numerator = direct_map
        .derivative_numerator(policy)
        .map_err(proof_failure)?;
    let (resultant_numerator, resultant_denominator) =
        retained_stage(&direct_map.cleared_coefficients, || {
            clear_rational_map_denominators(&direct_map.numerator, &direct_map.denominator)
        })
        .map_err(proof_failure)?;
    let construct_resultant = || {
        crate::work_budget::consume(crate::work_budget::WorkKind::AlgebraicPromotion, 1)
            .map_err(|_| BudgetExhausted)?;
        resultant_polynomial_for_rational_image(
            source_polynomial,
            resultant_numerator,
            resultant_denominator,
            source_degree,
            policy,
        )
        .map_err(proof_failure)
    };
    let polynomial_coefficients = match retention.resultant_polynomial {
        Some(slot) if !crate::work_budget::is_active() => {
            let row = retained_stage(slot, construct_resultant)?;
            copy_row(row).map_err(|_| StorageUnavailable)?
        }
        slot => match slot.and_then(OnceLock::get) {
            Some(row) => copy_row(row).map_err(|_| StorageUnavailable)?,
            None => construct_resultant()?,
        },
    };
    let interval = certified_rational_image_interval(
        root,
        direct_map,
        derivative_numerator,
        &polynomial_coefficients,
        original_branch,
    )
    .map_err(proof_failure)?;
    let mut representation = AlgebraicRootRepresentation {
        constraint_index: root.constraint_index,
        symbol: root.symbol,
        interval_index: root.interval_index,
        polynomial_coefficients,
        interval,
        validation: AlgebraicRootValidationReport {
            status: AlgebraicRootValidationStatus::Valid,
            message: None,
        },
    };
    representation = promote_linear_square_free_image_root(representation, policy)?;
    representation.validation = validate_algebraic_root_representation(&representation, policy);
    Ok(representation)
}

/// Use numerator and denominator of degree at most one to transport an accepted selection by a linear-fractional map.
fn direct_mobius_image_representation(
    root: &AlgebraicRootRepresentation,
    direct_map: &DirectRationalMap,
    policy: PredicatePolicy,
) -> Option<Result<AlgebraicRootRepresentation, AlgebraicRootRationalImageStatus>> {
    if direct_map.numerator.len() > 2 || direct_map.denominator.len() > 2 {
        return None;
    }
    let mobius = transform_algebraic_root_mobius(
        root,
        direct_map
            .numerator
            .get(1)
            .cloned()
            .unwrap_or_else(Real::zero),
        direct_map.numerator[0].clone(),
        direct_map
            .denominator
            .get(1)
            .cloned()
            .unwrap_or_else(Real::zero),
        direct_map.denominator[0].clone(),
        policy,
    );
    if mobius.status == AlgebraicRootMobiusTransformStatus::StorageUnavailable {
        return Some(Err(AlgebraicRootRationalImageStatus::StorageUnavailable));
    }
    if mobius.status == AlgebraicRootMobiusTransformStatus::BudgetExhausted {
        return Some(Err(AlgebraicRootRationalImageStatus::BudgetExhausted));
    }
    if mobius.status != AlgebraicRootMobiusTransformStatus::Transformed {
        return None;
    }
    let mut representation = mobius.representation?;
    match crate::integer_interpolation::sturm_primitive_row(&representation.polynomial_coefficients)
    {
        Ok(Some(row)) => representation.polynomial_coefficients = row,
        Ok(None) => {}
        Err(_) => return Some(Err(AlgebraicRootRationalImageStatus::StorageUnavailable)),
    }
    representation = match promote_linear_square_free_image_root(representation, policy) {
        Ok(root) => root,
        Err(status) => return Some(Err(status)),
    };
    representation.validation = validate_algebraic_root_representation(&representation, policy);
    representation.is_valid().then_some(Ok(representation))
}

/// Replace numerator and denominator by their remainders on the defining source relation and rebuild the reduced map.
fn reduce_rational_map_modulo_source(
    direct_map: &DirectRationalMap,
    source_polynomial: &[Real],
    policy: PredicatePolicy,
) -> Result<DirectRationalMap, SturmError> {
    let reduce = |polynomial: &[Real]| {
        let row = copy_row(polynomial)?;
        if row.len() < source_polynomial.len() {
            Ok(row)
        } else {
            divide_for_proof(row, source_polynomial, policy).map(|(_, remainder)| remainder)
        }
    };
    direct_rational_map(
        reduce(&direct_map.numerator)?,
        reduce(&direct_map.denominator)?,
        policy,
    )
}

/// Inconclusive promotion keeps the certified interval. A refused copy
/// or square-free proof stops publication even for a cached eliminant.
fn promote_linear_square_free_image_root(
    representation: AlgebraicRootRepresentation,
    policy: PredicatePolicy,
) -> Result<AlgebraicRootRepresentation, AlgebraicRootRationalImageStatus> {
    if representation.exact_point_witness().is_some() {
        return Ok(representation);
    }
    if let [constant, linear] = representation.polynomial_coefficients.as_slice() {
        let Some(linear_reciprocal) =
            crate::policy_division::reciprocal_with_policy(linear, policy)
        else {
            return Ok(representation);
        };
        let root = -constant.clone() * linear_reciprocal;
        return promote_image_root_candidate(representation, root, policy);
    }
    if let [constant, linear, quadratic] = representation.polynomial_coefficients.as_slice() {
        let discriminant = linear * linear - Real::from(4_i8) * quadratic * constant;
        match compare_reals(&discriminant, &Real::zero(), policy).value() {
            Some(Ordering::Less | Ordering::Greater) => return Ok(representation),
            Some(Ordering::Equal) => {
                let denominator = Real::from(2_i8) * quadratic;
                let Some(reciprocal) =
                    crate::policy_division::reciprocal_with_policy(&denominator, policy)
                else {
                    return Ok(representation);
                };
                let root = -linear.clone() * reciprocal;
                return promote_image_root_candidate(representation, root, policy);
            }
            None => {}
        }
    }
    let row = copy_row(&representation.polynomial_coefficients)
        .map_err(|_| AlgebraicRootRationalImageStatus::StorageUnavailable)?;
    let square_free = match square_free_part(row, policy) {
        Ok(row) => row,
        Err(SturmError::StorageUnavailable) => {
            return Err(AlgebraicRootRationalImageStatus::StorageUnavailable);
        }
        Err(_) => return Ok(representation),
    };
    let [constant, linear] = square_free.as_slice() else {
        return Ok(representation);
    };
    let Some(linear_reciprocal) = crate::policy_division::reciprocal_with_policy(linear, policy)
    else {
        return Ok(representation);
    };
    let root = -constant.clone() * linear_reciprocal;
    promote_image_root_candidate(representation, root, policy)
}

/// Replace an interval representation by a candidate point only after checking its bounds and defining equation.
fn promote_image_root_candidate(
    representation: AlgebraicRootRepresentation,
    root: Real,
    policy: PredicatePolicy,
) -> Result<AlgebraicRootRepresentation, AlgebraicRootRationalImageStatus> {
    let inside = matches!(
        compare_reals(&representation.interval.lower, &root, policy).value(),
        Some(Ordering::Less | Ordering::Equal)
    ) && matches!(
        compare_reals(&root, &representation.interval.upper, policy).value(),
        Some(Ordering::Less | Ordering::Equal)
    );
    if !inside
        || compare_reals(
            &Real::eval_poly(&representation.polynomial_coefficients, &root),
            &Real::zero(),
            policy,
        )
        .value()
            != Some(Ordering::Equal)
    {
        return Ok(representation);
    }
    canonical_linear_value_representation(&representation, root)
        .map_err(|_| AlgebraicRootRationalImageStatus::StorageUnavailable)
}

/// Trim and normalize map storage, recognize proportional coefficients and cancel rational common factors after domain admission.
fn direct_rational_map(
    numerator: Vec<Real>,
    denominator: Vec<Real>,
    policy: PredicatePolicy,
) -> Result<DirectRationalMap, SturmError> {
    let mut numerator = trim_real_polynomial(numerator, policy).ok_or(SturmError::Undecided)?;
    let mut denominator = trim_real_polynomial(denominator, policy).ok_or(SturmError::Undecided)?;
    let constant_value = constant_rational_map_value(&numerator, &denominator, policy)?;
    // The constant and linear-fractional cases also admit nonrational scalars.
    if constant_value.is_none() && (numerator.len() > 2 || denominator.len() > 2) {
        if !has_exact_rational_coefficients(&numerator)
            || !has_exact_rational_coefficients(&denominator)
        {
            return Err(SturmError::Undecided);
        }
        if numerator.len() > 1 && denominator.len() > 1 {
            let gcd = primitive_gcd_rows(&numerator, &denominator)?.ok_or(SturmError::Undecided)?;
            if gcd.len() > 1 {
                let (reduced_numerator, numerator_remainder) =
                    divide_for_proof(numerator, &gcd, policy)?;
                let (reduced_denominator, denominator_remainder) =
                    divide_for_proof(denominator, &gcd, policy)?;
                if !is_exact_zero_polynomial(&numerator_remainder, policy)
                    || !is_exact_zero_polynomial(&denominator_remainder, policy)
                {
                    return Err(SturmError::Undecided);
                }
                numerator = reduced_numerator;
                denominator = reduced_denominator;
            }
        }
    }
    Ok(DirectRationalMap {
        numerator,
        denominator,
        constant_value,
        source_reduced_map: OnceLock::new(),
        derivative_numerator: OnceLock::new(),
        cleared_coefficients: OnceLock::new(),
    })
}

/// Require all coefficients to vanish, using exact rational comparisons when available.
fn is_exact_zero_polynomial(polynomial: &[Real], policy: PredicatePolicy) -> bool {
    if polynomial
        .iter()
        .all(|coefficient| coefficient.exact_rational_ref().is_some())
    {
        return polynomial.iter().all(|coefficient| {
            coefficient
                .exact_rational_ref()
                .expect("exact rational coefficients were checked")
                .is_zero()
        });
    }
    polynomial.iter().all(|coefficient| {
        compare_reals(coefficient, &Real::zero(), policy).value() == Some(Ordering::Equal)
    })
}

/// Clear all numerator and denominator coefficients with a shared positive scale so their quotient is preserved.
fn clear_rational_map_denominators(
    numerator: &[Real],
    denominator: &[Real],
) -> Result<(Vec<Real>, Vec<Real>), SturmError> {
    let len = numerator
        .len()
        .checked_add(denominator.len())
        .ok_or(SturmError::StorageUnavailable)?;
    let mut rationals = reserved_row(len)?;
    for coefficient in numerator.iter().chain(denominator) {
        rationals.push(
            coefficient
                .exact_rational_ref()
                .ok_or(SturmError::Undecided)?,
        );
    }
    let mut integers = Vec::new();
    Rational::write_primitive_bigint_ratio(&rationals, &mut integers)?;
    let mut values = integers
        .into_iter()
        .map(Rational::from_bigint)
        .map(Real::from);
    let mut top = reserved_row(numerator.len())?;
    let mut bottom = reserved_row(denominator.len())?;
    top.extend(values.by_ref().take(numerator.len()));
    bottom.extend(values);
    Ok((top, bottom))
}

/// Construct the eliminant of the source and p−yq. An inconclusive norm
/// permits interpolation only in a live scope. Refused matrix and
/// coefficient rows stop elimination before any further samples.
fn resultant_polynomial_for_rational_image(
    source_polynomial: &[Real],
    numerator: &[Real],
    denominator: &[Real],
    source_degree: usize,
    policy: PredicatePolicy,
) -> Result<Vec<Real>, SturmError> {
    let polynomial = if let Some(row) =
        quotient_ring_resultant_polynomial(source_polynomial, numerator, denominator)?
    {
        row
    } else {
        // The enclosing report preserves the work receipt. Never sample
        // after a refused coefficient-growth limit or cancellation.
        if crate::work_budget::exhaustion().is_some() {
            return Err(SturmError::Undecided);
        }
        let mut samples = reserved_row(source_degree + 1)?;
        for sample in 0..=source_degree {
            let y = Real::from(sample as i64);
            let relation = polynomial_sub(numerator, &polynomial_scale(denominator, &y)?)?;
            // A cancelled high term at one node must not rescale only
            // that sample of the image polynomial.
            let resultant = resultant_univariate_polynomials(source_polynomial, &relation, -64)
                .map_err(crate::UnivariateResultantError::image_error)?
                .into_resultant_with_right_degree(relation.len() - 1)
                .ok_or(SturmError::Undecided)?;
            samples.push(resultant);
        }
        interpolate_integer_samples_up_to_scale(&samples)?.ok_or(SturmError::Undecided)?
    };
    let primitive = sturm_primitive_row(&polynomial)?.ok_or(SturmError::Undecided)?;
    trim_real_polynomial(primitive, policy).ok_or(SturmError::Undecided)
}

/// Transport a singleton or the endpoints of a monotone, pole-free branch through the rational map.
fn rational_image_interval(
    interval: &IsolatedRootInterval,
    numerator: &[Real],
    denominator: &[Real],
    policy: PredicatePolicy,
) -> Option<AlgebraicImageEnclosure> {
    if let Some(root) = interval.exact_root.as_ref() {
        let value = evaluate_rational_polynomial(numerator, denominator, root, policy)?;
        return Some(AlgebraicImageEnclosure::point(value));
    }
    AlgebraicImageEnclosure::monotone(
        evaluate_rational_polynomial(numerator, denominator, &interval.lower, policy)?,
        evaluate_rational_polynomial(numerator, denominator, &interval.upper, policy)?,
    )
}

/// Certify a single root of the image carrier in a transported enclosure, refining the source within its allowance.
fn certified_rational_image_interval(
    root: &AlgebraicRootRepresentation,
    map: &DirectRationalMap,
    derivative_numerator: &[Real],
    image_polynomial: &[Real],
    original_branch: Option<&DirectRationalMap>,
) -> Result<IsolatedRootInterval, SturmError> {
    certify_algebraic_image_interval(
        &root.polynomial_coefficients,
        &root.interval,
        image_polynomial,
        // Both branches agree at the selected root. The original
        // denominator is certified and a reduced one is nonzero there.
        crate::algebraic::image_refinement_batches(|| {
            crate::algebraic::rational_image_source(&root.interval, &root.polynomial_coefficients)
        }),
        |source_interval| {
            let enclosure = rational_image_enclosure(
                source_interval,
                map,
                derivative_numerator,
                original_branch.is_none(),
                PredicatePolicy::STRICT,
            );
            // The reduced quotient may have a pole inside the isolator.
            // Request the original derivative only when its branch is needed.
            if let (None, Some(original)) = (&enclosure, original_branch) {
                let derivative = match original.derivative_numerator(PredicatePolicy::STRICT) {
                    Ok(row) => row,
                    Err(SturmError::Undecided) => return Ok(None),
                    Err(error) => return Err(error),
                };
                return Ok(rational_image_enclosure(
                    source_interval,
                    original,
                    derivative,
                    true,
                    PredicatePolicy::STRICT,
                ));
            }
            Ok(enclosure)
        },
    )
}

/// Use monotonicity on a pole-free interval or enclose numerator times reciprocal denominator on the whole source box.
fn rational_image_enclosure(
    interval: &IsolatedRootInterval,
    map: &DirectRationalMap,
    derivative_numerator: &[Real],
    denominator_proved_on_interval: bool,
    policy: PredicatePolicy,
) -> Option<AlgebraicImageEnclosure> {
    let numerator = &map.numerator;
    let denominator = &map.denominator;
    if interval.exact_root.is_some() {
        return rational_image_interval(interval, numerator, denominator, policy);
    }
    let source = RealInterval {
        lower: interval.lower.clone(),
        upper: interval.upper.clone(),
    };
    let derivative_interval = evaluate_interval_polynomial(derivative_numerator, &source, policy)?;
    if interval_excludes_zero(&derivative_interval, policy)? {
        // A sign for p′q−pq′ proves monotonicity only on a continuous
        // branch. Reduction modulo the source can introduce new poles.
        if !denominator_proved_on_interval && denominator.len() > 1 {
            let bounds = evaluate_interval_polynomial(denominator, &source, policy)?;
            if !interval_excludes_zero(&bounds, policy)? {
                return None;
            }
        }
        return rational_image_interval(interval, numerator, denominator, policy);
    }
    let numerator_interval = evaluate_interval_polynomial(numerator, &source, policy)?;
    let denominator_interval = evaluate_interval_polynomial(denominator, &source, policy)?;
    if !interval_excludes_zero(&denominator_interval, policy)? {
        return None;
    }
    let lower_reciprocal =
        crate::policy_division::reciprocal_with_policy(&denominator_interval.lower, policy)?;
    let upper_reciprocal =
        crate::policy_division::reciprocal_with_policy(&denominator_interval.upper, policy)?;
    let quotient = interval_mul(
        &numerator_interval,
        &RealInterval {
            lower: upper_reciprocal,
            upper: lower_reciprocal,
        },
        policy,
    )?;
    Some(AlgebraicImageEnclosure {
        lower: quotient.lower,
        upper: quotient.upper,
        lower_included: true,
        upper_included: true,
    })
}

/// Evaluate numerator and denominator at one exact point and divide only when a reciprocal can be constructed.
fn evaluate_rational_polynomial(
    numerator: &[Real],
    denominator: &[Real],
    point: &Real,
    policy: PredicatePolicy,
) -> Option<Real> {
    let numerator = Real::eval_poly(numerator, point);
    let denominator = Real::eval_poly(denominator, point);
    Some(numerator * crate::policy_division::reciprocal_with_policy(&denominator, policy)?)
}

/// Test coefficient proportionality and recover the common ratio from a nonzero denominator pivot.
fn constant_rational_map_value(
    numerator: &[Real],
    denominator: &[Real],
    policy: PredicatePolicy,
) -> Result<Option<Real>, SturmError> {
    if has_exact_rational_coefficients(numerator) && has_exact_rational_coefficients(denominator) {
        let zero = Rational::zero();
        let max_len = numerator.len().max(denominator.len());
        let Some(denominator_pivot_index) = (0..max_len).find(|index| {
            !denominator
                .get(*index)
                .map_or(&zero, |coefficient| {
                    coefficient
                        .exact_rational_ref()
                        .expect("exact coefficients were checked")
                })
                .is_zero()
        }) else {
            return Ok(None);
        };
        let denominator_pivot = denominator[denominator_pivot_index]
            .exact_rational_ref()
            .expect("exact coefficients were checked");
        let numerator_pivot = numerator
            .get(denominator_pivot_index)
            .map_or(&zero, |coefficient| {
                coefficient
                    .exact_rational_ref()
                    .expect("exact coefficients were checked")
            });
        for index in 0..max_len {
            let numerator_coefficient = numerator.get(index).map_or(&zero, |coefficient| {
                coefficient
                    .exact_rational_ref()
                    .expect("exact coefficients were checked")
            });
            let denominator_coefficient = denominator.get(index).map_or(&zero, |coefficient| {
                coefficient
                    .exact_rational_ref()
                    .expect("exact coefficients were checked")
            });
            if numerator_coefficient * denominator_pivot
                != denominator_coefficient * numerator_pivot
            {
                return Ok(None);
            }
        }
        return Ok(Some(Real::from(numerator_pivot / denominator_pivot)));
    }

    let max_len = numerator.len().max(denominator.len());
    let mut scale = None;
    for index in 0..max_len {
        let denominator_coefficient = denominator.get(index).cloned().unwrap_or_else(Real::zero);
        let Some(sign) = compare_reals(&denominator_coefficient, &Real::zero(), policy).value()
        else {
            return Ok(None);
        };
        if sign == Ordering::Equal {
            continue;
        }
        let numerator_coefficient = numerator.get(index).cloned().unwrap_or_else(Real::zero);
        let Some(inverse) =
            crate::policy_division::reciprocal_with_policy(&denominator_coefficient, policy)
        else {
            return Ok(None);
        };
        scale = Some(numerator_coefficient * inverse);
        break;
    }
    let Some(scale) = scale else { return Ok(None) };
    let scaled_denominator = polynomial_scale(denominator, &scale)?;
    let Some(difference) =
        trim_real_polynomial(polynomial_sub(numerator, &scaled_denominator)?, policy)
    else {
        return Ok(None);
    };
    Ok((difference.len() == 1
        && compare_reals(&difference[0], &Real::zero(), policy).value() == Some(Ordering::Equal))
    .then_some(scale))
}

/// Form p′q−pq′, whose sign controls monotonicity wherever the original denominator stays nonzero.
fn rational_derivative_numerator(
    numerator: &[Real],
    denominator: &[Real],
    policy: PredicatePolicy,
) -> Result<Vec<Real>, SturmError> {
    let row = if let [denominator] = denominator {
        polynomial_scale(&derivative_row(numerator)?, denominator)?
    } else if let [numerator] = numerator {
        let scale = -numerator.clone();
        polynomial_scale(&derivative_row(denominator)?, &scale)?
    } else {
        polynomial_sub(
            &polynomial_mul(&derivative_row(numerator)?, denominator)?,
            &polynomial_mul(numerator, &derivative_row(denominator)?)?,
        )?
    };
    trim_real_polynomial(row, policy).ok_or(SturmError::Undecided)
}

/// Enclose polynomial values over ordered finite bounds with interval Horner arithmetic.
fn evaluate_interval_polynomial(
    polynomial: &[Real],
    point: &RealInterval,
    policy: PredicatePolicy,
) -> Option<RealInterval> {
    let mut coefficients = polynomial.iter().rev();
    let Some(leading) = coefficients.next() else {
        return Some(RealInterval {
            lower: Real::zero(),
            upper: Real::zero(),
        });
    };
    let mut value = RealInterval {
        lower: leading.clone(),
        upper: leading.clone(),
    };
    for coefficient in coefficients {
        value = interval_add(
            interval_mul(&value, point, policy)?,
            &RealInterval {
                lower: coefficient.clone(),
                upper: coefficient.clone(),
            },
        );
    }
    Some(value)
}

/// Add corresponding endpoints of two closed enclosures.
fn interval_add(left: RealInterval, right: &RealInterval) -> RealInterval {
    RealInterval {
        lower: left.lower + right.lower.clone(),
        upper: left.upper + right.upper.clone(),
    }
}

/// Enclose the four endpoint products using rational bounds when available and policy comparisons otherwise.
fn interval_mul(
    left: &RealInterval,
    right: &RealInterval,
    policy: PredicatePolicy,
) -> Option<RealInterval> {
    if let (Some(left_lower), Some(left_upper), Some(right_lower), Some(right_upper)) = (
        left.lower.exact_rational_ref(),
        left.upper.exact_rational_ref(),
        right.lower.exact_rational_ref(),
        right.upper.exact_rational_ref(),
    ) {
        let (lower, upper) =
            rational_interval_product(left_lower, left_upper, right_lower, right_upper);
        return Some(RealInterval {
            lower: Real::from(lower),
            upper: Real::from(upper),
        });
    }
    let mut products = [
        left.lower.clone() * right.lower.clone(),
        left.lower.clone() * right.upper.clone(),
        left.upper.clone() * right.lower.clone(),
        left.upper.clone() * right.upper.clone(),
    ];
    sort_reals_with_policy(&mut products, policy)?;
    Some(RealInterval {
        lower: products[0].clone(),
        upper: products[3].clone(),
    })
}

/// Test whether both closed bounds enclose only positive or only negative values.
/// Either unresolved endpoint comparison leaves separation undecided.
fn interval_excludes_zero(interval: &RealInterval, policy: PredicatePolicy) -> Option<bool> {
    let lower = compare_reals(&interval.lower, &Real::zero(), policy).value()?;
    let upper = compare_reals(&interval.upper, &Real::zero(), policy).value()?;
    Some(lower == Ordering::Greater || upper == Ordering::Less)
}

/// Multiply each coefficient by the supplied scalar in its original order.
fn polynomial_scale(polynomial: &[Real], scale: &Real) -> Result<Vec<Real>, SturmError> {
    let mut scaled = reserved_row(polynomial.len())?;
    scaled.extend(
        polynomial
            .iter()
            .map(|coefficient| coefficient.clone() * scale.clone()),
    );
    Ok(scaled)
}

/// Subtract corresponding powers, supplying zero beyond the shorter coefficient vector.
fn polynomial_sub(left: &[Real], right: &[Real]) -> Result<Vec<Real>, SturmError> {
    let len = left.len().max(right.len());
    let mut difference = reserved_row(len)?;
    difference.extend((0..len).map(|index| {
        left.get(index).cloned().unwrap_or_else(Real::zero)
            - right.get(index).cloned().unwrap_or_else(Real::zero)
    }));
    Ok(difference)
}

/// Convolve the two ascending power arrays, treating empty storage as a zero factor.
/// Keep all high slots for homogeneous substitution. Saturating an
/// unaddressable length makes the checked reservation fail before any
/// product is formed. Only row reservation can fail here.
pub(crate) fn polynomial_mul(
    left: &[Real],
    right: &[Real],
) -> Result<Vec<Real>, std::collections::TryReserveError> {
    let len = if left.is_empty() || right.is_empty() {
        1
    } else {
        left.len().saturating_add(right.len() - 1)
    };
    let mut product = reserved_row(len)?;
    product.resize(len, Real::zero());
    for (left_index, left_coefficient) in left.iter().enumerate() {
        for (right_index, right_coefficient) in right.iter().enumerate() {
            product[left_index + right_index] = product[left_index + right_index].clone()
                + left_coefficient.clone() * right_coefficient.clone();
        }
    }
    Ok(product)
}

/// Discard verified high zero coefficients, declining an unresolved leading sign.
fn trim_real_polynomial(mut polynomial: Vec<Real>, policy: PredicatePolicy) -> Option<Vec<Real>> {
    while polynomial.len() > 1 {
        let trailing = polynomial.last()?;
        if let Some(trailing) = trailing.exact_rational_ref() {
            if trailing.is_zero() {
                polynomial.pop();
                continue;
            }
            break;
        }
        match compare_reals(trailing, &Real::zero(), policy).value()? {
            Ordering::Equal => {
                polynomial.pop();
            }
            Ordering::Less | Ordering::Greater => break,
        }
    }
    if polynomial.is_empty() {
        polynomial.push(Real::zero());
    }
    Some(polynomial)
}

/// Require nonempty storage with a rational payload for every coefficient.
fn has_exact_rational_coefficients(polynomial: &[Real]) -> bool {
    !polynomial.is_empty()
        && polynomial
            .iter()
            .all(|coefficient| coefficient.exact_rational_ref().is_some())
}

/// Test strict separation of the evaluated point or enclosure from the closed target. Touching bounds do not prune.
fn rational_evaluation_is_disjoint(
    evaluation: &AlgebraicRootRationalEvaluationReport,
    target: &AlgebraicPolynomialValueInterval,
    policy: PredicatePolicy,
) -> bool {
    let value_interval = match evaluation.status {
        AlgebraicRootRationalEvaluationStatus::EvaluatedExactRationalWitness
        | AlgebraicRootRationalEvaluationStatus::EvaluatedExactRealWitness => {
            evaluation.exact_value.as_ref().map(|value| (value, value))
        }
        AlgebraicRootRationalEvaluationStatus::IntervalEvaluated => evaluation
            .interval_value
            .as_ref()
            .map(|interval| (&interval.lower, &interval.upper)),
        _ => None,
    };
    value_interval.is_some_and(|(lower, upper)| {
        compare_reals(upper, &target.lower, policy).value() == Some(Ordering::Less)
            || compare_reals(lower, &target.upper, policy).value() == Some(Ordering::Greater)
    })
}

/// Translate a failed numerator or denominator construction while preserving evidence and work-limit failures.
fn polynomial_image_failure_status(
    status: AlgebraicRootPolynomialImageStatus,
    invalid_polynomial: AlgebraicRootRationalImageStatus,
    fallback: AlgebraicRootRationalImageStatus,
) -> AlgebraicRootRationalImageStatus {
    match status {
        AlgebraicRootPolynomialImageStatus::InvalidEvidence
        | AlgebraicRootPolynomialImageStatus::InvalidTransformedEvidence => {
            AlgebraicRootRationalImageStatus::InvalidTransformedEvidence
        }
        AlgebraicRootPolynomialImageStatus::UnsupportedScalarRepresentation => {
            AlgebraicRootRationalImageStatus::UnsupportedScalarRepresentation
        }
        AlgebraicRootPolynomialImageStatus::InvalidImagePolynomial => invalid_polynomial,
        AlgebraicRootPolynomialImageStatus::BudgetExhausted => {
            AlgebraicRootRationalImageStatus::BudgetExhausted
        }
        AlgebraicRootPolynomialImageStatus::StorageUnavailable => {
            AlgebraicRootRationalImageStatus::StorageUnavailable
        }
        AlgebraicRootPolynomialImageStatus::ImageIsolationFailed
        | AlgebraicRootPolynomialImageStatus::UnsupportedDegree
        | AlgebraicRootPolynomialImageStatus::Undecided => fallback,
        AlgebraicRootPolynomialImageStatus::Transformed => unreachable!("handled by caller"),
    }
}

/// Build and validate a linear point representation with the source row and interval identifiers.
fn exact_constant_representation(
    source: &AlgebraicRootRepresentation,
    value: Real,
    policy: PredicatePolicy,
) -> Result<AlgebraicRootRepresentation, std::collections::TryReserveError> {
    let mut representation = crate::algebraic::linear_point_carrier(source, value)?;
    representation.validation = validate_algebraic_root_representation(&representation, policy);
    Ok(representation)
}

#[derive(Default)]
/// Intermediate and selected root evidence attached to one rational-image outcome.
struct RationalImageArtifacts {
    /// Polynomial numerator construction when the fallback reached it.
    numerator_image: Option<AlgebraicRootPolynomialImageReport>,
    /// Polynomial denominator construction when the fallback reached it.
    denominator_image: Option<AlgebraicRootPolynomialImageReport>,
    /// Binary division report when the two component images were combined.
    quotient: Option<AlgebraicRootArithmeticReport>,
    /// Selected final image or failed evidence available for inspection.
    representation: Option<AlgebraicRootRepresentation>,
}

/// Preserve completed component evidence when copying or constructing the
/// final representation fails. Keep an invalid selection for diagnostics.
fn selected_image_report(
    numerator: &[Real],
    denominator: &[Real],
    evaluation: AlgebraicRootRationalEvaluationReport,
    mut artifacts: RationalImageArtifacts,
    selection: Result<AlgebraicRootRepresentation, AlgebraicRootRationalImageStatus>,
) -> AlgebraicRootRationalImageReport {
    let status = match selection {
        Ok(root) => {
            let valid = root.is_valid();
            artifacts.representation = Some(root);
            if valid {
                AlgebraicRootRationalImageStatus::Transformed
            } else {
                AlgebraicRootRationalImageStatus::InvalidTransformedEvidence
            }
        }
        Err(status) => status,
    };
    rational_image_report(status, numerator, denominator, evaluation, artifacts, None)
}

/// Keep completed component reports and the domain evaluation. If either
/// authored row cannot be copied, withhold both rows and the final image.
/// A denied work scope takes precedence over the copy failure.
fn rational_image_report(
    mut status: AlgebraicRootRationalImageStatus,
    numerator_coefficients: &[Real],
    denominator_coefficients: &[Real],
    evaluation: AlgebraicRootRationalEvaluationReport,
    mut artifacts: RationalImageArtifacts,
    mut message: Option<String>,
) -> AlgebraicRootRationalImageReport {
    let (numerator_coefficients, denominator_coefficients) = match copy_row(numerator_coefficients)
        .and_then(|numerator| {
            copy_row(denominator_coefficients).map(|denominator| (numerator, denominator))
        }) {
        Ok(rows) => rows,
        Err(_) => {
            status = AlgebraicRootRationalImageStatus::StorageUnavailable;
            artifacts.representation = None;
            message = None;
            (Vec::new(), Vec::new())
        }
    };
    if let Some(error) = crate::work_budget::exhaustion() {
        status = AlgebraicRootRationalImageStatus::BudgetExhausted;
        artifacts.representation = None;
        message = Some(error.to_string());
    }
    AlgebraicRootRationalImageReport {
        status,
        numerator_coefficients,
        denominator_coefficients,
        evaluation,
        numerator_image: artifacts.numerator_image,
        denominator_image: artifacts.denominator_image,
        quotient: artifacts.quotient,
        representation: artifacts.representation,
        message,
    }
}

#[cfg(test)]
#[path = "algebraic_rational_image/budget_tests.rs"]
mod budget_tests;

#[cfg(test)]
mod tests;
