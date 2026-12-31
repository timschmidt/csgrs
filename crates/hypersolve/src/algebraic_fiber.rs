//! Exact arithmetic and polynomial fibers over one selected algebraic root.
//!
//! A bivariate subresultant becomes a univariate fiber polynomial after one
//! parameter is fixed to an algebraic root α. Write K for the exact base
//! coefficient field. The specialized coefficients live in K(α), subject to
//! the available certified decisions on the base scalars. This module represents those
//! coefficients as reduced rational functions of the retained parameter and
//! runs an ordinary Sturm sequence in the fiber parameter. The construction
//! counts distinct roots, including roots of even multiplicity, without
//! sampling either algebraic value.

use std::{borrow::Cow, cell::RefCell, cmp::Ordering, collections::TryReserveError};

use triomphe::Arc;

mod refinement;
mod subresultant;
/// Keeps one selected field and its sign and Sturm data available across refinement requests.
///
pub use refinement::AlgebraicFiberRootRefiner;
/// Separates invalid source evidence, polynomial shape and order from undecided or denied work.
///
pub use subresultant::AlgebraicFiberSubresultantError;
/// Reduces a determinant modulo the retained base and fiber equations without projecting globally.
///
pub use subresultant::subresultant_in_algebraic_fiber;

use hyperlimit::{Certainty, PredicateOutcome, PredicatePolicy, compare_reals};
use hyperreal::{Real, RealSign, ZeroKnowledge};

use crate::algebraic::{
    AlgebraicRootAffineRelation, AlgebraicRootPolynomialEvaluationReport,
    AlgebraicRootPolynomialEvaluationStatus, AlgebraicRootRepresentation,
    evaluate_polynomial_at_algebraic_root, strict_root_payload_validity,
    validate_algebraic_root_representation,
};
use crate::bivariate_arithmetic::{trim_structural_leading_zeros, zero_power_row};
use crate::classification::UncertaintyReason;
use crate::curve_resultant::{
    BivariatePolynomial, CurveResultantParameter, fiber_coefficient_polynomials,
};
use crate::integer_interpolation::{
    array_row, rational_polynomial_inverse_modulo, rational_polynomial_product_modulo,
    rational_polynomial_remainder_modulo, reserved_row,
};
use crate::ordered_field_roots::{
    Boundary, OrderedFieldPolynomialContext, OrderedFieldRootIsolationConfig,
    OrderedFieldRootIsolationStatus, exact_interval, isolate_ordered_field_polynomial_roots,
};
use crate::policy_division::strict_exact_zero_for_storage;
use crate::represented_root::copy_represented_root;
use crate::resultant::{FiberNormScale, quotient_ring_fiber_resultant_polynomial};
use crate::root_isolation::{
    IsolatedRootInterval, IsolatedRootRefinementStatus, RootIsolationConfig, SturmError, copy_row,
    divide_for_proof, gcd_for_proof, polynomial_vanishes_at_owned_root,
    refine_isolated_univariate_polynomial_interval,
};

/// A strict arithmetic context for finite rational functions of one selected root.
///
/// Operations reuse the existing local-field reduction, division and sign
/// machinery. The context owns temporary sign/inverse/transport caches; retained values
/// own their selected-root evidence and reduced coefficients independently.
/// Finish a result before dropping the context to retain its latest root
/// refinement without retaining the calculation's temporary caches.
///
/// A refused residue row, certificate copy, shared owner or cache reservation returns
/// [`AlgebraicFieldError::StorageUnavailable`]. A retry can reuse earlier
/// certified signs and refinements. Allocations inside scalar operations
/// remain outside these checks.
pub struct AlgebraicField {
    /// Original admitted presentation used to identify operands made in this batch.
    source: Arc<AlgebraicRootRepresentation>,
    /// Mutable working modulus, isolator and coefficient proofs for its selected root.
    state: LocalAlgebraicField,
    /// Successful identity or affine substitutions from other admitted base presentations.
    transports: RefCell<Vec<SelectedParameterTransport>>,
}

/// Cached proof expressing another admitted parameter in the current base coordinate.
struct SelectedParameterTransport {
    /// Presentation whose coordinate is being substituted.
    source: Arc<AlgebraicRootRepresentation>,
    /// None is a certified identity; Some retains source = scale * base + offset.
    relation: Option<AlgebraicRootAffineRelation>,
}

/// An exact finite value in a selected algebraic field.
///
/// Its denominator has been proved nonzero at the selected root. A reducible
/// defining polynomial is allowed: the denominator need not be invertible on
/// every other root. Clones share the immutable coefficient and root payloads.
/// Equality compares stored representations, not arbitrary algebraic identities.
#[derive(Clone)]
pub struct AlgebraicFieldValue {
    /// Original presentation against which parameter transport is proved.
    source: Arc<AlgebraicRootRepresentation>,
    /// Selected-root evidence saved with this value, refreshed by finishing the batch.
    root: Arc<AlgebraicRootRepresentation>,
    /// Shared reduced numerator and optional nonvanishing denominator.
    element: Arc<LocalFieldElement>,
}

/// A construction or decision that could not be completed in a selected field.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum AlgebraicFieldError {
    /// The supplied root evidence did not replay strictly.
    InvalidEvidence,
    /// A rational-function denominator is zero at the selected root.
    DivisionByZero,
    /// An exact coefficient, sign, or selected-parameter transport could not be certified.
    Undecided,
    /// An enclosing resource limit or cancellation prevented completion.
    BudgetExhausted,
    /// A coefficient row, shared root or residue, proof table or cache could not be allocated.
    StorageUnavailable,
}

impl From<TryReserveError> for AlgebraicFieldError {
    /// Preserve a refused coefficient row or root certificate as a storage failure.
    fn from(_: TryReserveError) -> Self {
        Self::StorageUnavailable
    }
}

impl From<LocalFieldError> for AlgebraicFieldError {
    /// Expose denied work, zero denominators and invalid selections as distinct failures.
    fn from(error: LocalFieldError) -> Self {
        match error {
            LocalFieldError::InvalidEvidence | LocalFieldError::InvalidInterval => {
                Self::InvalidEvidence
            }
            LocalFieldError::DivisionByZero => Self::DivisionByZero,
            LocalFieldError::UnsupportedCoefficient | LocalFieldError::Undecided => Self::Undecided,
            LocalFieldError::StorageUnavailable => Self::StorageUnavailable,
            LocalFieldError::BudgetExhausted => Self::BudgetExhausted,
        }
    }
}

impl std::fmt::Debug for AlgebraicField {
    /// Report the working modulus degree without formatting its exact coefficients.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("AlgebraicField")
            .field("root_degree", &self.state.modulus().len().saturating_sub(1))
            .finish_non_exhaustive()
    }
}

impl std::fmt::Debug for AlgebraicFieldValue {
    /// Report the source and residue degrees without materializing the selected value.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("AlgebraicFieldValue")
            .field(
                "root_degree",
                &self.root.polynomial_coefficients.len().saturating_sub(1),
            )
            .field(
                "numerator_degree",
                &self.element.numerator.len().saturating_sub(1),
            )
            .field(
                "denominator_degree",
                &self
                    .element
                    .denominator
                    .as_ref()
                    .map(|p| p.len().saturating_sub(1)),
            )
            .finish_non_exhaustive()
    }
}

impl PartialEq for AlgebraicFieldValue {
    /// Compare the source and stored coefficient representations, including shared payloads.
    fn eq(&self, other: &Self) -> bool {
        (Arc::ptr_eq(&self.source, &other.source) || self.source == other.source)
            && (Arc::ptr_eq(&self.element, &other.element)
                || (self.element.numerator == other.element.numerator
                    && self.element.denominator == other.element.denominator))
    }
}

impl AlgebraicFieldValue {
    /// Returns the retained selected-root certificate, including refinement.
    pub fn selected_root(&self) -> &AlgebraicRootRepresentation {
        &self.root
    }

    /// Borrows the reduced numerator and optional denominator over exact `Real`
    /// coefficients, in ascending powers of the selected root.
    /// A missing denominator is the canonical representation of one.
    pub fn coefficients(&self) -> (&[Real], Option<&[Real]>) {
        (&self.element.numerator, self.element.denominator.as_deref())
    }

    /// Borrows a parameter-independent exact value when already normalized.
    pub fn exact_value(&self) -> Option<&Real> {
        if self.element.denominator.is_none() && self.element.numerator.len() == 1 {
            self.element.numerator.first()
        } else {
            None
        }
    }
}

/// Keep a certificate or residue alive across field batches. The owner
/// needs its own allocation even when all coefficient rows already exist.
fn share<T>(value: T) -> Result<Arc<T>, AlgebraicFieldError> {
    Arc::try_new(value).map_err(|_| AlgebraicFieldError::StorageUnavailable)
}

impl AlgebraicField {
    /// Replays a selected-root payload and starts a strict arithmetic batch.
    /// Rechecks point membership or the interval's unique owned root.
    pub fn new(root: &AlgebraicRootRepresentation) -> Result<Self, AlgebraicFieldError> {
        Ok(Self {
            source: share(copy_represented_root(root)?)?,
            state: LocalAlgebraicField::new(root, PredicatePolicy::STRICT)?,
            transports: RefCell::new(Vec::new()),
        })
    }

    /// Starts a new batch from an owned, already-admitted value's certificate.
    /// Shares the source and copies the working root, including its saved
    /// interval and validation message. A refused copy returns
    /// [`AlgebraicFieldError::StorageUnavailable`] and leaves the value usable.
    /// The new batch starts with empty arithmetic caches.
    pub fn from_value(value: &AlgebraicFieldValue) -> Result<Self, AlgebraicFieldError> {
        Ok(Self {
            source: value.source.clone(),
            state: LocalAlgebraicField::from_validated_root(&value.root, PredicatePolicy::STRICT)?,
            transports: RefCell::new(Vec::new()),
        })
    }

    /// Returns the current selected-root presentation and certified interval.
    pub fn selected_root(&self) -> &AlgebraicRootRepresentation {
        &self.state.root
    }

    /// Attach a new residue to the original certificate. Only allocate
    /// a shared owner once both rows fit the current modulus.
    fn owned(
        &self,
        element: LocalFieldElement,
    ) -> Result<AlgebraicFieldValue, AlgebraicFieldError> {
        Ok(AlgebraicFieldValue {
            source: self.source.clone(),
            root: self.source.clone(),
            element: self.retain_element(element)?,
        })
    }

    /// Reuse a proved substitution, or establish equality or an affine relation to the foreign parameter under strict policy.
    /// Poll the active scope before consulting a cached relation and before
    /// retaining a new one. A refused proof leaves the cache unchanged.
    /// Only a completed search without a certificate permits trying another presentation.
    fn parameter_transport(
        &self,
        root: &AlgebraicRootRepresentation,
    ) -> Result<Option<AlgebraicRootAffineRelation>, AlgebraicFieldError> {
        crate::work_budget::check_work().map_err(|_| AlgebraicFieldError::BudgetExhausted)?;
        if self.source.as_ref() == root {
            return Ok(None);
        }
        if let Some(transport) = self
            .transports
            .borrow()
            .iter()
            .find(|transport| transport.source.as_ref() == root)
        {
            return Ok(transport.relation.clone());
        }
        let comparison = crate::algebraic::compare_algebraic_root_representations_by_difference(
            &self.state.root,
            root,
            crate::algebraic::AlgebraicRootRefinementComparisonConfig {
                policy: PredicatePolicy::STRICT,
                ..crate::algebraic::AlgebraicRootRefinementComparisonConfig::default()
            },
        );
        use crate::algebraic::{
            AlgebraicRootComparisonStatus as Status, algebraic_root_affine_relation,
        };
        let relation = match comparison.comparison.status {
            Status::InvalidEvidence => return Err(AlgebraicFieldError::InvalidEvidence),
            Status::StorageUnavailable => return Err(AlgebraicFieldError::StorageUnavailable),
            Status::BudgetExhausted => return Err(AlgebraicFieldError::BudgetExhausted),
            Status::Compared | Status::SameRepresentation
                if comparison.comparison.ordering == Some(Ordering::Equal) =>
            {
                None
            }
            _ => {
                // Local division can remove factors. Try the original presentation first.
                let infer = |source| {
                    algebraic_root_affine_relation(source, root).map_err(|reason| match reason {
                        UncertaintyReason::StorageUnavailable => {
                            AlgebraicFieldError::StorageUnavailable
                        }
                        UncertaintyReason::BudgetExhausted => AlgebraicFieldError::BudgetExhausted,
                        _ => AlgebraicFieldError::Undecided,
                    })
                };
                let mut relation = infer(&self.source)?;
                if relation.is_none() && self.state.root != *self.source {
                    relation = infer(&self.state.root)?;
                }
                Some(relation.ok_or(AlgebraicFieldError::Undecided)?)
            }
        };
        self.cache_transport(share(copy_represented_root(root)?)?, relation.clone())?;
        Ok(relation)
    }

    /// Retain only completed identities and affine proofs. A failed table
    /// reservation adds no entry. The source already has a shared owner.
    fn cache_transport(
        &self,
        source: Arc<AlgebraicRootRepresentation>,
        relation: Option<AlgebraicRootAffineRelation>,
    ) -> Result<(), AlgebraicFieldError> {
        crate::work_budget::check_work().map_err(|_| AlgebraicFieldError::BudgetExhausted)?;
        let mut transports = self.transports.borrow_mut();
        transports
            .try_reserve(1)
            .map_err(|_| AlgebraicFieldError::StorageUnavailable)?;
        transports.push(SelectedParameterTransport { source, relation });
        Ok(())
    }

    /// Evaluate a foreign power-basis polynomial at the affine generator by reduced Horner steps.
    fn substitute_parameter(
        &self,
        coefficients: &[Real],
        relation: &AlgebraicRootAffineRelation,
    ) -> Result<Vec<Real>, AlgebraicFieldError> {
        let Some((leading, remaining)) = coefficients.split_last() else {
            return Ok(array_row([Real::zero()])?);
        };
        let linear = [relation.offset.clone(), relation.scale.clone()];
        let mut result = array_row([leading.clone()])?;
        // Horner substitution reduces after every step instead of constructing
        // unreduced powers of the affine map or a nested scalar expression.
        for coefficient in remaining.iter().rev() {
            result = self.state.multiply_polynomials(&result, &linear)?;
            result =
                self.state
                    .add_polynomials(&result, std::slice::from_ref(coefficient), false)?;
        }
        Ok(result)
    }

    /// Borrow independent or identically based values. Apply a proved affine substitution to both parts of a foreign quotient.
    fn operand<'a>(
        &self,
        value: &'a AlgebraicFieldValue,
    ) -> Result<Cow<'a, LocalFieldElement>, AlgebraicFieldError> {
        if value.exact_value().is_some() || Arc::ptr_eq(&self.source, &value.source) {
            return Ok(Cow::Borrowed(&value.element));
        }
        let relation = self.parameter_transport(&value.source).or_else(|error| {
            if error != AlgebraicFieldError::Undecided || Arc::ptr_eq(&value.root, &value.source) {
                return Err(error);
            }
            let relation = self.parameter_transport(&value.root)?;
            // An owned value proves that its refined/factored root still names
            // the original parameter. Retain the successful transport for that
            // presentation too, avoiding another failed inference on reuse.
            self.cache_transport(value.source.clone(), relation.clone())?;
            Ok(relation)
        })?;
        let Some(relation) = relation else {
            return Ok(Cow::Borrowed(&value.element));
        };
        Ok(Cow::Owned(LocalFieldElement {
            numerator: self.substitute_parameter(&value.element.numerator, &relation)?,
            denominator: value
                .element
                .denominator
                .as_ref()
                .map(|d| self.substitute_parameter(d, &relation))
                .transpose()?
                .and_then(|d| self.state.canonical_denominator(d)),
        }))
    }

    /// A shortened modulus can leave a previously reduced numerator
    /// or denominator with degree at least that of the new modulus.
    fn needs_reduction(&self, element: &LocalFieldElement) -> bool {
        let modulus_len = self.state.modulus().len();
        element.numerator.len() >= modulus_len
            || element
                .denominator
                .as_ref()
                .is_some_and(|d| d.len() >= modulus_len)
    }

    /// Reuse owned rows when reducing against a shorter modulus. A failed
    /// reduction or owner allocation cannot publish a partial quotient.
    fn retain_element(
        &self,
        mut element: LocalFieldElement,
    ) -> Result<Arc<LocalFieldElement>, AlgebraicFieldError> {
        if self.needs_reduction(&element) {
            element.numerator = self.state.reduce(element.numerator)?;
            element.denominator = element
                .denominator
                .map(|d| self.state.reduce(d))
                .transpose()?
                .and_then(|d| self.state.canonical_denominator(d));
        }
        share(element)
    }

    /// Embed an exact scalar with implicit unit denominator. A refused
    /// one-entry numerator or shared owner returns [`AlgebraicFieldError::StorageUnavailable`].
    pub fn constant(&self, value: Real) -> Result<AlgebraicFieldValue, AlgebraicFieldError> {
        self.owned(LocalFieldElement::constant(value)?)
    }

    /// Retains a rational function after reducing and proving its denominator
    /// nonzero at this selected root. A foreign parameter is substituted only
    /// after strict identity or affine-image replay selects that exact root.
    /// Sharing a polynomial is insufficient. In particular, zero over zero is rejected.
    /// A refused comparison, affine proof, transport table, integer scratch
    /// row, inverse cache entry, shared owner or reduced coefficient row returns
    /// [`AlgebraicFieldError::StorageUnavailable`]. A denied transport,
    /// including reuse under a cancelled scope, returns
    /// [`AlgebraicFieldError::BudgetExhausted`]. Retry on the same field
    /// after leaving the exhausted scope.
    pub fn rational_function(
        &mut self,
        parameter: &AlgebraicRootRepresentation,
        numerator: Vec<Real>,
        denominator: Vec<Real>,
    ) -> Result<AlgebraicFieldValue, AlgebraicFieldError> {
        let (numerator, denominator) = match self.parameter_transport(parameter)? {
            Some(relation) => (
                self.substitute_parameter(&numerator, &relation)?,
                self.substitute_parameter(&denominator, &relation)?,
            ),
            None => (numerator, denominator),
        };
        let numerator = LocalFieldElement::from_polynomial(numerator, &self.state)?;
        let denominator = LocalFieldElement::from_polynomial(denominator, &self.state)?;
        if denominator.is_zero(&mut self.state)? {
            return Err(AlgebraicFieldError::DivisionByZero);
        }
        if denominator.numerator == [Real::one()]
            || local_field_element_is_structurally_zero(&numerator)
        {
            return self.owned(numerator);
        }
        let value = numerator.divide_after_nonzero(&denominator, &mut self.state)?;
        self.owned(value)
    }

    /// Adds two values after certifying any required selected-parameter transport.
    /// Parameter-independent exact constants can come from any admitted field.
    pub fn add(
        &self,
        first: &AlgebraicFieldValue,
        second: &AlgebraicFieldValue,
    ) -> Result<AlgebraicFieldValue, AlgebraicFieldError> {
        self.owned(
            self.operand(first)?
                .add(self.operand(second)?.as_ref(), &self.state)?,
        )
    }
    /// Subtracts two values after certifying any required selected-parameter transport.
    pub fn subtract(
        &self,
        first: &AlgebraicFieldValue,
        second: &AlgebraicFieldValue,
    ) -> Result<AlgebraicFieldValue, AlgebraicFieldError> {
        self.owned(
            self.operand(first)?
                .subtract(self.operand(second)?.as_ref(), &self.state)?,
        )
    }
    /// Multiplies and reduces two values in this selected field.
    pub fn multiply(
        &self,
        first: &AlgebraicFieldValue,
        second: &AlgebraicFieldValue,
    ) -> Result<AlgebraicFieldValue, AlgebraicFieldError> {
        self.owned(
            self.operand(first)?
                .multiply(self.operand(second)?.as_ref(), &self.state)?,
        )
    }
    /// Divides after proving the divisor nonzero at the selected root.
    /// If no global inverse is certified, retain the proved local denominator.
    /// Failure to reserve an inverse, cache entry or product row returns
    /// [`AlgebraicFieldError::StorageUnavailable`]. The field can retry.
    pub fn divide(
        &mut self,
        first: &AlgebraicFieldValue,
        second: &AlgebraicFieldValue,
    ) -> Result<AlgebraicFieldValue, AlgebraicFieldError> {
        let first = self.operand(first)?;
        let second = self.operand(second)?;
        let value = first.divide(&second, &mut self.state)?;
        self.owned(value)
    }
    /// Raise a compatible value to a nonnegative power by repeated squaring.
    /// Even exponent zero checks the operand before returning one, including
    /// for a zero base. Refused residue storage stops before publishing a power.
    pub fn pow(
        &self,
        value: &AlgebraicFieldValue,
        mut power: usize,
    ) -> Result<AlgebraicFieldValue, AlgebraicFieldError> {
        let mut factor = self.operand(value)?;
        let mut result = LocalFieldElement::constant(Real::one())?;
        while power != 0 {
            if power & 1 != 0 {
                result = result.multiply(&factor, &self.state)?;
            }
            power >>= 1;
            if power != 0 {
                factor = Cow::Owned(factor.multiply(&factor, &self.state)?);
            }
        }
        self.owned(result)
    }
    /// Certifies a value's sign, sharing refinement within this arithmetic batch.
    pub fn sign(&mut self, value: &AlgebraicFieldValue) -> Result<Ordering, AlgebraicFieldError> {
        Ok(self.operand(value)?.sign(&mut self.state)?)
    }
    /// Retains the result and the latest selected-root certificate, releasing
    /// the temporary arithmetic and sign caches with this context. Older values
    /// are reduced again when the context has removed foreign modulus factors.
    /// Reuse unchanged owners. A transported or reduced element and a
    /// changed root each need new storage. On refusal the batch is consumed.
    /// Retry from a saved value with [`Self::from_value`].
    pub fn finish(
        self,
        mut value: AlgebraicFieldValue,
    ) -> Result<AlgebraicFieldValue, AlgebraicFieldError> {
        match self.operand(&value)? {
            Cow::Owned(element) => value.element = self.retain_element(element)?,
            Cow::Borrowed(element) if self.needs_reduction(element) => {
                value.element = self.retain_element(element.copy_coefficients()?)?;
            }
            Cow::Borrowed(_) => {}
        }
        value.source = self.source;
        value.root = if self.state.root == *value.source {
            value.source.clone()
        } else {
            share(self.state.root)?
        };
        Ok(value)
    }
}

/// Speculative interval rounds before consulting the exact sign fallback for general coefficients.
const LOCAL_FIELD_INTERVAL_SIGN_REFINEMENT_ROUNDS: usize = 8;

/// Final status for an algebraic-parameter fiber root count.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum AlgebraicFiberRootCountStatus {
    /// The number of distinct roots under the requested endpoint convention was certified.
    Counted,
    /// Every specialized fiber coefficient vanishes at the retained root.
    IdenticallyZeroFiber,
    /// A fiber root lies exactly on an interval endpoint, where this bounded
    /// open-interval contract intentionally does not choose ownership.
    EndpointRoot,
    /// The retained algebraic-root representation is invalid.
    InvalidEvidence,
    /// The requested fiber interval is empty or reversed.
    InvalidInterval,
    /// A coefficient could not be represented by the exact `Real` local-field
    /// package.
    UnsupportedCoefficient,
    /// Exact arithmetic or a predicate did not complete.
    Undecided,
    /// An enclosing resource limit or cancellation prevented completion.
    BudgetExhausted,
    /// A coefficient row, proof table or inverse or transport cache entry could not be reserved.
    StorageUnavailable,
}

/// Exact report for counting roots of a bivariate polynomial fiber.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct AlgebraicFiberRootCountReport {
    /// Final root-count status.
    pub status: AlgebraicFiberRootCountStatus,
    /// Certified number of distinct roots when `status == Counted`.
    pub distinct_root_count: Option<usize>,
    /// Reported Sturm chain length. Direct singleton evaluation reports zero; the
    /// nonzero constant shortcut on a positive-width interval reports one.
    pub sturm_sequence_length: usize,
    /// Exact bisection steps used to refine the retained root while signing
    /// local-field coefficients.
    pub retained_refinement_steps: usize,
    /// Weakest predicate certainty consumed by decisions visible to this
    /// package.
    pub certainty: Certainty,
    /// Compact diagnostic reason for a non-counted result.
    pub message: Option<&'static str>,
}

/// Final status for exact diagonal-root deflation in one algebraic fiber.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum AlgebraicFiberDiagonalDeflationStatus {
    /// One or more copies of `fiber_parameter - retained_parameter` were
    /// removed in the selected local field.
    Deflated,
    /// The selected diagonal value is not a root of the specialized fiber.
    NotARoot,
    /// Every specialized fiber coefficient vanishes at the retained root.
    IdenticallyZeroFiber,
    /// The retained algebraic-root representation is invalid.
    InvalidEvidence,
    /// The residual coefficient quotient could not be exported as a bivariate polynomial.
    UnsupportedCoefficient,
    /// Exact local-field arithmetic or a predicate did not complete.
    Undecided,
    /// An enclosing resource limit or cancellation prevented completion.
    BudgetExhausted,
    /// A proof, specialization, division or export row could not be
    /// reserved. The report has zero multiplicity and no residual.
    StorageUnavailable,
}

/// Exact residual after removing a known correlated diagonal fiber root.
#[derive(Clone, Debug, PartialEq)]
pub struct AlgebraicFiberDiagonalDeflationReport {
    /// Final construction status.
    pub status: AlgebraicFiberDiagonalDeflationStatus,
    /// Exact multiplicity removed from the selected fiber.
    pub multiplicity: usize,
    /// Fiber polynomial reduced modulo the retained root's defining
    /// polynomial after maximal diagonal deflation.
    pub reduced_polynomial: Option<BivariatePolynomial>,
    /// Weakest predicate certainty consumed by the local-field zero tests.
    pub certainty: Certainty,
}

/// Final status for reducing a rational function modulo one algebraic fiber.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum AlgebraicFiberRationalReductionStatus {
    /// The quotient is independent of the fiber parameter and was retained as
    /// one exact rational function of the algebraic base parameter.
    ReducedToRetainedField,
    /// The selected fiber parameter remains essential after exact reduction.
    FiberDependent,
    /// Every coefficient of the specialized fiber equation vanishes.
    IdenticallyZeroFiber,
    /// The specialized fiber equation is a nonzero constant and has no root.
    ConstantNonzeroFiber,
    /// The rational denominator vanishes throughout the fiber quotient ring.
    ZeroDenominator,
    /// The retained algebraic-root representation is invalid.
    InvalidEvidence,
    /// A coefficient could not be represented by the exact local-field package.
    UnsupportedCoefficient,
    /// Exact local-field arithmetic or a predicate did not complete.
    Undecided,
    /// An enclosing resource limit or cancellation prevented completion.
    BudgetExhausted,
    /// A coefficient row, proof table or inverse or transport cache entry could not be reserved.
    StorageUnavailable,
}

/// Exact retained-field value of a rational function on one algebraic fiber.
///
/// When `status == ReducedToRetainedField`, the represented value is
/// `numerator_coefficients(alpha) / denominator_coefficients(alpha)`. Both
/// polynomials are reduced modulo the defining polynomial of `alpha`.
#[derive(Clone, Debug, PartialEq)]
pub struct AlgebraicFiberRationalReductionReport {
    /// Final reduction status.
    pub status: AlgebraicFiberRationalReductionStatus,
    /// Numerator in ascending powers of the retained algebraic parameter.
    pub numerator_coefficients: Vec<Real>,
    /// Nonzero denominator in ascending powers of the retained parameter.
    pub denominator_coefficients: Vec<Real>,
    /// Weakest predicate certainty consumed by local-field identities.
    pub certainty: Certainty,
}

/// Outcome of eliminating the fiber variable from a polynomial relation or rational map.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum AlgebraicFiberPolynomialImageProjectionStatus {
    /// The requested relation over the selected base, or the requested global eliminant, was constructed.
    Constructed,
    /// Every coefficient of the specialized fiber equation vanishes.
    IdenticallyZeroFiber,
    /// The specialized fiber equation is a nonzero constant and has no root.
    ConstantNonzeroFiber,
    /// The image relation is identically zero.
    IdenticallyZeroImageRelation,
    /// The retained algebraic-root representation is invalid.
    InvalidEvidence,
    /// A coefficient could not be represented by the exact local-field package.
    UnsupportedCoefficient,
    /// One explicitly bounded quotient-ring dimension was exceeded.
    DegreeLimitExceeded,
    /// Exact arithmetic or a predicate did not complete.
    Undecided,
    /// The enclosing operation declined required promotion or refinement work.
    BudgetExhausted,
    /// A checked input, proof, transport, elimination or output table
    /// could not be reserved. A completed local relation can remain available
    /// when global elimination fails. Failure to export that relation
    /// leaves both the relation and global coefficients absent.
    StorageUnavailable,
}

/// Image equations obtained by eliminating the fiber variable at a selected base root.
/// The projection includes candidate images from the residual source fiber. Selecting
/// one real image requires the source root, its domain and any denominator or branch guards.
///
/// On success, [`project_algebraic_fiber_polynomial_image`] returns the global image
/// polynomial and its retained relation. [`project_algebraic_fiber_polynomial_image_relation`]
/// and [`project_algebraic_fiber_rational_image_relation`] stop at the retained relation.
/// They leave `coefficients` empty even on success. If a global norm
/// fails, a retained relation still describes local candidates subject
/// to the same factor and branch checks. Always inspect `status` before
/// consuming a global polynomial. A denied work scope clears both outputs.
/// Checked table reservations do not bound scalar and field arithmetic.
#[derive(Clone, Debug, PartialEq)]
pub struct AlgebraicFiberPolynomialImageProjectionReport {
    /// Final projection status.
    pub status: AlgebraicFiberPolynomialImageProjectionStatus,
    /// Global image eliminant in ascending powers, populated on successful global projection.
    pub coefficients: Vec<Real>,
    /// Exact image relation retained over the selected base parameter.
    ///
    /// `retained_relation.coefficients[first_power][second_power]` names the
    /// retained base parameter and image parameter respectively. This
    /// relation is the primitive local norm before the final norm through the
    /// retained parameter's defining polynomial. It can therefore be
    /// available even when construction of the larger global eliminant is
    /// declined.
    pub retained_relation: Option<BivariatePolynomial>,
    /// Source-fiber factor on which the complete image relation vanishes.
    ///
    /// The factor uses the same retained/fiber axis order as
    /// `fiber_equation`. It is removed before the residual image norm is
    /// constructed. A caller must test whether its specifically selected
    /// source root belongs to this factor before using the residual image;
    /// membership makes the polynomial image equation vanish for every image coordinate.
    /// For a rational map this is a common numerator/denominator zero where the
    /// authored map is undefined. Factor coefficients may carry a nonzero scale
    /// in the selected base field.
    pub identically_zero_fiber_factor: Option<BivariatePolynomial>,
    /// Degree of the specialized source fiber before saturation, or zero before degree discovery.
    pub fiber_degree: usize,
    /// Source degree times the image-variable degree of the specialized relation, before saturation.
    /// Zero before this bound is computed and `usize::MAX` on multiplication overflow.
    pub image_degree_bound: usize,
    /// Weakest predicate certainty consumed by visible decisions.
    pub certainty: Certainty,
}

/// Degree limits for the quotient-ring construction. Coefficient sizes and total work have separate costs.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct AlgebraicFiberPolynomialImageProjectionConfig {
    /// Maximum degree of the selected local fiber in its fiber parameter.
    pub max_fiber_degree: usize,
    /// Maximum degree of the retained base-root carrier.
    pub max_retained_degree: usize,
    /// Maximum source-fiber degree times image-relation degree.
    pub max_image_degree_bound: usize,
}

/// Final status for quotient-ring projection of one algebraic fiber.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum AlgebraicFiberProjectionStatus {
    /// The exact fiber polynomial was projected, preserving its roots up to nonzero scale.
    Constructed,
    /// The retained algebraic-root representation is invalid.
    InvalidEvidence,
    /// The residual coefficient quotient could not be exported as a bivariate polynomial.
    UnsupportedCoefficient,
    /// The retained polynomial requires a larger quotient matrix than the caller admitted.
    DegreeLimitExceeded {
        /// Degree of the supplied defining polynomial after selection validation.
        degree: usize,
        /// Largest admitted quotient matrix dimension.
        limit: usize,
    },
    /// The bounded quotient-ring determinant construction did not complete.
    Undecided,
    /// The enclosing operation declined this algebraic projection.
    BudgetExhausted,
    /// A proof row, tensor row or quotient matrix could not be reserved. No
    /// coefficients are published. The original inputs remain reusable.
    StorageUnavailable,
}

/// Projection polynomial over the input coefficient domain for one algebraic fiber.
#[derive(Clone, Debug, PartialEq)]
pub struct AlgebraicFiberProjectionReport {
    /// Final construction status.
    pub status: AlgebraicFiberProjectionStatus,
    /// Resultant coefficients in ascending powers of the fiber parameter.
    pub coefficients: Vec<Real>,
}

/// Final status for exact isolation inside one selected algebraic fiber.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum AlgebraicFiberRootIsolationStatus {
    /// Every distinct fiber root in the requested interval was isolated.
    Isolated,
    /// The selected fiber has no root in the requested interval.
    NoRoots,
    /// Every specialized fiber coefficient vanishes at the selected root.
    IdenticallyZeroFiber,
    /// The retained algebraic-root representation is invalid.
    InvalidEvidence,
    /// The requested fiber interval is empty or reversed.
    InvalidInterval,
    /// Exact `Real` coefficients or endpoints could not be consumed.
    UnsupportedCoefficient,
    /// Root separation exceeded the caller's subdivision budget.
    DepthLimit,
    /// Exact local-field arithmetic or a predicate did not complete.
    Undecided,
    /// The enclosing operation budget recorded a denial before or during isolation.
    BudgetExhausted,
    /// A coefficient row, proof table or inverse or transport cache entry could not be reserved.
    StorageUnavailable,
}

/// Bounded subdivision controls for selected-fiber root isolation.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct AlgebraicFiberRootIsolationConfig {
    /// Maximum dyadic subdivision depth used to separate distinct roots.
    pub max_subdivision_depth: usize,
    /// Additional dyadic refinements applied after an interval owns one root.
    pub refinement_steps: usize,
}

impl Default for AlgebraicFiberRootIsolationConfig {
    /// Allow 128 separation levels and request eight further bisections per isolated root.
    fn default() -> Self {
        Self {
            max_subdivision_depth: 128,
            refinement_steps: 8,
        }
    }
}

/// Exact selected-fiber root isolators and construction evidence.
#[derive(Clone, Debug, PartialEq)]
pub struct AlgebraicFiberRootIsolationReport {
    /// Final isolation status.
    pub status: AlgebraicFiberRootIsolationStatus,
    /// Ordered singleton intervals, including exact rational witnesses.
    pub intervals: Vec<IsolatedRootInterval>,
    /// Length of the last local-field Sturm sequence built.
    pub sturm_sequence_length: usize,
    /// Dyadic subdivisions performed across all restarts.
    pub subdivision_steps: usize,
    /// Exact bisections used while signing retained-field coefficients.
    pub retained_refinement_steps: usize,
    /// Weakest predicate certainty consumed by visible decisions.
    pub certainty: Certainty,
    /// Compact diagnostic reason for an incomplete report.
    pub message: Option<&'static str>,
}

/// Count distinct roots of one exact bivariate fiber over a represented root.
///
/// `retained_parameter` selects the parameter represented by `retained_root`;
/// the opposite parameter is counted in `(fiber_lower, fiber_upper)`. All
/// polynomial and endpoint values are exact [`Real`] scalars. Coefficients of the
/// specialized fiber are represented as fractions in the local field at the
/// selected root, reduced modulo its defining polynomial after every
/// operation. Sturm's theorem then counts distinct roots, so an isolated root
/// of even multiplicity is retained instead of being missed by an endpoint
/// sign-change test. A refused derivative or specialized subresultant row
/// leaves the count absent with status `StorageUnavailable`.
pub fn count_bivariate_fiber_roots_at_algebraic_parameter(
    polynomial: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    retained_root: &AlgebraicRootRepresentation,
    fiber_lower: &Real,
    fiber_upper: &Real,
    policy: PredicatePolicy,
) -> AlgebraicFiberRootCountReport {
    count_bivariate_fiber_system_roots(
        &[polynomial],
        retained_parameter,
        retained_root,
        fiber_lower,
        fiber_upper,
        FiberIntervalEndpoints::RejectRoots,
        policy,
    )
}

/// Count distinct roots in several open intervals of one algebraic fiber.
///
/// This is the amortized counterpart to
/// [`count_bivariate_fiber_roots_at_algebraic_parameter`]. The bivariate
/// polynomial is specialized once, one local-field Sturm sequence is built,
/// and coefficient signs learned while evaluating one interval are reused by
/// the remaining intervals. Reports retain the input order and preserve the
/// ordinary per-interval endpoint and validation statuses.
///
/// The intervals need not be disjoint or sorted. An empty batch
/// yields an empty vector without constructing the local field.
///
/// # Errors
///
/// Failure to reserve the reports or the initial Sturm cache returns
/// [`TryReserveError`]. Once counting starts, check each report. Failure
/// to store another distinct endpoint leaves its interval uncounted
/// with [`AlgebraicFiberRootCountStatus::StorageUnavailable`]. Earlier
/// reports remain valid. These checks cover table slots, not scalar payloads.
pub fn count_bivariate_fiber_roots_at_algebraic_parameter_intervals(
    polynomial: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    retained_root: &AlgebraicRootRepresentation,
    fiber_intervals: &[(&Real, &Real)],
    policy: PredicatePolicy,
) -> Result<Vec<AlgebraicFiberRootCountReport>, TryReserveError> {
    let mut reports = reserved_row(fiber_intervals.len())?;
    if fiber_intervals.is_empty() {
        return Ok(reports);
    }
    let mut field = match LocalAlgebraicField::new(retained_root, policy) {
        Ok(field) => field,
        Err(error) => {
            reports.resize(
                fiber_intervals.len(),
                fiber_root_count_error_report(error, 0, 0, Certainty::Exact),
            );
            return Ok(reports);
        }
    };
    let kernel = match local_fiber_polynomial(polynomial, retained_parameter, &mut field)
        .and_then(|first| prepare_local_open_interval_root_count(first, &mut field))
    {
        Ok(kernel) => kernel,
        Err(error) => {
            reports.resize(
                fiber_intervals.len(),
                fiber_root_count_error_report(error, 0, field.refinement_steps, field.certainty),
            );
            return Ok(reports);
        }
    };
    // Adjacent cells use n+1 boundaries. Disjoint intervals can
    // demand up to 2n, so check each new entry even after reserving.
    let mut sturm_boundary_cache = match &kernel {
        LocalOpenIntervalRootCount::Sturm(_) => reserved_row(fiber_intervals.len() + 1)?,
        _ => Vec::new(),
    };

    let counts = fiber_intervals.iter().map(|(fiber_lower, fiber_upper)| {
        match field.compare(fiber_lower, fiber_upper) {
            Ok(Ordering::Less) => {}
            Ok(Ordering::Equal | Ordering::Greater) => {
                return fiber_root_count_error_report(
                    LocalFieldError::InvalidInterval,
                    kernel.sequence_length(),
                    field.refinement_steps,
                    field.certainty,
                );
            }
            Err(error) => {
                return fiber_root_count_error_report(
                    error,
                    kernel.sequence_length(),
                    field.refinement_steps,
                    field.certainty,
                );
            }
        }
        let outcome = match &kernel {
            LocalOpenIntervalRootCount::IdenticallyZeroFiber => {
                Ok(LocalRootCountOutcome::IdenticallyZeroFiber)
            }
            LocalOpenIntervalRootCount::Constant => Ok(LocalRootCountOutcome::Counted {
                count: 0,
                sequence_length: 1,
            }),
            LocalOpenIntervalRootCount::Sturm(sequence) => {
                // Match the single-interval endpoint/error order. Once the
                // lower boundary decides the report, evaluating the upper
                // boundary can only add irrelevant work and refinement.
                let lower = match cached_local_sturm_boundary_variations(
                    &mut sturm_boundary_cache,
                    sequence,
                    fiber_lower,
                    &mut field,
                ) {
                    Ok(Some(lower)) => lower,
                    Ok(None) => {
                        return fiber_root_count_outcome_report(
                            Ok(LocalRootCountOutcome::EndpointRoot {
                                sequence_length: sequence.len(),
                            }),
                            &field,
                        );
                    }
                    Err(error) => {
                        return fiber_root_count_outcome_report(Err(error), &field);
                    }
                };
                match cached_local_sturm_boundary_variations(
                    &mut sturm_boundary_cache,
                    sequence,
                    fiber_upper,
                    &mut field,
                ) {
                    Ok(Some(upper)) => lower
                        .checked_sub(upper)
                        .map(|count| LocalRootCountOutcome::Counted {
                            count,
                            sequence_length: sequence.len(),
                        })
                        .ok_or(LocalFieldError::Undecided),
                    Ok(None) => Ok(LocalRootCountOutcome::EndpointRoot {
                        sequence_length: sequence.len(),
                    }),
                    Err(error) => Err(error),
                }
            }
        };
        fiber_root_count_outcome_report(outcome, &field)
    });
    reports.extend(counts);
    Ok(reports)
}

/// Count distinct roots in one closed exact bivariate fiber interval.
///
/// This is the endpoint-owning counterpart to
/// [`count_bivariate_fiber_roots_at_algebraic_parameter`]. Roots at
/// either bound are deflated exactly in the local algebraic field and counted
/// once regardless of multiplicity. It is intended for callers that already
/// own both interval endpoints and therefore do not need a half-open topology
/// convention. Equal bounds select one point. A nonzero fiber contributes
/// either zero or one distinct root there. A vanishing fiber retains its
/// separate identity status even on that point.
pub fn count_bivariate_fiber_roots_at_algebraic_parameter_closed(
    polynomial: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    retained_root: &AlgebraicRootRepresentation,
    fiber_lower: &Real,
    fiber_upper: &Real,
    policy: PredicatePolicy,
) -> AlgebraicFiberRootCountReport {
    count_bivariate_fiber_system_roots(
        &[polynomial],
        retained_parameter,
        retained_root,
        fiber_lower,
        fiber_upper,
        FiberIntervalEndpoints::IncludeRoots,
        policy,
    )
}

/// Isolate every distinct root in one selected algebraic fiber interval.
///
/// The fiber is specialized once in `K(α)`. Exact Bernstein subdivision
/// isolates simple roots without local-field division; rational roots
/// encountered at endpoints or subdivision points are deflated exactly and
/// retained as represented witnesses. A local-field Sturm sequence is reserved
/// for inseparable or repeated roots that do not reach a unit Bernstein
/// variation. After deflation, retain each exact cut between its original
/// neighbors. Left-first traversal emits intervals in parameter order without
/// a separate scalar sort. No primitive element or floating approximation is constructed.
#[allow(clippy::too_many_arguments)]
pub fn isolate_bivariate_fiber_roots_at_algebraic_parameter(
    polynomial: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    retained_root: &AlgebraicRootRepresentation,
    fiber_lower: &Real,
    fiber_upper: &Real,
    config: AlgebraicFiberRootIsolationConfig,
    policy: PredicatePolicy,
) -> AlgebraicFiberRootIsolationReport {
    let error_report = |status, certainty, message| AlgebraicFiberRootIsolationReport {
        status,
        intervals: Vec::new(),
        sturm_sequence_length: 0,
        subdivision_steps: 0,
        retained_refinement_steps: 0,
        certainty,
        message: Some(message),
    };
    let mut field = match LocalAlgebraicField::new(retained_root, policy) {
        Ok(field) => field,
        Err(error) => return fiber_root_isolation_error_report(error, Certainty::Exact),
    };
    match field.compare(fiber_lower, fiber_upper) {
        Ok(Ordering::Less) => {}
        Ok(Ordering::Equal | Ordering::Greater) => {
            return error_report(
                AlgebraicFiberRootIsolationStatus::InvalidInterval,
                field.certainty,
                "fiber root isolation requires lower < upper",
            );
        }
        Err(error) => {
            return fiber_root_isolation_error_report_with_progress(error, 0, 0, &field);
        }
    }
    let mut fiber = match local_fiber_polynomial(polynomial, retained_parameter, &mut field) {
        Ok(fiber) => fiber,
        Err(error) => {
            return fiber_root_isolation_error_report_with_progress(error, 0, 0, &field);
        }
    };
    if match local_polynomial_is_zero(&fiber, &mut field) {
        Ok(is_zero) => is_zero,
        Err(error) => {
            return fiber_root_isolation_error_report_with_progress(error, 0, 0, &field);
        }
    } {
        return AlgebraicFiberRootIsolationReport {
            status: AlgebraicFiberRootIsolationStatus::IdenticallyZeroFiber,
            intervals: Vec::new(),
            sturm_sequence_length: 0,
            subdivision_steps: 0,
            retained_refinement_steps: field.refinement_steps,
            certainty: field.certainty,
            message: Some("every specialized fiber coefficient vanishes at the retained root"),
        };
    }

    let bernstein_subdivision_steps = match isolate_local_polynomial_roots_bernstein(
        fiber.clone(),
        fiber_lower,
        fiber_upper,
        config,
        &mut field,
    ) {
        Ok((Some(intervals), subdivision_steps)) => {
            return AlgebraicFiberRootIsolationReport {
                status: if intervals.is_empty() {
                    AlgebraicFiberRootIsolationStatus::NoRoots
                } else {
                    AlgebraicFiberRootIsolationStatus::Isolated
                },
                intervals,
                sturm_sequence_length: 0,
                subdivision_steps,
                retained_refinement_steps: field.refinement_steps,
                certainty: field.certainty,
                message: None,
            };
        }
        Ok((None, subdivision_steps)) => subdivision_steps,
        Err(LocalFieldError::Undecided) => 0,
        Err(error) => {
            return fiber_root_isolation_error_report_with_progress(error, 0, 0, &field);
        }
    };

    let mut boundaries = Vec::new();
    for endpoint in [fiber_lower, fiber_upper] {
        match deflate_local_polynomial_at_point(fiber, endpoint, &mut field) {
            Ok((deflated, had_root)) => {
                fiber = deflated;
                boundaries.push(Boundary {
                    value: endpoint.clone(),
                    exact_root: had_root,
                });
            }
            Err(error) => {
                return fiber_root_isolation_error_report_with_progress(
                    error,
                    0,
                    bernstein_subdivision_steps,
                    &field,
                );
            }
        }
    }

    /// One dyadic subinterval of the deflated fiber and its cached endpoint counts.
    #[derive(Clone)]
    struct IsolationNode {
        /// Left boundary for subdivision.
        lower: Real,
        /// Right boundary for subdivision.
        upper: Real,
        /// Signed variations at the left boundary.
        lower_variations: usize,
        /// Signed variations at the right boundary.
        upper_variations: usize,
        /// Bisections from this partition's starting interval.
        depth: usize,
    }

    let mut subdivision_steps = bernstein_subdivision_steps;
    let mut sturm_sequence_length = 0_usize;
    let mut intervals = Vec::new();
    loop {
        intervals.clear();
        if fiber.len() == 1 {
            intervals.extend(
                boundaries
                    .iter()
                    .filter(|b| b.exact_root)
                    .map(|b| exact_interval(&b.value)),
            );
            break;
        }
        // The Sturm sequence retains the unchanged source as its first row.
        // Move the carrier into that row; only a rational-root restart needs
        // to clone it back out for destructive synthetic deflation.
        let sequence = match local_sturm_sequence(std::mem::take(&mut fiber), &mut field) {
            Ok(sequence) => sequence,
            Err(error) => {
                return fiber_root_isolation_error_report_with_progress(
                    error,
                    sturm_sequence_length,
                    subdivision_steps,
                    &field,
                );
            }
        };
        sturm_sequence_length = sequence.len();
        let boundary_variations = |parameter: &Real, field: &mut LocalAlgebraicField| {
            match local_sturm_boundary_variations(&sequence, parameter, field) {
                Ok(Some(variations)) => Ok(variations),
                Ok(None) => Err(LocalFieldError::Undecided),
                Err(error) => Err(error),
            }
        };
        let boundary_variation_values = match boundaries
            .iter()
            .map(|boundary| boundary_variations(&boundary.value, &mut field))
            .collect::<Result<Vec<_>, _>>()
        {
            Ok(variations) => variations,
            Err(error) => {
                return fiber_root_isolation_error_report_with_progress(
                    error,
                    sturm_sequence_length,
                    subdivision_steps,
                    &field,
                );
            }
        };
        let mut stack = boundaries
            .windows(2)
            .zip(boundary_variation_values.windows(2))
            .rev()
            .map(|(bounds, variations)| IsolationNode {
                lower: bounds[0].value.clone(),
                upper: bounds[1].value.clone(),
                lower_variations: variations[0],
                upper_variations: variations[1],
                depth: 0,
            })
            .collect::<Vec<_>>();
        let mut rational_root = None;
        // Pop each depth-zero partition before its descendants. Both
        // children finish before the next partition, even on empty ranges.
        let mut next_boundary = 0;
        while let Some(mut node) = stack.pop() {
            if node.depth == 0 {
                if boundaries[next_boundary].exact_root {
                    intervals.push(exact_interval(&node.lower));
                }
                next_boundary += 1;
            }
            let count = match node.lower_variations.checked_sub(node.upper_variations) {
                Some(count) => count,
                None => {
                    return fiber_root_isolation_error_report_with_progress(
                        LocalFieldError::Undecided,
                        sturm_sequence_length,
                        subdivision_steps,
                        &field,
                    );
                }
            };
            if count == 0 {
                continue;
            }
            let target_refinements = if count == 1 {
                config.refinement_steps
            } else {
                0
            };
            let mut retained_count = count;
            let mut refinement_steps = 0_usize;
            while count == 1
                && (refinement_steps < target_refinements
                    || (boundaries[next_boundary - 1].exact_root
                        && node.lower == boundaries[next_boundary - 1].value)
                    || (boundaries[next_boundary].exact_root
                        && node.upper == boundaries[next_boundary].value))
            {
                // Deflation removed represented roots from this Sturm
                // sequence, but the returned isolator belongs to the original
                // fiber. Its boundaries must exclude those removed roots too.
                if node.depth >= config.max_subdivision_depth {
                    return AlgebraicFiberRootIsolationReport {
                        status: AlgebraicFiberRootIsolationStatus::DepthLimit,
                        intervals: Vec::new(),
                        sturm_sequence_length,
                        subdivision_steps,
                        retained_refinement_steps: field.refinement_steps,
                        certainty: field.certainty,
                        message: Some("selected fiber root refinement exceeded its depth limit"),
                    };
                }
                if crate::work_budget::consume(crate::work_budget::WorkKind::RootRefinement, 1)
                    .is_err()
                {
                    return fiber_root_isolation_error_report_with_progress(
                        LocalFieldError::BudgetExhausted,
                        sturm_sequence_length,
                        subdivision_steps,
                        &field,
                    );
                }
                let midpoint = match (&node.lower + &node.upper) / Real::from(2_u8) {
                    Ok(midpoint) => midpoint,
                    Err(_) => {
                        return fiber_root_isolation_error_report_with_progress(
                            LocalFieldError::Undecided,
                            sturm_sequence_length,
                            subdivision_steps,
                            &field,
                        );
                    }
                };
                subdivision_steps = subdivision_steps.saturating_add(1);
                let midpoint_sign =
                    match local_polynomial_sign_at(&sequence[0], &midpoint, &mut field) {
                        Ok(sign) => sign,
                        Err(error) => {
                            return fiber_root_isolation_error_report_with_progress(
                                error,
                                sturm_sequence_length,
                                subdivision_steps,
                                &field,
                            );
                        }
                    };
                if midpoint_sign == Ordering::Equal {
                    rational_root = Some(midpoint);
                    break;
                }
                let midpoint_variations = match boundary_variations(&midpoint, &mut field) {
                    Ok(variations) => variations,
                    Err(error) => {
                        return fiber_root_isolation_error_report_with_progress(
                            error,
                            sturm_sequence_length,
                            subdivision_steps,
                            &field,
                        );
                    }
                };
                let left_count = match node.lower_variations.checked_sub(midpoint_variations) {
                    Some(count) => count,
                    None => {
                        return fiber_root_isolation_error_report_with_progress(
                            LocalFieldError::Undecided,
                            sturm_sequence_length,
                            subdivision_steps,
                            &field,
                        );
                    }
                };
                let right_count = match midpoint_variations.checked_sub(node.upper_variations) {
                    Some(count) => count,
                    None => {
                        return fiber_root_isolation_error_report_with_progress(
                            LocalFieldError::Undecided,
                            sturm_sequence_length,
                            subdivision_steps,
                            &field,
                        );
                    }
                };
                if left_count == retained_count && right_count == 0 {
                    node.upper = midpoint;
                    node.upper_variations = midpoint_variations;
                } else if right_count == retained_count && left_count == 0 {
                    node.lower = midpoint;
                    node.lower_variations = midpoint_variations;
                } else {
                    return fiber_root_isolation_error_report_with_progress(
                        LocalFieldError::Undecided,
                        sturm_sequence_length,
                        subdivision_steps,
                        &field,
                    );
                }
                node.depth += 1;
                refinement_steps += 1;
                retained_count = left_count.max(right_count);
            }
            if rational_root.is_some() {
                break;
            }
            if retained_count == 1 {
                intervals.push(IsolatedRootInterval {
                    lower: node.lower,
                    upper: node.upper,
                    exact_root: None,
                    distinct_root_count: 1,
                });
                continue;
            }
            if node.depth >= config.max_subdivision_depth {
                return AlgebraicFiberRootIsolationReport {
                    status: AlgebraicFiberRootIsolationStatus::DepthLimit,
                    intervals: Vec::new(),
                    sturm_sequence_length,
                    subdivision_steps,
                    retained_refinement_steps: field.refinement_steps,
                    certainty: field.certainty,
                    message: Some("selected fiber root separation exceeded its depth limit"),
                };
            }
            if crate::work_budget::consume(crate::work_budget::WorkKind::RootRefinement, 1).is_err()
            {
                return fiber_root_isolation_error_report_with_progress(
                    LocalFieldError::BudgetExhausted,
                    sturm_sequence_length,
                    subdivision_steps,
                    &field,
                );
            }
            let midpoint = match (&node.lower + &node.upper) / Real::from(2_u8) {
                Ok(midpoint) => midpoint,
                Err(_) => {
                    return fiber_root_isolation_error_report_with_progress(
                        LocalFieldError::Undecided,
                        sturm_sequence_length,
                        subdivision_steps,
                        &field,
                    );
                }
            };
            subdivision_steps = subdivision_steps.saturating_add(1);
            let midpoint_sign = match local_polynomial_sign_at(&sequence[0], &midpoint, &mut field)
            {
                Ok(sign) => sign,
                Err(error) => {
                    return fiber_root_isolation_error_report_with_progress(
                        error,
                        sturm_sequence_length,
                        subdivision_steps,
                        &field,
                    );
                }
            };
            if midpoint_sign == Ordering::Equal {
                rational_root = Some(midpoint);
                break;
            }
            let midpoint_variations = match boundary_variations(&midpoint, &mut field) {
                Ok(variations) => variations,
                Err(error) => {
                    return fiber_root_isolation_error_report_with_progress(
                        error,
                        sturm_sequence_length,
                        subdivision_steps,
                        &field,
                    );
                }
            };
            let next_depth = node.depth + 1;
            if midpoint_variations > node.upper_variations {
                stack.push(IsolationNode {
                    lower: midpoint.clone(),
                    upper: node.upper,
                    lower_variations: midpoint_variations,
                    upper_variations: node.upper_variations,
                    depth: next_depth,
                });
            }
            if node.lower_variations > midpoint_variations {
                stack.push(IsolationNode {
                    lower: node.lower,
                    upper: midpoint,
                    lower_variations: node.lower_variations,
                    upper_variations: midpoint_variations,
                    depth: next_depth,
                });
            }
        }

        let Some(root) = rational_root else {
            if let Some(last) = boundaries.last().filter(|b| b.exact_root) {
                intervals.push(exact_interval(&last.value));
            }
            break;
        };
        // The sequence remains borrowed throughout subdivision, so defer this
        // source clone until the rare restart that actually consumes it.
        let source_fiber = sequence[0].clone();
        match deflate_local_polynomial_at_point(source_fiber, &root, &mut field) {
            Ok((deflated, true)) => fiber = deflated,
            Ok((_, false)) => {
                return fiber_root_isolation_error_report_with_progress(
                    LocalFieldError::Undecided,
                    sturm_sequence_length,
                    subdivision_steps,
                    &field,
                );
            }
            Err(error) => {
                return fiber_root_isolation_error_report_with_progress(
                    error,
                    sturm_sequence_length,
                    subdivision_steps,
                    &field,
                );
            }
        }
        // Every bisection point lies strictly inside its partition.
        // Deflation removes all copies. Its position and uniqueness are
        // therefore known even for symbolically represented endpoints.
        boundaries.insert(
            next_boundary,
            Boundary {
                value: root,
                exact_root: true,
            },
        );
    }
    AlgebraicFiberRootIsolationReport {
        status: if intervals.is_empty() {
            AlgebraicFiberRootIsolationStatus::NoRoots
        } else {
            AlgebraicFiberRootIsolationStatus::Isolated
        },
        intervals,
        sturm_sequence_length,
        subdivision_steps,
        retained_refinement_steps: field.refinement_steps,
        certainty: field.certainty,
        message: None,
    }
}

/// The ordered-field operations of one selected local algebraic field.
struct LocalFieldContext<'a> {
    /// Shared coefficient arithmetic and root evidence used by the ordered-field kernel.
    field: &'a mut LocalAlgebraicField,
}

impl OrderedFieldPolynomialContext<LocalFieldElement> for LocalFieldContext<'_> {
    /// Propagate coefficient, selection and resource failures to the root kernel.
    type Error = LocalFieldError;
    /// Preserve a solver row refusal in the local field proof.
    fn storage_error(error: std::collections::TryReserveError) -> Self::Error {
        error.into()
    }
    /// A stopped work scope supplies no coefficient proof.
    fn work_error(_: crate::work_budget::BudgetExceeded) -> Self::Error {
        LocalFieldError::BudgetExhausted
    }
    /// Reserve both residue rows, preserving the implicit unit and all denominator guards.
    fn copy_coefficient(
        &mut self,
        value: &LocalFieldElement,
    ) -> Result<LocalFieldElement, Self::Error> {
        Ok(value.copy_coefficients()?)
    }

    /// Embed a base scalar as a degree-zero coefficient.
    fn constant(&mut self, value: &Real) -> Result<LocalFieldElement, Self::Error> {
        LocalFieldElement::from_polynomial(array_row([value.clone()])?, self.field)
    }

    /// Add two coefficients using the shared working modulus.
    fn add(
        &mut self,
        left: &LocalFieldElement,
        right: &LocalFieldElement,
    ) -> Result<LocalFieldElement, Self::Error> {
        left.add(right, self.field)
    }

    /// Multiply two residues with reduction in the selected field.
    fn multiply(
        &mut self,
        left: &LocalFieldElement,
        right: &LocalFieldElement,
    ) -> Result<LocalFieldElement, Self::Error> {
        left.multiply(right, self.field)
    }

    /// Apply a base-field scalar to one residue.
    fn scale(
        &mut self,
        value: &LocalFieldElement,
        scale: &Real,
    ) -> Result<LocalFieldElement, Self::Error> {
        value.scale(scale, self.field)
    }

    /// Remove positive common rational content when the entire coefficient tuple admits it.
    fn normalize_positive_scale(
        &mut self,
        coefficients: &mut [LocalFieldElement],
    ) -> Result<(), Self::Error> {
        // Division-free remainders multiply every coefficient by a leading
        // coefficient at each elimination. Without removing that common
        // content the rational coefficients grow exponentially along the
        // sequence. Each fraction first takes primitive integer form, which
        // preserves its value; the numerators then share one positive
        // scale, which preserves every sign and root of the tuple.
        use crate::integer_interpolation::sturm_primitive_row;
        let mut normalized = reserved_row(coefficients.len())?;
        for element in coefficients.iter() {
            let Some(denominator) = &element.denominator else {
                normalized.push(element.copy_coefficients()?);
                continue;
            };
            let n = element.numerator.len();
            let mut joined = reserved_row(
                n.checked_add(denominator.len())
                    .ok_or(LocalFieldError::StorageUnavailable)?,
            )?;
            joined.extend_from_slice(&element.numerator);
            joined.extend_from_slice(denominator);
            let Some(mut joined) = sturm_primitive_row(&joined)? else {
                return Ok(());
            };
            let denominator = copy_row(&joined[n..])?;
            joined.truncate(n);
            normalized.push(LocalFieldElement {
                numerator: joined,
                denominator: Some(denominator),
            });
        }
        let count = normalized
            .iter()
            .try_fold(0usize, |n, element| n.checked_add(element.numerator.len()))
            .ok_or(LocalFieldError::StorageUnavailable)?;
        let mut numerators = reserved_row(count)?;
        for element in &normalized {
            numerators.extend_from_slice(&element.numerator);
        }
        if numerators
            .iter()
            .all(|value| value.zero_status() == ZeroKnowledge::Zero)
        {
            return Ok(());
        }
        let Some(numerators) = sturm_primitive_row(&numerators)? else {
            return Ok(());
        };
        let mut numerators = numerators.into_iter();
        for element in &mut normalized {
            for coefficient in &mut element.numerator {
                *coefficient = numerators
                    .next()
                    .expect("one primitive coefficient per numerator coefficient");
            }
        }
        for (target, image) in coefficients.iter_mut().zip(normalized) {
            *target = image;
        }
        Ok(())
    }

    /// Determine the sign at the selected root, refining its isolator as needed.
    fn sign(&mut self, value: &LocalFieldElement) -> Result<Ordering, Self::Error> {
        value.sign(self.field)
    }

    /// Return an available separated sign without forcing full sign resolution.
    fn sign_if_separated(
        &mut self,
        value: &LocalFieldElement,
    ) -> Result<Option<Ordering>, Self::Error> {
        value.sign_if_separated(self.field)
    }
}

/// Signs a dense two-axis polynomial at two independently selected roots.
///
/// The polynomial is read as univariate in one root with coefficients in the
/// local field of the other, choosing the lower-degree root as that field.
/// The division-free Sturm-Tarski chain of the other root's own equation then
/// signs it on that root's isolating interval, including an exact zero,
/// without building a global tensor image. `None` leaves the decision to the
/// caller's other proofs. A denied work scope or refused proof storage
/// must reach the caller before it tries a global tensor image.
pub(crate) fn dense_sign_at_two_selected_roots(
    polynomial: &crate::tensor_resultant::DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
) -> Result<Option<Ordering>, AlgebraicFieldError> {
    let [first, second] = sources else {
        return Ok(None);
    };
    let dimensions = polynomial.dimensions();
    if dimensions.len() != 2 {
        return Ok(None);
    }
    let (field_axis, root_axis) =
        if first.polynomial_coefficients.len() <= second.polynomial_coefficients.len() {
            (0, 1)
        } else {
            (1, 0)
        };
    let variable = &sources[root_axis];
    let mut field = LocalAlgebraicField::new(&sources[field_axis], PredicatePolicy::STRICT)?;
    let mut predicate =
        reserved_row(dimensions[root_axis]).map_err(|_| AlgebraicFieldError::StorageUnavailable)?;
    for power in 0..dimensions[root_axis] {
        let mut numerator = reserved_row(dimensions[field_axis])
            .map_err(|_| AlgebraicFieldError::StorageUnavailable)?;
        numerator.extend((0..dimensions[field_axis]).map(|field_power| {
            let mut exponents = [0_usize; 2];
            exponents[field_axis] = field_power;
            exponents[root_axis] = power;
            polynomial
                .coefficient(&exponents)
                .cloned()
                .unwrap_or_else(Real::zero)
        }));
        predicate.push(LocalFieldElement::from_polynomial(numerator, &field)?);
    }
    let mut defining = reserved_row(variable.polynomial_coefficients.len())
        .map_err(|_| AlgebraicFieldError::StorageUnavailable)?;
    for coefficient in &variable.polynomial_coefficients {
        let mut constant = reserved_row(1).map_err(|_| AlgebraicFieldError::StorageUnavailable)?;
        constant.push(coefficient.clone());
        defining.push(LocalFieldElement::from_polynomial(constant, &field)?);
    }
    match predicate_sign_by_isolation(&predicate, variable, &mut field) {
        Ok(sign) => return Ok(Some(sign)),
        Err(error @ (LocalFieldError::StorageUnavailable | LocalFieldError::BudgetExhausted)) => {
            return Err(error.into());
        }
        Err(_) => {}
    }
    let mut context = LocalFieldContext { field: &mut field };
    crate::root_sign::ordered_field_sign_at_selected_root(
        &defining,
        &predicate,
        &variable.interval,
        &mut context,
    )
    .map_err(Into::into)
}

/// Bisection rounds spent separating a selected root from the predicate's
/// own roots before the Sturm-Tarski chain of its defining polynomial.
const TWO_ROOT_ISOLATION_BISECTIONS: usize = 64;

/// Rational common factor with the formal derivative, retaining
/// multiplicities beyond the first. Preserve a refused coefficient row
/// so the caller stops before changing the sign algorithm.
fn repeated_factor(polynomial: &[Real]) -> Result<Vec<Real>, LocalFieldError> {
    let derivative = crate::root_isolation::derivative_row(polynomial)?;
    crate::integer_interpolation::primitive_gcd_rows(polynomial, &derivative)?
        .ok_or(LocalFieldError::Undecided)
}

/// Whether a rational polynomial is square-free with exactly one real root.
/// Keep storage refusal distinct from an unavailable rational coefficient.
fn modulus_has_single_real_root(modulus: &[Real]) -> Result<bool, LocalFieldError> {
    if repeated_factor(modulus)?.len() > 1 {
        return Ok(false);
    }
    // Cauchy's bound encloses every real root strictly.
    let magnitude = |value: &hyperreal::Rational| {
        if *value < hyperreal::Rational::zero() {
            -value
        } else {
            value.clone()
        }
    };
    let leading = magnitude(
        modulus
            .last()
            .and_then(Real::exact_rational_ref)
            .ok_or(LocalFieldError::Undecided)?,
    );
    if leading == hyperreal::Rational::zero() {
        return Err(LocalFieldError::Undecided);
    }
    let mut bound = hyperreal::Rational::zero();
    for coefficient in &modulus[..modulus.len() - 1] {
        let ratio = magnitude(
            coefficient
                .exact_rational_ref()
                .ok_or(LocalFieldError::Undecided)?,
        ) / leading.clone();
        if ratio > bound {
            bound = ratio;
        }
    }
    let bound = Real::new(bound + hyperreal::Rational::one());
    let sturm = crate::root_isolation::UnivariateSturmSequence::from_coefficients(
        modulus,
        PredicatePolicy::STRICT,
    )?;
    Ok(sturm.root_count(&-&bound, &bound, PredicatePolicy::STRICT)? == 1)
}

/// Whether every root of a rational polynomial in `(lower, upper]` is
/// simple. A refused GCD or Sturm row interrupts the selected-root proof.
fn polynomial_root_is_simple(
    polynomial: &[Real],
    lower: &Real,
    upper: &Real,
) -> Result<bool, LocalFieldError> {
    let repeated = repeated_factor(polynomial)?;
    if repeated.len() <= 1 {
        return Ok(true);
    }
    let sturm = crate::root_isolation::UnivariateSturmSequence::from_coefficients(
        &repeated,
        PredicatePolicy::STRICT,
    )?;
    Ok(sturm.root_count(lower, upper, PredicatePolicy::STRICT)? == 0)
}

/// Whether `predicate` vanishes at the defining polynomial's only root in the
/// open bracket `(lower, upper)`.
///
/// The norm of the predicate over the local field is a rational polynomial
/// vanishing wherever the predicate does on some conjugate field sheet. Its
/// coprimality with the defining polynomial, certified modulo small primes
/// or by a rational GCD having no root in the bracket, proves a nonzero
/// value without field arithmetic. Otherwise the usually
/// small common factor replaces the defining polynomial in a local-field GCD
/// with the predicate, which decides the selected sheet. A refused
/// norm, GCD or count table must stop the proof.
fn predicate_vanishes_at_isolated_root(
    predicate: &[LocalFieldElement],
    variable: &AlgebraicRootRepresentation,
    lower: &Real,
    upper: &Real,
    field: &mut LocalAlgebraicField,
) -> Result<bool, LocalFieldError> {
    let mut fiber = reserved_row(predicate.len())?;
    for coefficient in predicate {
        if coefficient.denominator.is_some() {
            return Err(LocalFieldError::UnsupportedCoefficient);
        }
        fiber.push(copy_row(&coefficient.numerator)?);
    }
    let source = copy_row(field.modulus())?;
    // The modulus and the predicate, as polynomials in the field generator,
    // share no root over Q(x0) exactly when the predicate is nonzero on every
    // conjugate sheet at x0. Modular resultants certify that cheaply even
    // when the predicate's rational coefficients are very wide.
    let generator_degree = fiber.iter().map(Vec::len).max().unwrap_or(0);
    let mut by_generator = reserved_row(generator_degree)?;
    for power in 0..generator_degree {
        let mut row = reserved_row(fiber.len())?;
        row.extend(
            fiber
                .iter()
                .map(|coefficient| coefficient.get(power).cloned().unwrap_or_else(Real::zero)),
        );
        by_generator.push(row);
    }
    let mut modulus = reserved_row(source.len())?;
    for coefficient in &source {
        modulus.push(copy_row(std::slice::from_ref(coefficient))?);
    }
    if crate::modular_gcd::algebraic_extension_polynomials_certainly_coprime(
        modulus.iter().map(Vec::as_slice),
        by_generator.iter().map(Vec::as_slice),
        &variable.polynomial_coefficients,
    )? {
        return Ok(false);
    }
    let norm = crate::resultant::quotient_ring_fiber_resultant_polynomial(
        &source,
        &fiber,
        source.len(),
        FiberNormScale::RootPolynomial,
    )?
    .ok_or(LocalFieldError::Undecided)?;
    if norm
        .iter()
        .all(|coefficient| coefficient.zero_status() == ZeroKnowledge::Zero)
    {
        return Err(LocalFieldError::Undecided);
    }
    let common =
        crate::integer_interpolation::primitive_gcd_rows(&variable.polynomial_coefficients, &norm)?
            .ok_or(LocalFieldError::Undecided)?;
    if common.len() <= 1 {
        return Ok(false);
    }
    let sturm = crate::root_isolation::UnivariateSturmSequence::from_coefficients(
        &common,
        PredicatePolicy::STRICT,
    )?;
    if sturm.root_count(lower, upper, PredicatePolicy::STRICT)? == 0 {
        return Ok(false);
    }
    // The norm is c * prod_i P(beta_i, x) over the conjugates of the field
    // generator. When the generator is the modulus' only real root and the
    // real x0 is a simple norm root, exactly one conjugate pairs with x0: a
    // non-real one would bring its complex conjugate and a double root.
    if modulus_has_single_real_root(&source)? && polynomial_root_is_simple(&norm, lower, upper)? {
        return Ok(true);
    }
    let mut lifted = reserved_row(common.len())?;
    for coefficient in common {
        let mut row = reserved_row(1)?;
        row.push(coefficient);
        lifted.push(LocalFieldElement::from_polynomial(row, field)?);
    }
    let mut candidate = reserved_row(predicate.len())?;
    candidate.extend_from_slice(predicate);
    let divisor = local_polynomial_greatest_common_divisor(lifted, candidate, field)?;
    if divisor.len() <= 1 {
        return Ok(false);
    }
    match count_local_polynomial_roots(
        divisor,
        lower,
        upper,
        FiberIntervalEndpoints::IncludeRoots,
        field,
    )? {
        LocalRootCountOutcome::Counted { count, .. } => Ok(count != 0),
        LocalRootCountOutcome::IdenticallyZeroFiber
        | LocalRootCountOutcome::EndpointRoot { .. } => Err(LocalFieldError::Undecided),
    }
}

/// Signs a local-field predicate at a selected rational-coefficient root by
/// excluding the predicate's roots from a shrinking bracket of that root.
///
/// The root's defining polynomial may have much higher degree than the
/// predicate, making a Sturm-Tarski chain over it expensive. Instead the
/// root's isolator is bisected by exact rational signs of its defining
/// polynomial while de Casteljau subdivision follows the predicate's
/// Bernstein controls on the bracket. Controls sharing one strict sign prove
/// that sign throughout the bracket, hence at the root. An undecided result leaves an
/// exact zero, a root without a rational sign change, or an unseparated
/// bracket to the complete chain. A resource refusal stops both routes.
fn predicate_sign_by_isolation(
    predicate: &[LocalFieldElement],
    variable: &AlgebraicRootRepresentation,
    field: &mut LocalAlgebraicField,
) -> Result<Ordering, LocalFieldError> {
    use crate::ordered_field_roots::{
        bernstein_common_strict_sign, midpoint_subdivide, power_to_bernstein_on_interval,
    };
    let interval = &variable.interval;
    if let Some(root) = &interval.exact_root {
        return local_polynomial_sign_at(predicate, root, field);
    }
    if interval.distinct_root_count != 1 || predicate.is_empty() {
        return Err(LocalFieldError::Undecided);
    }
    let defining_sign = |point: &Real| -> Option<Ordering> {
        let value = Real::eval_poly(&variable.polynomial_coefficients, point);
        value
            .exact_rational_ref()?
            .partial_cmp(&hyperreal::Rational::zero())
    };
    let mut lower = interval.lower.clone();
    let mut upper = interval.upper.clone();
    let lower_sign = defining_sign(&lower).ok_or(LocalFieldError::Undecided)?;
    let upper_sign = defining_sign(&upper).ok_or(LocalFieldError::Undecided)?;
    if lower_sign == Ordering::Equal || upper_sign == Ordering::Equal || lower_sign == upper_sign {
        return Err(LocalFieldError::Undecided);
    }
    // These predicates often vanish at the root, where no bracket can
    // separate them. The selected root is the defining polynomial's only
    // root in this bracket, so a common divisor with a root here proves that
    // zero; one without proves a nonzero value that halving must separate.
    // The test is cheap next to a Bernstein basis change over wide
    // coefficients on a narrow bracket, so it runs first.
    if predicate_vanishes_at_isolated_root(predicate, variable, &lower, &upper, field)? {
        return Ok(Ordering::Equal);
    }
    let mut context = LocalFieldContext { field };
    let mut controls = power_to_bernstein_on_interval(predicate, &lower, &upper, &mut context)?
        .ok_or(LocalFieldError::Undecided)?;
    for _ in 0..TWO_ROOT_ISOLATION_BISECTIONS {
        if let Some(sign) = bernstein_common_strict_sign(&controls, &mut context)? {
            return Ok(sign);
        }
        crate::work_budget::consume(crate::work_budget::WorkKind::RootRefinement, 1)
            .map_err(|_| LocalFieldError::BudgetExhausted)?;
        let midpoint = Real::average_pair(&lower, &upper);
        let midpoint_sign = defining_sign(&midpoint).ok_or(LocalFieldError::Undecided)?;
        if midpoint_sign == Ordering::Equal {
            return local_polynomial_sign_at(predicate, &midpoint, context.field);
        }
        let (left, right) = midpoint_subdivide(controls, &mut context)?;
        if midpoint_sign == lower_sign {
            lower = midpoint;
            controls = right;
        } else {
            upper = midpoint;
            controls = left;
        }
    }
    Err(LocalFieldError::Undecided)
}

/// Isolate a local-field polynomial by exact Bernstein subdivision.
///
/// `None` is a deliberate request to use the division-based Sturm fallback:
/// it occurs only when a basis-change index cannot be represented exactly,
/// the bounded accelerator cannot certify the range order or signed partition,
/// or its subdivision depth is insufficient. A repeated root in the open
/// interior of every tested segment requires Sturm counting. A represented
/// endpoint or midpoint root can be deflated directly.
fn isolate_local_polynomial_roots_bernstein(
    polynomial: Vec<LocalFieldElement>,
    fiber_lower: &Real,
    fiber_upper: &Real,
    config: AlgebraicFiberRootIsolationConfig,
    field: &mut LocalAlgebraicField,
) -> Result<(Option<Vec<IsolatedRootInterval>>, usize), LocalFieldError> {
    let mut context = LocalFieldContext { field };
    let report = isolate_ordered_field_polynomial_roots(
        polynomial,
        fiber_lower,
        fiber_upper,
        OrderedFieldRootIsolationConfig {
            // Deep subdivision cannot separate a repeated root. Keep this
            // accelerator bounded; the complete Sturm fallback retains the
            // caller's full isolation and refinement depth allowance.
            max_subdivision_depth: config.max_subdivision_depth.min(32),
            refinement_steps: config.refinement_steps,
        },
        &mut context,
    )?;
    match report.status {
        OrderedFieldRootIsolationStatus::Isolated => {
            Ok((Some(report.intervals), report.subdivision_steps))
        }
        OrderedFieldRootIsolationStatus::CompleteFallbackRequired => {
            Ok((None, report.subdivision_steps))
        }
        OrderedFieldRootIsolationStatus::BudgetExhausted => Err(LocalFieldError::BudgetExhausted),
        OrderedFieldRootIsolationStatus::IdenticallyZero
        | OrderedFieldRootIsolationStatus::InvalidInterval => Err(LocalFieldError::Undecided),
    }
}

/// Count distinct common roots of two exact bivariate fibers over a represented root.
///
/// Both original equations are specialized before their actual fiber degrees
/// are inspected. Their GCD is therefore computed in the selected local
/// algebraic field without assuming that either generic leading coefficient
/// survives specialization. This is the authoritative degree-drop-safe path
/// for an isolated candidate fiber. A common root at a bound gives
/// `EndpointRoot`. Both fibers vanishing identically gives
/// `IdenticallyZeroFiber`. A refused modular image, interpolation table
/// or integer subresultant row gives `StorageUnavailable` without a
/// count. Integer magnitudes and scalar operations allocate separately.
pub fn count_bivariate_common_fiber_roots_at_algebraic_parameter(
    first: &BivariatePolynomial,
    second: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    retained_root: &AlgebraicRootRepresentation,
    fiber_lower: &Real,
    fiber_upper: &Real,
    policy: PredicatePolicy,
) -> AlgebraicFiberRootCountReport {
    count_bivariate_fiber_system_roots(
        &[first, second],
        retained_parameter,
        retained_root,
        fiber_lower,
        fiber_upper,
        FiberIntervalEndpoints::RejectRoots,
        policy,
    )
}

/// Maximally deflates the correlated root where both system parameters agree.
///
/// For a bivariate polynomial `F(s, t)` and a selected algebraic value
/// `s = alpha`, this divides the specialized fiber by `(t - alpha)` until the
/// remainder is nonzero in `K(α)`. The quotient is exported again as a
/// bivariate polynomial reduced modulo alpha's defining polynomial, so a
/// caller can project only the residual contacts and retain the diagonal
/// contact separately. The symmetric `retained_parameter = Second` case
/// divides the first-parameter fiber by `(s - alpha)`.
///
/// Division is synthetic by a monic linear factor. It therefore introduces no
/// local-field denominator and does not construct a primitive-element tower.
/// Checked specialization, quotient and export rows must all fit before
/// publishing a residual. Scalar and field operations allocate separately.
pub fn deflate_bivariate_fiber_diagonal_root_at_algebraic_parameter(
    polynomial: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    retained_root: &AlgebraicRootRepresentation,
    policy: PredicatePolicy,
) -> AlgebraicFiberDiagonalDeflationReport {
    let mut field = match LocalAlgebraicField::new(retained_root, policy) {
        Ok(field) => field,
        Err(error) => return diagonal_deflation_error_report(error, Certainty::Exact),
    };
    let mut fiber = match local_fiber_polynomial(polynomial, retained_parameter, &mut field) {
        Ok(fiber) => fiber,
        Err(error) => return diagonal_deflation_error_report(error, field.certainty),
    };
    match local_polynomial_is_zero(&fiber, &mut field) {
        Ok(true) => {
            return AlgebraicFiberDiagonalDeflationReport {
                status: AlgebraicFiberDiagonalDeflationStatus::IdenticallyZeroFiber,
                multiplicity: 0,
                reduced_polynomial: None,
                certainty: field.certainty,
            };
        }
        Ok(false) => {}
        Err(error) => return diagonal_deflation_error_report(error, field.certainty),
    }

    let diagonal_root = match array_row([Real::zero(), Real::one()])
        .map_err(LocalFieldError::from)
        .and_then(|row| LocalFieldElement::from_polynomial(row, &field))
    {
        Ok(root) => root,
        Err(error) => return diagonal_deflation_error_report(error, field.certainty),
    };
    let mut multiplicity = 0_usize;
    while fiber.len() > 1 {
        let degree = fiber.len() - 1;
        // Synthetic division produces every quotient coefficient in descending
        // order. Build that order directly so overwritten owning zeros never
        // allocate a numerator vector for each degree.
        let mut quotient = match reserved_row(degree).and_then(|mut row| {
            row.push(fiber[degree].copy_coefficients()?);
            Ok(row)
        }) {
            Ok(row) => row,
            Err(error) => return diagonal_deflation_error_report(error.into(), field.certainty),
        };
        for power in (1..degree).rev() {
            let product = match diagonal_root.multiply(&quotient[quotient.len() - 1], &field) {
                Ok(product) => product,
                Err(error) => return diagonal_deflation_error_report(error, field.certainty),
            };
            let coefficient = match fiber[power].add(&product, &field) {
                Ok(coefficient) => coefficient,
                Err(error) => return diagonal_deflation_error_report(error, field.certainty),
            };
            quotient.push(coefficient);
        }
        let product = match diagonal_root.multiply(&quotient[quotient.len() - 1], &field) {
            Ok(product) => product,
            Err(error) => return diagonal_deflation_error_report(error, field.certainty),
        };
        let remainder = match fiber[0].add(&product, &field) {
            Ok(remainder) => remainder,
            Err(error) => return diagonal_deflation_error_report(error, field.certainty),
        };
        match remainder.is_zero(&mut field) {
            Ok(true) => {
                quotient.reverse();
                fiber = quotient;
                multiplicity += 1;
            }
            Ok(false) => break,
            Err(error) => return diagonal_deflation_error_report(error, field.certainty),
        }
    }

    let reduced_polynomial = match local_fiber_to_bivariate(fiber, retained_parameter) {
        Ok(Some(polynomial)) => polynomial,
        Err(error) => return diagonal_deflation_error_report(error.into(), field.certainty),
        Ok(None) => {
            return AlgebraicFiberDiagonalDeflationReport {
                status: AlgebraicFiberDiagonalDeflationStatus::UnsupportedCoefficient,
                multiplicity,
                reduced_polynomial: None,
                certainty: field.certainty,
            };
        }
    };
    AlgebraicFiberDiagonalDeflationReport {
        status: if multiplicity == 0 {
            AlgebraicFiberDiagonalDeflationStatus::NotARoot
        } else {
            AlgebraicFiberDiagonalDeflationStatus::Deflated
        },
        multiplicity,
        reduced_polynomial: Some(reduced_polynomial),
        certainty: field.certainty,
    }
}

/// Reduces `numerator / denominator` modulo one exact algebraic fiber.
///
/// The retained parameter is specialized to `alpha` in its local field and
/// both rational-function polynomials are reduced modulo `fiber_equation` in
/// the other parameter. If their residues differ by one scalar in `K(α)`,
/// that scalar is exported without constructing the degree-multiplied global
/// projection of the selected fiber parameter.
///
/// `ReducedToRetainedField` proves an identity in the complete fiber quotient
/// ring. The caller must still know that the authored rational denominator is
/// nonzero at the selected fiber root; this routine reports
/// `ZeroDenominator` only when it vanishes throughout that quotient ring.
/// Unavailable coefficient rows, including implicit zero padding and the
/// exported unit denominator, return `StorageUnavailable` with neither row.
pub fn reduce_bivariate_rational_function_at_algebraic_parameter(
    fiber_equation: &BivariatePolynomial,
    numerator: &BivariatePolynomial,
    denominator: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    retained_root: &AlgebraicRootRepresentation,
    policy: PredicatePolicy,
) -> AlgebraicFiberRationalReductionReport {
    let mut field = match LocalAlgebraicField::new(retained_root, policy) {
        Ok(field) => field,
        Err(error) => {
            return algebraic_fiber_rational_reduction_error_report(error, Certainty::Exact);
        }
    };
    let fiber = match local_fiber_polynomial(fiber_equation, retained_parameter, &mut field) {
        Ok(fiber) => fiber,
        Err(error) => {
            return algebraic_fiber_rational_reduction_error_report(error, field.certainty);
        }
    };
    match local_polynomial_is_zero(&fiber, &mut field) {
        Ok(true) => {
            return algebraic_fiber_rational_reduction_report(
                AlgebraicFiberRationalReductionStatus::IdenticallyZeroFiber,
                None,
                field.certainty,
            );
        }
        Ok(false) if fiber.len() == 1 => {
            return algebraic_fiber_rational_reduction_report(
                AlgebraicFiberRationalReductionStatus::ConstantNonzeroFiber,
                None,
                field.certainty,
            );
        }
        Ok(false) => {}
        Err(error) => {
            return algebraic_fiber_rational_reduction_error_report(error, field.certainty);
        }
    }

    let reduce = |polynomial: &BivariatePolynomial,
                  field: &mut LocalAlgebraicField|
     -> Result<Vec<LocalFieldElement>, LocalFieldError> {
        let polynomial = local_fiber_polynomial(polynomial, retained_parameter, field)?;
        local_polynomial_remainder(polynomial, &fiber, field)
    };
    let numerator = match reduce(numerator, &mut field) {
        Ok(numerator) => numerator,
        Err(error) => {
            return algebraic_fiber_rational_reduction_error_report(error, field.certainty);
        }
    };
    let denominator = match reduce(denominator, &mut field) {
        Ok(denominator) => denominator,
        Err(error) => {
            return algebraic_fiber_rational_reduction_error_report(error, field.certainty);
        }
    };

    let mut pivot = None;
    for (power, coefficient) in denominator.iter().enumerate() {
        match coefficient.is_zero(&mut field) {
            Ok(false) => {
                pivot = Some(power);
                break;
            }
            Ok(true) => {}
            Err(error) => {
                return algebraic_fiber_rational_reduction_error_report(error, field.certainty);
            }
        }
    }
    let Some(pivot) = pivot else {
        return algebraic_fiber_rational_reduction_report(
            AlgebraicFiberRationalReductionStatus::ZeroDenominator,
            None,
            field.certainty,
        );
    };
    match proportional_fiber_coefficients(&numerator, &denominator, pivot, &mut field) {
        Ok(Some(value)) => algebraic_fiber_rational_reduction_report(
            AlgebraicFiberRationalReductionStatus::ReducedToRetainedField,
            Some(value),
            field.certainty,
        ),
        Ok(None) => algebraic_fiber_rational_reduction_report(
            AlgebraicFiberRationalReductionStatus::FiberDependent,
            None,
            field.certainty,
        ),
        Err(error) => algebraic_fiber_rational_reduction_error_report(error, field.certainty),
    }
}

/// Ascending numerator and explicit nonzero denominator in the retained parameter.
type RetainedQuotient = (Vec<Real>, Vec<Real>);

/// Divide at the certified nonzero denominator entry, then check every
/// other power on the same sheet. Allocate one shared zero only when a
/// shorter row needs padding. A proved mismatch returns `None`, while
/// unavailable padding or export storage stops the proof.
fn proportional_fiber_coefficients(
    numerator: &[LocalFieldElement],
    denominator: &[LocalFieldElement],
    pivot: usize,
    field: &mut LocalAlgebraicField,
) -> Result<Option<RetainedQuotient>, LocalFieldError> {
    let zero = std::cell::OnceCell::new();
    let padding = || {
        zero.get_or_init(|| LocalFieldElement::constant(Real::zero()))
            .as_ref()
            .map_err(|_| LocalFieldError::StorageUnavailable)
    };
    let ratio = numerator
        .get(pivot)
        .map_or_else(padding, Ok)?
        .divide_after_nonzero(&denominator[pivot], field)?;
    for power in 0..numerator.len().max(denominator.len()) {
        if power == pivot {
            continue;
        }
        let left = numerator.get(power).map_or_else(padding, Ok)?;
        let right = denominator.get(power).map_or_else(padding, Ok)?;
        let residual = left.subtract(&ratio.multiply(right, field)?, field)?;
        if !residual.is_zero(field)? {
            return Ok(None);
        }
    }
    Ok(Some(normalized_local_field_rational_coefficients(ratio)?))
}

/// Export numerator and denominator together, rescaling both if the leading denominator coefficient is invertible.
fn normalized_local_field_rational_coefficients(
    value: LocalFieldElement,
) -> Result<RetainedQuotient, TryReserveError> {
    let mut numerator = value.numerator;
    let mut denominator = match value.denominator {
        Some(row) => row,
        None => array_row([Real::one()])?,
    };
    // A local-field quotient is projective in these two coefficient vectors.
    // Make the denominator monic when its exact leading scalar is invertible;
    // otherwise an irrelevant division scale would be raised through every
    // coefficient of a later algebraic image polynomial.
    if let Some(leading) = denominator.last()
        && let Ok(inverse) = Real::one() / leading
    {
        for coefficient in &mut numerator {
            *coefficient *= &inverse;
        }
        for coefficient in &mut denominator {
            *coefficient *= &inverse;
        }
    }
    Ok((numerator, denominator))
}

/// Package a reduced quotient when available and preserve the supplied status and certainty.
fn algebraic_fiber_rational_reduction_report(
    status: AlgebraicFiberRationalReductionStatus,
    value: Option<RetainedQuotient>,
    certainty: Certainty,
) -> AlgebraicFiberRationalReductionReport {
    let (numerator_coefficients, denominator_coefficients) = value.unwrap_or_default();
    AlgebraicFiberRationalReductionReport {
        status,
        numerator_coefficients,
        denominator_coefficients,
        certainty,
    }
}

/// Translate a local-field failure into a reduction report without quotient coefficients.
fn algebraic_fiber_rational_reduction_error_report(
    error: LocalFieldError,
    certainty: Certainty,
) -> AlgebraicFiberRationalReductionReport {
    let status = match error {
        LocalFieldError::InvalidEvidence | LocalFieldError::InvalidInterval => {
            AlgebraicFiberRationalReductionStatus::InvalidEvidence
        }
        LocalFieldError::UnsupportedCoefficient => {
            AlgebraicFiberRationalReductionStatus::UnsupportedCoefficient
        }
        LocalFieldError::DivisionByZero | LocalFieldError::Undecided => {
            AlgebraicFiberRationalReductionStatus::Undecided
        }
        LocalFieldError::StorageUnavailable => {
            AlgebraicFiberRationalReductionStatus::StorageUnavailable
        }
        LocalFieldError::BudgetExhausted => AlgebraicFiberRationalReductionStatus::BudgetExhausted,
    };
    algebraic_fiber_rational_reduction_report(status, None, certainty)
}

/// Projects `image_relation(u, z) = 0` through one selected algebraic fiber
/// `fiber_equation(alpha, u) = 0` without first constructing a global value
/// for `u`.
///
/// The first norm is evaluated in `K(α)[u] / (fiber_equation)` by a
/// division-free multiplication-matrix determinant. Its coefficients are
/// made primitive in `alpha` before the second norm through the defining
/// polynomial of `alpha`; this removes pseudo-reduction scale that could
/// otherwise vanish on an unrelated factor of a reducible root carrier.
/// `image_parameter` identifies the `z` axis of `image_relation`; the other
/// axis is `u`.
///
/// The explicit degree limits protect the bounded-memory fast path. A caller
/// whose dimensions exceed them must retain or invoke a complete construction
/// path rather than interpreting `DegreeLimitExceeded` as geometric evidence.
/// A work budget charges one promotion before starting the local norm;
/// refinements inside it share the enclosing refinement allowance. Exhaustion
/// returns `BudgetExhausted` without a partial eliminant or retained relation.
/// A refused local matrix, determinant table or export row gives
/// [`AlgebraicFiberPolynomialImageProjectionStatus::StorageUnavailable`].
/// A refused global norm can leave the complete local relation available.
pub fn project_algebraic_fiber_polynomial_image(
    fiber_equation: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    image_relation: &BivariatePolynomial,
    image_parameter: CurveResultantParameter,
    retained_root: &AlgebraicRootRepresentation,
    config: AlgebraicFiberPolynomialImageProjectionConfig,
    policy: PredicatePolicy,
) -> AlgebraicFiberPolynomialImageProjectionReport {
    finalize_fiber_image_projection(project_algebraic_fiber_polynomial_image_internal(
        fiber_equation,
        retained_parameter,
        FiberImageRelation::Polynomial(image_relation, image_parameter),
        retained_root,
        config,
        policy,
        true,
    ))
}

/// Retains the exact polynomial image relation over the selected base root.
///
/// This stops after the first norm in `K(α)[u] / (fiber_equation)` and
/// avoids constructing the degree-multiplied global image polynomial.  A
/// caller can isolate the image directly as another fiber over `alpha`, then
/// replay the authored relation to reject roots contributed by other local
/// fiber conjugates.
/// Like the global-image entry point, this charges one promotion when a norm
/// is needed and returns no construction evidence after budget exhaustion.
/// A failed reservation for a local matrix or retained row stops the
/// projection before it can publish an incomplete candidate relation.
pub fn project_algebraic_fiber_polynomial_image_relation(
    fiber_equation: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    image_relation: &BivariatePolynomial,
    image_parameter: CurveResultantParameter,
    retained_root: &AlgebraicRootRepresentation,
    config: AlgebraicFiberPolynomialImageProjectionConfig,
    policy: PredicatePolicy,
) -> AlgebraicFiberPolynomialImageProjectionReport {
    finalize_fiber_image_projection(project_algebraic_fiber_polynomial_image_internal(
        fiber_equation,
        retained_parameter,
        FiberImageRelation::Polynomial(image_relation, image_parameter),
        retained_root,
        config,
        policy,
        false,
    ))
}

/// Retains the image relation for `z = N(alpha, u) / D(alpha, u)`.
///
/// All three input polynomials use the same axis order. The result uses the
/// selected base as its first variable and the image as its second. The local
/// norm of `D*z-N` shares the coefficient field of `fiber_equation`; no global
/// norm through the base-root polynomial is constructed.
///
/// This enumerates possible images, not the image of a selected fiber root.
/// The consumer must certify its denominator is nonzero and select the image
/// using its retained source. A common source factor where both `N` and `D`
/// vanish is saturated and reported explicitly; it is not a removable-pole
/// permission. Degree limits and promotion/refinement budgets have the same
/// meaning as in [`project_algebraic_fiber_polynomial_image_relation`]. They
/// do not bound total work, coefficient size, heap bytes or cancellation time.
/// A refused checked table returns storage failure even if the local
/// elimination already finished and only the retained rows remain to export.
pub fn project_algebraic_fiber_rational_image_relation(
    fiber_equation: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    numerator: &BivariatePolynomial,
    denominator: &BivariatePolynomial,
    retained_root: &AlgebraicRootRepresentation,
    config: AlgebraicFiberPolynomialImageProjectionConfig,
    policy: PredicatePolicy,
) -> AlgebraicFiberPolynomialImageProjectionReport {
    finalize_fiber_image_projection(project_algebraic_fiber_polynomial_image_internal(
        fiber_equation,
        retained_parameter,
        FiberImageRelation::Rational(numerator, denominator),
        retained_root,
        config,
        policy,
        false,
    ))
}

/// Source equations for local image elimination. Both forms retain their authored axis order.
enum FiberImageRelation<'a> {
    /// Implicit relation with the indicated image axis and the fiber variable on the other axis.
    Polynomial(
        /// Authored polynomial that vanishes on the relation.
        &'a BivariatePolynomial,
        /// Axis representing the image coordinate.
        CurveResultantParameter,
    ),
    /// Rational image whose retained relation is denominator times image minus numerator.
    Rational(
        /// Numerator evaluated over the base and fiber.
        &'a BivariatePolynomial,
        /// Denominator whose nonvanishing the consumer must establish at its selected point.
        &'a BivariatePolynomial,
    ),
}

/// Strip partial relations and coefficients after a shared resource denial. Preserve the
/// observed degrees and certainty so callers can interpret the failed attempt.
fn finalize_fiber_image_projection(
    report: AlgebraicFiberPolynomialImageProjectionReport,
) -> AlgebraicFiberPolynomialImageProjectionReport {
    if crate::work_budget::exhaustion().is_some() {
        algebraic_fiber_polynomial_image_error_report(
            LocalFieldError::BudgetExhausted,
            report.fiber_degree,
            report.image_degree_bound,
            report.certainty,
        )
    } else {
        report
    }
}

/// Specialize the incidence, enforce the degree bounds, and charge the norm to the shared budget. Preserve any removed zero-image component and optionally eliminate the retained coordinate.
fn project_algebraic_fiber_polynomial_image_internal(
    fiber_equation: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    image: FiberImageRelation<'_>,
    retained_root: &AlgebraicRootRepresentation,
    config: AlgebraicFiberPolynomialImageProjectionConfig,
    policy: PredicatePolicy,
    construct_global_image: bool,
) -> AlgebraicFiberPolynomialImageProjectionReport {
    if crate::work_budget::exhaustion().is_some() {
        return algebraic_fiber_polynomial_image_error_report(
            LocalFieldError::BudgetExhausted,
            0,
            0,
            Certainty::Exact,
        );
    }
    let report = |status, coefficients, fiber_degree, image_degree_bound, certainty| {
        AlgebraicFiberPolynomialImageProjectionReport {
            status,
            coefficients,
            retained_relation: None,
            identically_zero_fiber_factor: None,
            fiber_degree,
            image_degree_bound,
            certainty,
        }
    };
    let mut field = match LocalAlgebraicField::new(retained_root, policy) {
        Ok(field) => field,
        Err(error) => {
            return algebraic_fiber_polynomial_image_error_report(error, 0, 0, Certainty::Exact);
        }
    };
    let fiber = match local_fiber_polynomial(fiber_equation, retained_parameter, &mut field) {
        Ok(fiber) => fiber,
        Err(error) => {
            return algebraic_fiber_polynomial_image_error_report(error, 0, 0, field.certainty);
        }
    };
    match local_polynomial_is_zero(&fiber, &mut field) {
        Ok(true) => {
            return report(
                AlgebraicFiberPolynomialImageProjectionStatus::IdenticallyZeroFiber,
                Vec::new(),
                0,
                0,
                field.certainty,
            );
        }
        Ok(false) if fiber.len() == 1 => {
            return report(
                AlgebraicFiberPolynomialImageProjectionStatus::ConstantNonzeroFiber,
                Vec::new(),
                0,
                0,
                field.certainty,
            );
        }
        Ok(false) => {}
        Err(error) => {
            return algebraic_fiber_polynomial_image_error_report(error, 0, 0, field.certainty);
        }
    }
    let fiber_degree = fiber.len() - 1;
    if fiber_degree > config.max_fiber_degree
        || field.modulus().len() - 1 > config.max_retained_degree
    {
        return report(
            AlgebraicFiberPolynomialImageProjectionStatus::DegreeLimitExceeded,
            Vec::new(),
            fiber_degree,
            0,
            field.certainty,
        );
    }

    let image_coefficients = match local_image_coefficients(image, retained_parameter, &mut field) {
        Ok(coefficients) => coefficients,
        Err(error) => {
            return algebraic_fiber_polynomial_image_error_report(
                error,
                fiber_degree,
                0,
                field.certainty,
            );
        }
    };
    let Some(image_coefficients) = image_coefficients else {
        return report(
            AlgebraicFiberPolynomialImageProjectionStatus::IdenticallyZeroImageRelation,
            Vec::new(),
            fiber_degree,
            0,
            field.certainty,
        );
    };
    let image_degree = image_coefficients.degree();
    let image_degree_bound = match fiber_degree.checked_mul(image_degree) {
        Some(bound) => bound,
        None => {
            return report(
                AlgebraicFiberPolynomialImageProjectionStatus::DegreeLimitExceeded,
                Vec::new(),
                fiber_degree,
                usize::MAX,
                field.certainty,
            );
        }
    };
    if image_degree_bound > config.max_image_degree_bound {
        return report(
            AlgebraicFiberPolynomialImageProjectionStatus::DegreeLimitExceeded,
            Vec::new(),
            fiber_degree,
            image_degree_bound,
            field.certainty,
        );
    }
    let image_coefficients = match image_coefficients.into_field() {
        Ok(rows) => rows,
        Err(error) => {
            return algebraic_fiber_polynomial_image_error_report(
                error.into(),
                fiber_degree,
                image_degree_bound,
                field.certainty,
            );
        }
    };
    let mut norm_fiber = fiber;
    let mut identically_zero_fiber_factor = None;
    if crate::work_budget::consume(crate::work_budget::WorkKind::AlgebraicPromotion, 1).is_err() {
        return algebraic_fiber_polynomial_image_error_report(
            LocalFieldError::BudgetExhausted,
            fiber_degree,
            image_degree_bound,
            field.certainty,
        );
    }
    let primitive_image =
        match primitive_local_polynomial_image_norm(&norm_fiber, &image_coefficients, &mut field) {
            Ok(Some(image)) => image,
            Ok(None) => {
                let saturated = match saturate_identically_zero_image_fiber_factor(
                    &norm_fiber,
                    &image_coefficients,
                    retained_parameter,
                    &mut field,
                ) {
                    Ok(saturated) => saturated,
                    Err(error) => {
                        return algebraic_fiber_polynomial_image_error_report(
                            error,
                            fiber_degree,
                            image_degree_bound,
                            field.certainty,
                        );
                    }
                };
                let Some((residual_fiber, factor)) = saturated else {
                    return report(
                        AlgebraicFiberPolynomialImageProjectionStatus::Undecided,
                        Vec::new(),
                        fiber_degree,
                        image_degree_bound,
                        field.certainty,
                    );
                };
                identically_zero_fiber_factor = Some(factor);
                norm_fiber = residual_fiber;
                if norm_fiber.len() == 1 {
                    return AlgebraicFiberPolynomialImageProjectionReport {
                    status:
                        AlgebraicFiberPolynomialImageProjectionStatus::IdenticallyZeroImageRelation,
                    coefficients: Vec::new(),
                    retained_relation: None,
                    identically_zero_fiber_factor,
                    fiber_degree,
                    image_degree_bound,
                    certainty: field.certainty,
                };
                }
                match primitive_local_polynomial_image_norm(
                    &norm_fiber,
                    &image_coefficients,
                    &mut field,
                ) {
                    Ok(Some(image)) => image,
                    Ok(None) => {
                        return AlgebraicFiberPolynomialImageProjectionReport {
                            status: AlgebraicFiberPolynomialImageProjectionStatus::Undecided,
                            coefficients: Vec::new(),
                            retained_relation: None,
                            identically_zero_fiber_factor,
                            fiber_degree,
                            image_degree_bound,
                            certainty: field.certainty,
                        };
                    }
                    Err(error) => {
                        return algebraic_fiber_polynomial_image_error_report(
                            error,
                            fiber_degree,
                            image_degree_bound,
                            field.certainty,
                        );
                    }
                }
            }
            Err(error) => {
                return algebraic_fiber_polynomial_image_error_report(
                    error,
                    fiber_degree,
                    image_degree_bound,
                    field.certainty,
                );
            }
        };
    // Keep the two outcomes separate. Only global elimination may
    // fail while leaving a complete local candidate equation.
    use AlgebraicFiberPolynomialImageProjectionStatus as Status;
    let global = if !construct_global_image {
        Ok(Some(Vec::new()))
    } else if primitive_image
        .iter()
        .all(|coefficient| coefficient.len() <= 1)
    {
        reserved_row(primitive_image.len()).map(|mut row| {
            row.extend(
                primitive_image
                    .iter()
                    .map(|coefficient| coefficient.first().cloned().unwrap_or_else(Real::zero)),
            );
            Some(normalize_projective_image_polynomial(row))
        })
    } else {
        quotient_ring_fiber_resultant_polynomial(
            field.modulus(),
            &primitive_image,
            config.max_retained_degree,
            FiberNormScale::RootPolynomial,
        )
        .map(|polynomial| polynomial.map(normalize_projective_image_polynomial))
    };
    let retained_relation = match local_image_retained_relation(primitive_image) {
        Ok(relation) => relation,
        Err(error) => {
            return algebraic_fiber_polynomial_image_error_report(
                error.into(),
                fiber_degree,
                image_degree_bound,
                field.certainty,
            );
        }
    };
    let (status, coefficients) = match global {
        Ok(Some(row)) => (Status::Constructed, row),
        Ok(None) => (Status::Undecided, Vec::new()),
        Err(_) => (Status::StorageUnavailable, Vec::new()),
    };
    AlgebraicFiberPolynomialImageProjectionReport {
        status,
        coefficients,
        retained_relation: Some(retained_relation),
        identically_zero_fiber_factor,
        fiber_degree,
        image_degree_bound,
        certainty: field.certainty,
    }
}

/// Coefficients of the image equation grouped first by source-fiber power.
enum LocalImageCoefficients {
    /// An ordinary relation needs no selected-base arithmetic until degree admission.
    Scalars(
        /// Each row contains ascending powers of the image coordinate.
        Vec<Vec<Real>>,
    ),
    /// A rational map has already specialized its numerator and denominator at the retained base.
    Field(
        /// Each source power contributes a polynomial in the image coordinate over that base.
        Vec<LocalImagePolynomial>,
    ),
}

impl LocalImageCoefficients {
    /// Maximum image degree among all source-power rows, with zero for an empty collection.
    fn degree(&self) -> usize {
        match self {
            Self::Scalars(rows) => rows.iter().map(|row| row.len().saturating_sub(1)).max(),
            Self::Field(rows) => rows.iter().map(|row| row.len().saturating_sub(1)).max(),
        }
        .unwrap_or(0)
    }

    /// Lift scalar coefficients as constant field elements or move the already specialized rows.
    /// Reserve the lifted tables only after the image degree passes admission.
    fn into_field(self) -> Result<Vec<LocalImagePolynomial>, TryReserveError> {
        let rows = match self {
            Self::Field(rows) => return Ok(rows),
            Self::Scalars(rows) => rows,
        };
        let mut lifted = reserved_row(rows.len())?;
        for row in rows {
            let mut coefficients = reserved_row(row.len())?;
            for coefficient in row {
                coefficients.push(LocalFieldElement::constant(coefficient)?);
            }
            lifted.push(coefficients);
        }
        Ok(lifted)
    }
}

/// Source-fiber powers outside, image powers inside. Ordinary polynomial
/// images retain their scalar-coefficient path; rational maps specialize
/// both authored polynomials into the same selected coefficient field.
fn local_image_coefficients(
    image: FiberImageRelation<'_>,
    retained_parameter: CurveResultantParameter,
    field: &mut LocalAlgebraicField,
) -> Result<Option<LocalImageCoefficients>, LocalFieldError> {
    match image {
        FiberImageRelation::Polynomial(relation, image_parameter) => {
            let mut coefficients = fiber_coefficient_polynomials(relation, image_parameter)?;
            for row in &mut coefficients {
                trim_strict_exact_zero_storage(row);
            }
            while coefficients.len() > 1
                && coefficients
                    .last()
                    .is_some_and(|row| row.iter().all(strict_exact_zero_for_storage))
            {
                coefficients.pop();
            }
            if coefficients
                .iter()
                .flatten()
                .all(strict_exact_zero_for_storage)
            {
                return Ok(None);
            }
            Ok(Some(LocalImageCoefficients::Scalars(coefficients)))
        }
        FiberImageRelation::Rational(numerator, denominator) => {
            let mut numerator = local_fiber_polynomial(numerator, retained_parameter, field)?;
            let mut denominator = local_fiber_polynomial(denominator, retained_parameter, field)?;
            let length = numerator.len().max(denominator.len());
            numerator.try_reserve_exact(length - numerator.len())?;
            denominator.try_reserve_exact(length - denominator.len())?;
            for row in [&mut numerator, &mut denominator] {
                while row.len() < length {
                    row.push(LocalFieldElement::constant(Real::zero())?);
                }
            }
            let mut coefficients = reserved_row(length)?;
            for (mut n, d) in numerator.into_iter().zip(denominator) {
                n.negate();
                let mut row = array_row([n, d])?;
                trim_local_polynomial(&mut row, field)?;
                coefficients.push(row);
            }
            while coefficients.len() > 1
                && local_polynomial_is_zero(coefficients.last().expect("nonempty"), field)?
            {
                coefficients.pop();
            }
            if coefficients.len() == 1 && local_polynomial_is_zero(&coefficients[0], field)? {
                Ok(None)
            } else {
                Ok(Some(LocalImageCoefficients::Field(coefficients)))
            }
        }
    }
}

/// Take the determinant of multiplication by the image relation modulo the source fiber, then remove common coefficient content.
fn primitive_local_polynomial_image_norm(
    fiber: &[LocalFieldElement],
    image_coefficients: &[LocalImagePolynomial],
    field: &mut LocalAlgebraicField,
) -> Result<Option<Vec<Vec<Real>>>, LocalFieldError> {
    let fiber_degree = fiber
        .len()
        .checked_sub(1)
        .ok_or(LocalFieldError::Undecided)?;
    let matrix = local_polynomial_quotient_multiplication_matrix(fiber, image_coefficients, field)?;
    let local_image = local_polynomial_matrix_determinant(&matrix, fiber_degree, None, field)?;
    primitive_local_image_coefficients(local_image, field)
}

/// Removes source roots on which every image-parameter coefficient vanishes.
///
/// A polynomial `F(u)` independent of `z` divides `G(u,z)` over the selected
/// local field exactly when it divides every coefficient of `G` in `z`. Such
/// a factor makes the raw resultant identically zero but contributes no
/// isolated image roots. The returned factor remains explicit so the caller
/// can distinguish an unrelated conjugate component from its selected source
/// root lying on a genuinely positive-dimensional image.
fn saturate_identically_zero_image_fiber_factor(
    fiber: &[LocalFieldElement],
    image_coefficients: &[LocalImagePolynomial],
    retained_parameter: CurveResultantParameter,
    field: &mut LocalAlgebraicField,
) -> Result<Option<(Vec<LocalFieldElement>, BivariatePolynomial)>, LocalFieldError> {
    let image_coefficient_count = image_coefficients.iter().map(Vec::len).max().unwrap_or(1);
    let mut coefficients = reserved_row(image_coefficient_count)?;
    for image_power in 0..image_coefficient_count {
        let mut coefficient = reserved_row(image_coefficients.len())?;
        for source in image_coefficients {
            coefficient.push(match source.get(image_power) {
                Some(value) => value.copy_coefficients()?,
                None => LocalFieldElement::constant(Real::zero())?,
            });
        }
        trim_local_polynomial(&mut coefficient, field)?;
        if !local_polynomial_is_zero(&coefficient, field)? {
            coefficients.push(coefficient);
        }
    }
    // The GCD of the image-parameter coefficients is independent of the
    // residual source fiber. Compute it once, then intersect each successive
    // residual with that same content so every primary multiplicity is
    // removed even when the image contains the factor only once.
    let mut coefficients = coefficients.into_iter();
    let mut common_image_factor = coefficients
        .next()
        .map_or_else(local_image_polynomial_zero, Ok)?;
    for coefficient in coefficients {
        common_image_factor =
            local_polynomial_greatest_common_divisor(common_image_factor, coefficient, field)?;
        if common_image_factor.len() == 1 {
            break;
        }
    }
    let mut residual = copy_local_polynomial(fiber)?;
    loop {
        let common_factor = local_polynomial_greatest_common_divisor(
            copy_local_polynomial(&residual)?,
            copy_local_polynomial(&common_image_factor)?,
            field,
        )?;
        if common_factor.len() == 1 {
            break;
        }
        residual = local_polynomial_divide_exact(residual, &common_factor, field)?;
        if residual.len() == 1 {
            break;
        }
    }
    if residual.len() == fiber.len() {
        return Ok(None);
    }
    let factor = local_polynomial_divide_exact(copy_local_polynomial(fiber)?, &residual, field)?;
    let residual = local_polynomial_clear_denominators(residual, field)?;
    let factor = local_polynomial_clear_denominators(factor, field)?;
    let factor =
        local_fiber_to_bivariate(factor, retained_parameter)?.ok_or(LocalFieldError::Undecided)?;
    Ok(Some((residual, factor)))
}

/// Transpose image-power rows into a bivariate equation with the retained parameter first, trimming proved zero trailing powers.
/// Keep one shared padding zero and reserve each complete row before
/// moving coefficients. No partial transpose is a candidate relation.
fn local_image_retained_relation(
    image: Vec<Vec<Real>>,
) -> Result<BivariatePolynomial, TryReserveError> {
    let retained_count = image.iter().map(Vec::len).max().unwrap_or(1);
    let mut coefficients = reserved_row(retained_count)?;
    let zero = Real::zero();
    for _ in 0..retained_count {
        let mut row = reserved_row(image.len())?;
        row.resize(image.len(), zero.clone());
        coefficients.push(row);
    }
    for (image_power, coefficient) in image.into_iter().enumerate() {
        for (retained_power, value) in coefficient.into_iter().enumerate() {
            coefficients[retained_power][image_power] = value;
        }
    }
    for row in &mut coefficients {
        trim_strict_exact_zero_storage(row);
    }
    while coefficients.len() > 1
        && coefficients
            .last()
            .is_some_and(|row| row.iter().all(strict_exact_zero_for_storage))
    {
        coefficients.pop();
    }
    Ok(BivariatePolynomial::new(coefficients))
}

/// Trim proved trailing zeros and rescale by the leading coefficient’s inverse when available.
fn normalize_projective_image_polynomial(mut coefficients: Vec<Real>) -> Vec<Real> {
    trim_strict_exact_zero_storage(&mut coefficients);
    if let Some(leading) = coefficients.last().cloned()
        && let Ok(inverse) = Real::one() / leading
    {
        for coefficient in &mut coefficients {
            *coefficient *= &inverse;
        }
    }
    coefficients
}

/// Remove trailing coefficients with strict zero evidence, preserving the constant slot of a nonempty input.
fn trim_strict_exact_zero_storage(coefficients: &mut Vec<Real>) {
    while coefficients.len() > 1
        && coefficients
            .last()
            .is_some_and(strict_exact_zero_for_storage)
    {
        coefficients.pop();
    }
}

/// Ascending powers of an image coordinate with coefficients in the selected base field.
type LocalImagePolynomial = Vec<LocalFieldElement>;

/// Recognize zero without a field query when every scalar in the numerator is structurally zero.
fn local_field_element_is_structurally_zero(coefficient: &LocalFieldElement) -> bool {
    coefficient
        .numerator
        .iter()
        .all(|value| value.zero_status() == ZeroKnowledge::Zero)
}

/// Test whether every coefficient has an immediately zero numerator, including the empty polynomial.
fn local_image_polynomial_is_structurally_zero(polynomial: &[LocalFieldElement]) -> bool {
    polynomial
        .iter()
        .all(local_field_element_is_structurally_zero)
}

/// Copy a coefficient sequence without dropping explicit denominators.
/// Reserve both the sequence and its nested polynomial rows fallibly.
fn copy_local_polynomial(
    polynomial: &[LocalFieldElement],
) -> Result<LocalImagePolynomial, TryReserveError> {
    let mut row = reserved_row(polynomial.len())?;
    for coefficient in polynomial {
        row.push(coefficient.copy_coefficients()?);
    }
    Ok(row)
}

/// Construct the one-coefficient zero in the image variable.
fn local_image_polynomial_zero() -> Result<LocalImagePolynomial, TryReserveError> {
    array_row([LocalFieldElement::constant(Real::zero())?])
}

/// Construct the multiplicative identity as a constant of the current field.
fn local_image_polynomial_one(
    field: &LocalAlgebraicField,
) -> Result<LocalImagePolynomial, LocalFieldError> {
    Ok(array_row([LocalFieldElement::from_polynomial(
        array_row([Real::one()])?,
        field,
    )?])?)
}

/// Combine corresponding image powers over the selected field, using structural zeros before aligning or subtracting coefficients.
fn local_image_polynomial_add(
    first: &[LocalFieldElement],
    second: &[LocalFieldElement],
    subtract: bool,
    field: &mut LocalAlgebraicField,
) -> Result<LocalImagePolynomial, LocalFieldError> {
    if local_image_polynomial_is_structurally_zero(second) {
        return Ok(copy_local_polynomial(first)?);
    }
    if local_image_polynomial_is_structurally_zero(first) {
        return Ok(if subtract {
            local_image_polynomial_negated(second)?
        } else {
            copy_local_polynomial(second)?
        });
    }
    let mut result = reserved_row(first.len().max(second.len()))?;
    for power in 0..first.len().max(second.len()) {
        // At most one side needs padding. Borrow every stored coefficient,
        // including its selected-field denominator.
        let padding;
        let (left, right) = match (first.get(power), second.get(power)) {
            (Some(left), Some(right)) => (left, right),
            (Some(left), None) => {
                padding = LocalFieldElement::constant(Real::zero())?;
                (left, &padding)
            }
            (None, Some(right)) => {
                padding = LocalFieldElement::constant(Real::zero())?;
                (&padding, right)
            }
            (None, None) => unreachable!("power is below the larger coefficient count"),
        };
        result.push(if subtract {
            left.subtract(right, field)?
        } else {
            left.add(right, field)?
        });
    }
    trim_local_polynomial(&mut result, field)?;
    Ok(result)
}

/// Convolve image coefficients and skip structurally zero terms. The product length must fit in a machine index.
fn local_image_polynomial_multiply(
    first: &[LocalFieldElement],
    second: &[LocalFieldElement],
    field: &mut LocalAlgebraicField,
) -> Result<LocalImagePolynomial, LocalFieldError> {
    if local_image_polynomial_is_structurally_zero(first)
        || local_image_polynomial_is_structurally_zero(second)
    {
        return Ok(local_image_polynomial_zero()?);
    }
    let length = first
        .len()
        .checked_add(second.len())
        .and_then(|length| length.checked_sub(1))
        .ok_or(LocalFieldError::StorageUnavailable)?;
    let mut result: Vec<Option<LocalFieldElement>> = reserved_row(length)?;
    result.resize_with(length, || None);
    for (first_power, first_coefficient) in first.iter().enumerate() {
        if local_field_element_is_structurally_zero(first_coefficient) {
            continue;
        }
        for (second_power, second_coefficient) in second.iter().enumerate() {
            if local_field_element_is_structurally_zero(second_coefficient) {
                continue;
            }
            let product = first_coefficient.multiply(second_coefficient, field)?;
            let target = &mut result[first_power + second_power];
            match target {
                Some(retained) => *retained = retained.add(&product, field)?,
                None => *target = Some(product),
            }
        }
    }
    let mut product = reserved_row(length)?;
    for coefficient in result {
        product.push(match coefficient {
            Some(value) => value,
            None => LocalFieldElement::constant(Real::zero())?,
        });
    }
    trim_local_polynomial(&mut product, field)?;
    Ok(product)
}

/// Multiply each image coefficient by the same field element and trim the resulting degree on the selected sheet.
fn local_image_polynomial_scale(
    polynomial: &[LocalFieldElement],
    scale: &LocalFieldElement,
    field: &mut LocalAlgebraicField,
) -> Result<LocalImagePolynomial, LocalFieldError> {
    if local_image_polynomial_is_structurally_zero(polynomial)
        || local_field_element_is_structurally_zero(scale)
    {
        return Ok(local_image_polynomial_zero()?);
    }
    let mut result = reserved_row(polynomial.len())?;
    for coefficient in polynomial {
        result.push(coefficient.multiply(scale, field)?);
    }
    trim_local_polynomial(&mut result, field)?;
    Ok(result)
}

/// Clone the coefficient sequence with every numerator negated, retaining its denominators.
fn local_image_polynomial_negated(
    polynomial: &[LocalFieldElement],
) -> Result<LocalImagePolynomial, TryReserveError> {
    let mut row = copy_local_polynomial(polynomial)?;
    for coefficient in &mut row {
        coefficient.negate();
    }
    Ok(row)
}

/// Builds multiplication by one image relation in the pseudo-quotient ring
/// of the selected fiber. Pseudo-reduction uses only ring operations and one
/// shared power of the source leading coefficient, so every matrix entry
/// remains denominator-free in `K(α)`.
fn local_polynomial_quotient_multiplication_matrix(
    source: &[LocalFieldElement],
    relation: &[LocalImagePolynomial],
    field: &mut LocalAlgebraicField,
) -> Result<Vec<LocalImagePolynomial>, LocalFieldError> {
    let degree = source
        .len()
        .checked_sub(1)
        .ok_or(LocalFieldError::Undecided)?;
    let leading = source.last().ok_or(LocalFieldError::Undecided)?;
    if leading.is_zero(field)? {
        return Err(LocalFieldError::DivisionByZero);
    }
    let relation_degree = relation.len().saturating_sub(1);
    let matrix_len = degree
        .checked_mul(degree)
        .ok_or(LocalFieldError::StorageUnavailable)?;
    let product_len = degree
        .checked_add(relation_degree)
        .ok_or(LocalFieldError::StorageUnavailable)?;
    let mut matrix = reserved_row(matrix_len)?;
    // Every column writes exactly one entry per row. The private
    // placeholders never enter arithmetic or escape on error.
    matrix.resize_with(matrix_len, Vec::new);
    for column in 0..degree {
        let mut product = reserved_row(product_len)?;
        for _ in 0..product_len {
            product.push(local_image_polynomial_zero()?);
        }
        for (power, coefficient) in relation.iter().enumerate() {
            product[column + power] = copy_local_polynomial(coefficient)?;
        }
        for power in (degree..product_len).rev() {
            let eliminand = std::mem::take(&mut product[power]);
            let shift = power - degree;
            for coefficient in &mut product[..shift] {
                *coefficient = local_image_polynomial_scale(coefficient, leading, field)?;
            }
            for (source_power, source_coefficient) in source[..degree].iter().enumerate() {
                let index = shift + source_power;
                let retained = local_image_polynomial_scale(&product[index], leading, field)?;
                let removed = local_image_polynomial_scale(&eliminand, source_coefficient, field)?;
                product[index] = local_image_polynomial_add(&retained, &removed, true, field)?;
            }
        }
        for row in 0..degree {
            matrix[row * degree + column] = std::mem::take(&mut product[row]);
        }
    }
    Ok(matrix)
}

/// Multiply in the image variable and take the remainder when an additional source modulus is supplied.
fn local_image_polynomial_multiply_reduced(
    first: &[LocalFieldElement],
    second: &[LocalFieldElement],
    modulus: Option<&[LocalFieldElement]>,
    field: &mut LocalAlgebraicField,
) -> Result<LocalImagePolynomial, LocalFieldError> {
    let product = local_image_polynomial_multiply(first, second, field)?;
    match modulus {
        Some(modulus) => local_polynomial_remainder(product, modulus, field),
        None => Ok(product),
    }
}

/// Eliminates a manifest rational unit before expanding a determinant.
///
/// Schur reduction needs only this scalar's inverse, even when the source
/// quotient has zero divisors. Moving row r and column c to the front changes
/// the determinant by (-1)^(r+c). Every product keeps the same source modulus.
fn local_polynomial_matrix_scalar_unit_elimination(
    entries: &[LocalImagePolynomial],
    dimension: usize,
    modulus: Option<&[LocalFieldElement]>,
    field: &mut LocalAlgebraicField,
) -> Result<Option<LocalImagePolynomial>, LocalFieldError> {
    let Some((index, pivot)) = entries.iter().enumerate().find_map(|(index, entry)| {
        let [value] = entry.as_slice() else {
            return None;
        };
        let [constant] = value.numerator.as_slice() else {
            return None;
        };
        (value.denominator.is_none()
            && constant.exact_rational_ref().is_some()
            && !constant.definitely_zero())
        .then_some((index, constant))
    }) else {
        return Ok(None);
    };
    let pivot_row = index / dimension;
    let pivot_column = index % dimension;
    let inverse = LocalFieldElement::from_polynomial(
        array_row([(Real::one() / pivot).map_err(|_| LocalFieldError::Undecided)?])?,
        field,
    )?;
    // The caller already checked the enclosing square layout.
    let mut minor = reserved_row((dimension - 1) * (dimension - 1))?;
    for row in 0..dimension {
        if row == pivot_row {
            continue;
        }
        let multiplier = local_image_polynomial_scale(
            &entries[row * dimension + pivot_column],
            &inverse,
            field,
        )?;
        for column in 0..dimension {
            if column == pivot_column {
                continue;
            }
            let removed = local_image_polynomial_multiply_reduced(
                &multiplier,
                &entries[pivot_row * dimension + column],
                modulus,
                field,
            )?;
            minor.push(local_image_polynomial_add(
                &entries[row * dimension + column],
                &removed,
                true,
                field,
            )?);
        }
    }
    let determinant = local_polynomial_matrix_determinant(&minor, dimension - 1, modulus, field)?;
    let scale = if (pivot_row + pivot_column).is_multiple_of(2) {
        pivot.clone()
    } else {
        -pivot
    };
    Ok(Some(local_image_polynomial_scale(
        &determinant,
        &LocalFieldElement::from_polynomial(array_row([scale])?, field)?,
        field,
    )?))
}

/// Determinant over a commutative polynomial or source quotient ring.
/// Manifest rational units reduce source-quotient matrices first. Otherwise,
/// division-free Berkowitz arithmetic needs no inverse in the quotient ring.
/// A failed pivot proof can use that fallback while the work scope remains
/// live. A refused pivot table, denied refinement or cancellation
/// stops the determinant before another algorithm can run.
fn local_polynomial_matrix_determinant(
    entries: &[LocalImagePolynomial],
    dimension: usize,
    modulus: Option<&[LocalFieldElement]>,
    field: &mut LocalAlgebraicField,
) -> Result<LocalImagePolynomial, LocalFieldError> {
    if crate::work_budget::exhaustion().is_some() {
        return Err(LocalFieldError::BudgetExhausted);
    }
    if entries.len()
        != dimension
            .checked_mul(dimension)
            .ok_or(LocalFieldError::Undecided)?
    {
        return Err(LocalFieldError::Undecided);
    }
    if dimension > 2 && modulus.is_some() {
        let pivot =
            local_polynomial_matrix_scalar_unit_elimination(entries, dimension, modulus, field);
        if crate::work_budget::exhaustion().is_some() {
            return Err(LocalFieldError::BudgetExhausted);
        }
        match pivot {
            Ok(Some(determinant)) => return Ok(determinant),
            Err(
                error @ (LocalFieldError::BudgetExhausted | LocalFieldError::StorageUnavailable),
            ) => return Err(error),
            Ok(None) | Err(_) => {}
        }
    }
    let mut determinant = match dimension {
        0 => local_image_polynomial_one(field)?,
        1 => copy_local_polynomial(&entries[0])?,
        2 => {
            let diagonal =
                local_image_polynomial_multiply_reduced(&entries[0], &entries[3], modulus, field)?;
            let off_diagonal =
                local_image_polynomial_multiply_reduced(&entries[1], &entries[2], modulus, field)?;
            local_image_polynomial_add(&diagonal, &off_diagonal, true, field)?
        }
        _ => {
            let mut characteristic =
                local_polynomial_matrix_characteristic(entries, dimension, modulus, field)?;
            let mut determinant = characteristic.pop().ok_or(LocalFieldError::Undecided)?;
            if dimension % 2 == 1 {
                for coefficient in &mut determinant {
                    coefficient.negate();
                }
            }
            determinant
        }
    };
    trim_local_polynomial(&mut determinant, field)?;
    Ok(determinant)
}

/// Build the characteristic coefficients in descending degree by the division-free Berkowitz recurrence on a principal minor.
fn local_polynomial_matrix_characteristic(
    entries: &[LocalImagePolynomial],
    dimension: usize,
    modulus: Option<&[LocalFieldElement]>,
    field: &mut LocalAlgebraicField,
) -> Result<Vec<LocalImagePolynomial>, LocalFieldError> {
    if entries.len()
        != dimension
            .checked_mul(dimension)
            .ok_or(LocalFieldError::Undecided)?
    {
        return Err(LocalFieldError::Undecided);
    }
    if dimension == 0 {
        return Ok(array_row([local_image_polynomial_one(field)?])?);
    }
    if dimension == 1 {
        return Ok(array_row([
            local_image_polynomial_one(field)?,
            local_image_polynomial_negated(&entries[0])?,
        ])?);
    }

    let minor_dimension = dimension - 1;
    let mut minor = reserved_row(minor_dimension * minor_dimension)?;
    for row in 1..dimension {
        for column in 1..dimension {
            minor.push(copy_local_polynomial(&entries[row * dimension + column])?);
        }
    }
    let minor_characteristic =
        local_polynomial_matrix_characteristic(&minor, minor_dimension, modulus, field)?;

    let mut first_column = reserved_row(dimension + 1)?;
    first_column.push(local_image_polynomial_one(field)?);
    first_column.push(local_image_polynomial_negated(&entries[0])?);
    let row = &entries[1..dimension];
    let mut vector = reserved_row(minor_dimension)?;
    for source_row in 1..dimension {
        vector.push(copy_local_polynomial(&entries[source_row * dimension])?);
    }
    for power in 0..minor_dimension {
        let mut product: Option<LocalImagePolynomial> = None;
        for (left, right) in row.iter().zip(&vector) {
            if local_image_polynomial_is_structurally_zero(left)
                || local_image_polynomial_is_structurally_zero(right)
            {
                continue;
            }
            let term = local_image_polynomial_multiply_reduced(left, right, modulus, field)?;
            product = Some(match product {
                Some(product) => local_image_polynomial_add(&product, &term, false, field)?,
                None => term,
            });
        }
        let mut product = product.map_or_else(local_image_polynomial_zero, Ok)?;
        for coefficient in &mut product {
            coefficient.negate();
        }
        first_column.push(product);
        if power + 1 == minor_dimension {
            break;
        }
        let mut next = reserved_row(minor_dimension)?;
        for matrix_row in 0..minor_dimension {
            let mut value: Option<LocalImagePolynomial> = None;
            for matrix_column in 0..minor_dimension {
                if local_image_polynomial_is_structurally_zero(
                    &minor[matrix_row * minor_dimension + matrix_column],
                ) || local_image_polynomial_is_structurally_zero(&vector[matrix_column])
                {
                    continue;
                }
                let term = local_image_polynomial_multiply_reduced(
                    &minor[matrix_row * minor_dimension + matrix_column],
                    &vector[matrix_column],
                    modulus,
                    field,
                )?;
                value = Some(match value {
                    Some(value) => local_image_polynomial_add(&value, &term, false, field)?,
                    None => term,
                });
            }
            next.push(value.map_or_else(local_image_polynomial_zero, Ok)?);
        }
        vector = next;
    }

    let mut characteristic = reserved_row(dimension + 1)?;
    for output_power in 0..=dimension {
        let mut coefficient: Option<LocalImagePolynomial> = None;
        for source_power in 0..minor_characteristic.len().min(output_power + 1) {
            let factor = &first_column[output_power - source_power];
            if local_image_polynomial_is_structurally_zero(factor)
                || local_image_polynomial_is_structurally_zero(&minor_characteristic[source_power])
            {
                continue;
            }
            let term = local_image_polynomial_multiply_reduced(
                factor,
                &minor_characteristic[source_power],
                modulus,
                field,
            )?;
            coefficient = Some(match coefficient {
                Some(coefficient) => local_image_polynomial_add(&coefficient, &term, false, field)?,
                None => term,
            });
        }
        characteristic.push(coefficient.map_or_else(local_image_polynomial_zero, Ok)?);
    }
    Ok(characteristic)
}

/// Require denominator-free coefficients and remove common polynomial
/// content by exact division. A vanishing image has no primitive relation.
/// Refusing a GCD or division row stops before publishing any coefficients.
fn primitive_local_image_coefficients(
    mut image: LocalImagePolynomial,
    field: &mut LocalAlgebraicField,
) -> Result<Option<Vec<Vec<Real>>>, LocalFieldError> {
    trim_local_polynomial(&mut image, field)?;
    if image.len() == 1 && image[0].is_zero(field)? {
        return Ok(None);
    }
    if image
        .iter()
        .any(|coefficient| coefficient.denominator.is_some())
    {
        return Err(LocalFieldError::Undecided);
    }
    let mut content = None;
    for coefficient in &image {
        if coefficient.is_zero(field)? {
            continue;
        }
        content = Some(match content {
            Some(content) => {
                gcd_for_proof(content, copy_row(&coefficient.numerator)?, field.policy)?
            }
            None => copy_row(&coefficient.numerator)?,
        });
        if content.as_ref().is_some_and(|content| content.len() == 1) {
            break;
        }
    }
    let content = content.ok_or(LocalFieldError::Undecided)?;
    let mut rows = reserved_row(image.len())?;
    for coefficient in image {
        if coefficient.is_zero(field)? {
            rows.push(array_row([Real::zero()])?);
            continue;
        }
        if content.len() == 1 && content[0] == Real::one() {
            rows.push(coefficient.numerator);
            continue;
        }
        let (quotient, remainder) =
            divide_for_proof(coefficient.numerator, &content, field.policy)?;
        for coefficient in &remainder {
            if coefficient.zero_status() != ZeroKnowledge::Zero
                && field.compare(coefficient, &Real::zero())? != Ordering::Equal
            {
                return Err(LocalFieldError::Undecided);
            }
        }
        rows.push(quotient);
    }
    Ok(Some(rows))
}

/// Preserve the degree reached and its bound while returning the failure with no image or retained relation.
fn algebraic_fiber_polynomial_image_error_report(
    error: LocalFieldError,
    fiber_degree: usize,
    image_degree_bound: usize,
    certainty: Certainty,
) -> AlgebraicFiberPolynomialImageProjectionReport {
    let status = match error {
        LocalFieldError::InvalidEvidence | LocalFieldError::InvalidInterval => {
            AlgebraicFiberPolynomialImageProjectionStatus::InvalidEvidence
        }
        LocalFieldError::UnsupportedCoefficient => {
            AlgebraicFiberPolynomialImageProjectionStatus::UnsupportedCoefficient
        }
        LocalFieldError::StorageUnavailable => {
            AlgebraicFiberPolynomialImageProjectionStatus::StorageUnavailable
        }
        LocalFieldError::BudgetExhausted => {
            AlgebraicFiberPolynomialImageProjectionStatus::BudgetExhausted
        }
        LocalFieldError::DivisionByZero | LocalFieldError::Undecided => {
            AlgebraicFiberPolynomialImageProjectionStatus::Undecided
        }
    };
    AlgebraicFiberPolynomialImageProjectionReport {
        status,
        coefficients: Vec::new(),
        retained_relation: None,
        identically_zero_fiber_factor: None,
        fiber_degree,
        image_degree_bound,
        certainty,
    }
}

/// Projects one bivariate fiber through a degree-bounded algebraic quotient ring.
///
/// This path avoids the generic bivariate interpolation grid by constructing a
/// quotient matrix. Its dimension is the retained root’s defining-polynomial
/// degree. The entry polynomials and their coefficients can still grow. As with any resultant, roots contributed
/// by other defining-polynomial branches remain candidates that the caller
/// must replay against the selected root.
///
/// Rational data use an integer fraction-free determinant. Other supported exact
/// coefficients use a subset determinant with exponentially many states.
/// `max_source_degree` bounds the matrix dimension. The norm retains its roots
/// and multiplicities up to a nonzero constant scale.
/// Admission always replays the retained payload under the strict policy.
/// The projection charges one promotion. A denied promotion or exhausted norm
/// construction returns `BudgetExhausted` with no coefficients. Refused
/// storage while replaying the retained selection returns `StorageUnavailable`
/// before degree checks or determinant construction. A first-axis
/// projection also checks storage for the transposed input rows.
/// A second-axis projection borrows the input grid directly.
pub fn project_bivariate_fiber_at_algebraic_parameter(
    polynomial: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    retained_root: &AlgebraicRootRepresentation,
    max_source_degree: usize,
) -> AlgebraicFiberProjectionReport {
    if crate::work_budget::consume(crate::work_budget::WorkKind::AlgebraicPromotion, 1).is_err() {
        return AlgebraicFiberProjectionReport {
            status: AlgebraicFiberProjectionStatus::BudgetExhausted,
            coefficients: Vec::new(),
        };
    }
    // This quotient-ring norm needs only the immutable defining polynomial.
    // Share the exact LocalAlgebraicField admission boundary, then avoid
    // cloning the complete refinable root and constructing an unused cache.
    if let Err(error) = replay_local_algebraic_field_selection(retained_root) {
        return AlgebraicFiberProjectionReport {
            status: match error {
                LocalFieldError::InvalidEvidence => AlgebraicFiberProjectionStatus::InvalidEvidence,
                LocalFieldError::StorageUnavailable => {
                    AlgebraicFiberProjectionStatus::StorageUnavailable
                }
                LocalFieldError::BudgetExhausted => AlgebraicFiberProjectionStatus::BudgetExhausted,
                _ => AlgebraicFiberProjectionStatus::Undecided,
            },
            coefficients: Vec::new(),
        };
    }
    let degree = retained_root.polynomial_coefficients.len() - 1;
    if degree > max_source_degree {
        return AlgebraicFiberProjectionReport {
            status: AlgebraicFiberProjectionStatus::DegreeLimitExceeded {
                degree,
                limit: max_source_degree,
            },
            coefficients: Vec::new(),
        };
    }
    let project = |rows: &[Vec<Real>]| {
        quotient_ring_fiber_resultant_polynomial(
            &retained_root.polynomial_coefficients,
            rows,
            max_source_degree,
            FiberNormScale::RootPolynomial,
        )
    };
    let coefficients = match retained_parameter {
        CurveResultantParameter::First => {
            fiber_coefficient_polynomials(polynomial, retained_parameter)
                .and_then(|rows| project(&rows))
        }
        CurveResultantParameter::Second => project(&polynomial.coefficients),
    };
    if crate::work_budget::exhaustion().is_some() {
        return AlgebraicFiberProjectionReport {
            status: AlgebraicFiberProjectionStatus::BudgetExhausted,
            coefficients: Vec::new(),
        };
    }
    match coefficients {
        Ok(Some(coefficients)) => AlgebraicFiberProjectionReport {
            status: AlgebraicFiberProjectionStatus::Constructed,
            coefficients,
        },
        failure => AlgebraicFiberProjectionReport {
            status: if failure.is_err() {
                AlgebraicFiberProjectionStatus::StorageUnavailable
            } else {
                AlgebraicFiberProjectionStatus::Undecided
            },
            coefficients: Vec::new(),
        },
    }
}

/// Return denominator-free numerators in the requested axis order. An explicit field denominator prevents direct polynomial export.
/// A refused row interrupts export before any coefficient grid is published.
fn local_fiber_to_bivariate(
    fiber: Vec<LocalFieldElement>,
    retained_parameter: CurveResultantParameter,
) -> Result<Option<BivariatePolynomial>, TryReserveError> {
    if fiber
        .iter()
        .any(|coefficient| coefficient.denominator.is_some())
    {
        return Ok(None);
    }
    let coefficients = match retained_parameter {
        CurveResultantParameter::First => {
            let retained_count = fiber
                .iter()
                .map(|coefficient| coefficient.numerator.len())
                .max()
                .unwrap_or(0);
            let fiber_count = fiber.len();
            let mut coefficients = reserved_row(retained_count)?;
            for _ in 0..retained_count {
                coefficients.push(reserved_row(fiber_count)?);
            }
            for coefficient in fiber {
                let mut numerator = coefficient.numerator.into_iter();
                for retained_row in &mut coefficients {
                    retained_row.push(numerator.next().unwrap_or_else(Real::zero));
                }
                debug_assert!(numerator.next().is_none());
            }
            coefficients
        }
        CurveResultantParameter::Second => {
            let mut rows = reserved_row(fiber.len())?;
            rows.extend(fiber.into_iter().map(|coefficient| coefficient.numerator));
            rows
        }
    };
    Ok(Some(BivariatePolynomial::new(coefficients)))
}

/// Return a failed diagonal deflation with zero removed factors and no residual polynomial.
fn diagonal_deflation_error_report(
    error: LocalFieldError,
    certainty: Certainty,
) -> AlgebraicFiberDiagonalDeflationReport {
    let status = match error {
        LocalFieldError::InvalidEvidence | LocalFieldError::InvalidInterval => {
            AlgebraicFiberDiagonalDeflationStatus::InvalidEvidence
        }
        LocalFieldError::UnsupportedCoefficient => {
            AlgebraicFiberDiagonalDeflationStatus::UnsupportedCoefficient
        }
        LocalFieldError::DivisionByZero | LocalFieldError::Undecided => {
            AlgebraicFiberDiagonalDeflationStatus::Undecided
        }
        LocalFieldError::StorageUnavailable => {
            AlgebraicFiberDiagonalDeflationStatus::StorageUnavailable
        }
        LocalFieldError::BudgetExhausted => AlgebraicFiberDiagonalDeflationStatus::BudgetExhausted,
    };
    AlgebraicFiberDiagonalDeflationReport {
        status,
        multiplicity: 0,
        reduced_polynomial: None,
        certainty,
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
/// Select the counting rule after checking the order of the query bounds.
enum FiberIntervalEndpoints {
    /// A root at either boundary prevents an open-interval count.
    RejectRoots,
    /// Include distinct roots at both ends of a closed interval.
    IncludeRoots,
    /// The two closed bounds were proved equal. Evaluate this one point.
    Singleton,
}

/// Replay one retained base, check the bounds, then count the roots of one equation or the common roots of a pair.
fn count_bivariate_fiber_system_roots(
    polynomials: &[&BivariatePolynomial],
    retained_parameter: CurveResultantParameter,
    retained_root: &AlgebraicRootRepresentation,
    fiber_lower: &Real,
    fiber_upper: &Real,
    endpoints: FiberIntervalEndpoints,
    policy: PredicatePolicy,
) -> AlgebraicFiberRootCountReport {
    let mut field = match LocalAlgebraicField::new(retained_root, policy) {
        Ok(field) => field,
        Err(error) => {
            return fiber_root_count_error_report(error, 0, 0, Certainty::Exact);
        }
    };
    let endpoints = match field.compare(fiber_lower, fiber_upper) {
        Ok(Ordering::Less) => endpoints,
        Ok(Ordering::Equal) if endpoints == FiberIntervalEndpoints::IncludeRoots => {
            FiberIntervalEndpoints::Singleton
        }
        Ok(Ordering::Equal | Ordering::Greater) => {
            return fiber_root_count_error_report(
                LocalFieldError::InvalidInterval,
                0,
                field.refinement_steps,
                field.certainty,
            );
        }
        Err(error) => {
            return fiber_root_count_error_report(
                error,
                0,
                field.refinement_steps,
                field.certainty,
            );
        }
    };
    let outcome = match polynomials {
        [polynomial] => count_fiber_roots(
            polynomial,
            retained_parameter,
            fiber_lower,
            fiber_upper,
            endpoints,
            &mut field,
        ),
        [first, second] => count_common_fiber_roots(
            first,
            second,
            retained_parameter,
            fiber_lower,
            fiber_upper,
            endpoints,
            &mut field,
        ),
        _ => Err(LocalFieldError::Undecided),
    };
    fiber_root_count_outcome_report(outcome, &field)
}

/// Attach the shared field’s refinement and certainty evidence to a count, locus or failure.
fn fiber_root_count_outcome_report(
    outcome: Result<LocalRootCountOutcome, LocalFieldError>,
    field: &LocalAlgebraicField,
) -> AlgebraicFiberRootCountReport {
    match outcome {
        Ok(LocalRootCountOutcome::Counted {
            count,
            sequence_length,
        }) => fiber_root_count_report(
            AlgebraicFiberRootCountStatus::Counted,
            Some(count),
            sequence_length,
            field.refinement_steps,
            field.certainty,
            None,
        ),
        Ok(LocalRootCountOutcome::IdenticallyZeroFiber) => fiber_root_count_report(
            AlgebraicFiberRootCountStatus::IdenticallyZeroFiber,
            None,
            0,
            field.refinement_steps,
            field.certainty,
            Some("every specialized fiber coefficient vanishes at the retained root"),
        ),
        Ok(LocalRootCountOutcome::EndpointRoot { sequence_length }) => fiber_root_count_report(
            AlgebraicFiberRootCountStatus::EndpointRoot,
            None,
            sequence_length,
            field.refinement_steps,
            field.certainty,
            Some("the specialized fiber has a root on an interval endpoint"),
        ),
        Err(error) => {
            fiber_root_count_error_report(error, 0, field.refinement_steps, field.certainty)
        }
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
/// Outcome of counting on one specialized fiber before adding its field receipt.
enum LocalRootCountOutcome {
    /// A finite count for the requested interval.
    Counted {
        /// Distinct roots, with multiplicity ignored.
        count: usize,
        /// Number of Sturm rows, or the direct path’s reported length.
        sequence_length: usize,
    },
    /// Every coefficient specializes to zero on this sheet.
    IdenticallyZeroFiber,
    /// A zero at either bound prevents an open-interval count.
    EndpointRoot {
        /// Number of Sturm rows prepared for this query.
        sequence_length: usize,
    },
}

/// Prepared counting authority shared across a batch of open intervals.
enum LocalOpenIntervalRootCount {
    /// Every point satisfies the specialized equation.
    IdenticallyZeroFiber,
    /// The specialized constant is nonzero and excludes all roots.
    Constant,
    /// Nonconstant fiber followed by its signed Sturm rows.
    Sturm(
        /// Outer vectors are rows. Inner coefficients ascend in fiber degree.
        Vec<Vec<LocalFieldElement>>,
    ),
}

impl LocalOpenIntervalRootCount {
    /// Report zero for a vanishing equation, one for a nonzero constant, or the prepared chain length.
    fn sequence_length(&self) -> usize {
        match self {
            Self::IdenticallyZeroFiber => 0,
            Self::Constant => 1,
            Self::Sturm(sequence) => sequence.len(),
        }
    }
}

/// First failed condition in local arithmetic or a query on its selected real sheet.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum LocalFieldError {
    /// A claimed selection or source relation failed replay.
    InvalidEvidence,
    /// The bounds failed the endpoint convention required by the operation.
    InvalidInterval,
    /// The coefficient representation cannot supply the requested operation or export.
    UnsupportedCoefficient,
    /// A required divisor vanishes at the selected root.
    DivisionByZero,
    /// A necessary sign, identity or arithmetic operation could not be certified.
    Undecided,
    /// The enclosing resource scope denied work or was already exhausted.
    BudgetExhausted,
    /// A coefficient row, proof table or inverse or transport cache entry could not be reserved.
    StorageUnavailable,
}

impl From<TryReserveError> for LocalFieldError {
    /// A refused polynomial or matrix row stops the current proof.
    fn from(_: TryReserveError) -> Self {
        Self::StorageUnavailable
    }
}

impl From<SturmError> for LocalFieldError {
    /// Preserve a refused proof table. Other failed counts leave the
    /// local sign open to the complete chain.
    fn from(error: SturmError) -> Self {
        match error {
            SturmError::StorageUnavailable => Self::StorageUnavailable,
            _ => Self::Undecided,
        }
    }
}

/// Read a certified sign or request further separation for a zero-containing interval. Preserve invalid evidence and undecided point signs.
fn local_evaluation_sign(
    evaluation: &AlgebraicRootPolynomialEvaluationReport,
) -> Result<Option<Ordering>, LocalFieldError> {
    if let Some(sign) = evaluation.sign {
        return Ok(Some(sign));
    }
    match evaluation.status {
        AlgebraicRootPolynomialEvaluationStatus::IntervalContainsZero => Ok(None),
        AlgebraicRootPolynomialEvaluationStatus::InvalidEvidence => {
            Err(LocalFieldError::InvalidEvidence)
        }
        AlgebraicRootPolynomialEvaluationStatus::InvalidPolynomial => {
            Err(LocalFieldError::UnsupportedCoefficient)
        }
        AlgebraicRootPolynomialEvaluationStatus::Undecided
        | AlgebraicRootPolynomialEvaluationStatus::EvaluatedExactRationalWitness
        | AlgebraicRootPolynomialEvaluationStatus::EvaluatedExactRealWitness
        | AlgebraicRootPolynomialEvaluationStatus::IntervalCertifiedPositive
        | AlgebraicRootPolynomialEvaluationStatus::IntervalCertifiedNegative => {
            Err(LocalFieldError::Undecided)
        }
    }
}

/// Specialize one equation at the retained parameter and apply the requested endpoint ownership.
fn count_fiber_roots(
    polynomial: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    fiber_lower: &Real,
    fiber_upper: &Real,
    endpoints: FiberIntervalEndpoints,
    field: &mut LocalAlgebraicField,
) -> Result<LocalRootCountOutcome, LocalFieldError> {
    let first = local_fiber_polynomial(polynomial, retained_parameter, field)?;
    count_local_polynomial_roots(first, fiber_lower, fiber_upper, endpoints, field)
}

/// Keep a nonzero scalar equation factor out of a selected-field GCD when
/// the original arithmetic did not decide. Every coefficient ratio must have
/// an exact rational proof; a declined projection leaves the original outcome.
/// Missing normalization storage stops the local count before retry.
fn rational_projective_fiber_equation(
    polynomial: &BivariatePolynomial,
) -> Result<Option<Cow<'_, BivariatePolynomial>>, LocalFieldError> {
    if polynomial
        .coefficients
        .iter()
        .flatten()
        .all(|coefficient| coefficient.exact_rational_ref().is_some())
    {
        return Ok(Some(Cow::Borrowed(polynomial)));
    }
    let Some((mut normalized, _)) =
        crate::curve_resultant::normalize_bivariate_projective_scale(polynomial)?
    else {
        return Ok(None);
    };
    for coefficient in normalized.coefficients.iter_mut().flatten() {
        let Some(value) = coefficient.exact_rational_normal_form() else {
            return Ok(None);
        };
        *coefficient = value.into();
    }
    Ok(Some(Cow::Owned(normalized)))
}

/// Count on the selected sheet first. Retry an undecided GCD only when exact constant-scale
/// normalization yields a different rational equation pair with the same fiber roots.
fn count_common_fiber_roots(
    first: &BivariatePolynomial,
    second: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    fiber_lower: &Real,
    fiber_upper: &Real,
    endpoints: FiberIntervalEndpoints,
    field: &mut LocalAlgebraicField,
) -> Result<LocalRootCountOutcome, LocalFieldError> {
    let outcome = count_common_fiber_roots_once(
        first,
        second,
        retained_parameter,
        fiber_lower,
        fiber_upper,
        endpoints,
        field,
    );
    if !matches!(outcome, Err(LocalFieldError::Undecided)) {
        return outcome;
    }
    let (Some(first), Some(second)) = (
        rational_projective_fiber_equation(first)?,
        rational_projective_fiber_equation(second)?,
    ) else {
        return outcome;
    };
    if matches!(&first, Cow::Borrowed(_)) && matches!(&second, Cow::Borrowed(_)) {
        return outcome;
    }
    // Projective normalization proves its scalar divisor nonzero under STRICT.
    // It is independent of both parameters, so it preserves common roots and
    // multiplicities on this same selected sheet, including degree drops.
    count_common_fiber_roots_once(
        &first,
        &second,
        retained_parameter,
        fiber_lower,
        fiber_upper,
        endpoints,
        field,
    )
}

/// Specialize both equations, handle vanishing fibers and count the roots of their common divisor with the supplied endpoint rule.
fn count_common_fiber_roots_once(
    first: &BivariatePolynomial,
    second: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    fiber_lower: &Real,
    fiber_upper: &Real,
    endpoints: FiberIntervalEndpoints,
    field: &mut LocalAlgebraicField,
) -> Result<LocalRootCountOutcome, LocalFieldError> {
    let first = local_fiber_polynomial(first, retained_parameter, field)?;
    let second = local_fiber_polynomial(second, retained_parameter, field)?;
    let first_is_zero = local_polynomial_is_zero(&first, field)?;
    let second_is_zero = local_polynomial_is_zero(&second, field)?;
    match (first_is_zero, second_is_zero) {
        (true, true) => return Ok(LocalRootCountOutcome::IdenticallyZeroFiber),
        (true, false) => {
            return count_local_polynomial_roots(
                second,
                fiber_lower,
                fiber_upper,
                endpoints,
                field,
            );
        }
        (false, true) => {
            return count_local_polynomial_roots(first, fiber_lower, fiber_upper, endpoints, field);
        }
        (false, false) => {}
    }
    if first.len() == 1 || second.len() == 1 {
        return Ok(LocalRootCountOutcome::Counted {
            count: 0,
            sequence_length: 1,
        });
    }
    // A constant modular GCD of the resultant and the entire defining
    // polynomial excludes a common root on every conjugate sheet.
    if first.iter().chain(&second).all(|c| c.denominator.is_none())
        && crate::modular_gcd::algebraic_extension_polynomials_certainly_coprime(
            first.iter().map(|c| c.numerator.as_slice()),
            second.iter().map(|c| c.numerator.as_slice()),
            &field.root.polynomial_coefficients,
        )?
    {
        return Ok(LocalRootCountOutcome::Counted {
            count: 0,
            sequence_length: 1,
        });
    }
    let gcd = local_polynomial_greatest_common_divisor(first, second, field)?;
    count_local_polynomial_roots(gcd, fiber_lower, fiber_upper, endpoints, field)
}

/// Group coefficients by the remaining coordinate, specialize the retained axis and remove powers whose coefficients vanish on this sheet.
fn local_fiber_polynomial(
    polynomial: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    field: &mut LocalAlgebraicField,
) -> Result<Vec<LocalFieldElement>, LocalFieldError> {
    let coefficients = fiber_coefficient_polynomials(polynomial, retained_parameter)?;
    let mut specialized = reserved_row(coefficients.len().max(1))?;
    for coefficient in coefficients {
        specialized.push(LocalFieldElement::from_polynomial(coefficient, field)?);
    }
    trim_local_polynomial(&mut specialized, field)?;
    Ok(specialized)
}

/// Test the coefficient of a trimmed constant fiber. A trimmed nonconstant fiber has a nonzero leading term.
fn local_polynomial_is_zero(
    polynomial: &[LocalFieldElement],
    field: &mut LocalAlgebraicField,
) -> Result<bool, LocalFieldError> {
    Ok(polynomial.len() == 1 && polynomial[0].is_zero(field)?)
}

/// Count distinct roots of the specialized polynomial. Evaluate a closed point directly and deflate owned endpoint roots before counting the interior.
fn count_local_polynomial_roots(
    mut first: Vec<LocalFieldElement>,
    fiber_lower: &Real,
    fiber_upper: &Real,
    endpoints: FiberIntervalEndpoints,
    field: &mut LocalAlgebraicField,
) -> Result<LocalRootCountOutcome, LocalFieldError> {
    if local_polynomial_is_zero(&first, field)? {
        return Ok(LocalRootCountOutcome::IdenticallyZeroFiber);
    }
    if endpoints == FiberIntervalEndpoints::Singleton {
        let sign = local_polynomial_sign_at(&first, fiber_lower, field)?;
        return Ok(LocalRootCountOutcome::Counted {
            count: usize::from(sign == Ordering::Equal),
            sequence_length: 0,
        });
    }
    if first.len() == 1 {
        return Ok(LocalRootCountOutcome::Counted {
            count: 0,
            sequence_length: 1,
        });
    }

    let mut endpoint_root_count = 0_usize;
    if endpoints == FiberIntervalEndpoints::IncludeRoots {
        let (deflated, had_root) = deflate_local_polynomial_at_point(first, fiber_lower, field)?;
        first = deflated;
        endpoint_root_count += usize::from(had_root);
        let (deflated, had_root) = deflate_local_polynomial_at_point(first, fiber_upper, field)?;
        first = deflated;
        endpoint_root_count += usize::from(had_root);
        if first.len() == 1 {
            return Ok(LocalRootCountOutcome::Counted {
                count: endpoint_root_count,
                sequence_length: 1,
            });
        }
    }

    let sequence = local_sturm_sequence(first, field)?;
    if endpoints == FiberIntervalEndpoints::RejectRoots {
        return count_local_sturm_sequence_roots(&sequence, fiber_lower, fiber_upper, field);
    }
    let sequence_length = sequence.len();
    let lower_variations = local_sign_variations(&sequence, fiber_lower, field)?;
    let upper_variations = local_sign_variations(&sequence, fiber_upper, field)?;
    let count = lower_variations
        .checked_sub(upper_variations)
        .and_then(|count| count.checked_add(endpoint_root_count))
        .ok_or(LocalFieldError::Undecided)?;
    Ok(LocalRootCountOutcome::Counted {
        count,
        sequence_length,
    })
}

/// Classify constant fibers once, or prepare a shared Sturm chain for independent open-interval queries.
fn prepare_local_open_interval_root_count(
    first: Vec<LocalFieldElement>,
    field: &mut LocalAlgebraicField,
) -> Result<LocalOpenIntervalRootCount, LocalFieldError> {
    if local_polynomial_is_zero(&first, field)? {
        return Ok(LocalOpenIntervalRootCount::IdenticallyZeroFiber);
    }
    if first.len() == 1 {
        return Ok(LocalOpenIntervalRootCount::Constant);
    }
    Ok(LocalOpenIntervalRootCount::Sturm(local_sturm_sequence(
        first, field,
    )?))
}

/// Specialize a rational subresultant sequence only after STRICT replay of
/// its leading coefficients. Exact polynomial division commutes with this
/// specialization while its divisors remain nonzero; a whole zero row proves
/// termination. A nonzero row losing degree retains the general field path.
/// Refused rows and work limits stop before the field fallback. Merge
/// strict sign evidence only after accepting the entire required prefix.
fn rational_local_subresultant_rows(
    first: &[LocalFieldElement],
    second: &[LocalFieldElement],
    field: &mut LocalAlgebraicField,
) -> Result<Option<Vec<Vec<LocalFieldElement>>>, LocalFieldError> {
    if first
        .iter()
        .chain(second)
        .any(|coefficient| coefficient.denominator.is_some())
    {
        return Ok(None);
    }
    let mut build = || {
        let mut proof = LocalAlgebraicField::new(&field.root, PredicatePolicy::STRICT)?;
        if first
            .last()
            .ok_or(LocalFieldError::Undecided)?
            .is_zero(&mut proof)?
        {
            return Err(LocalFieldError::Undecided);
        }
        let mut sequence = Vec::new();
        let retain = |coefficients: Vec<Vec<Real>>| {
            let degree = coefficients.len();
            let mut row = reserved_row(degree)?;
            for coefficient in coefficients {
                row.push(LocalFieldElement::from_polynomial(coefficient, &proof)?);
            }
            trim_local_polynomial(&mut row, &mut proof)?;
            if local_polynomial_is_zero(&row, &mut proof)? {
                return (!sequence.is_empty())
                    .then_some(false)
                    .ok_or(LocalFieldError::Undecided);
            }
            if row.len() != degree {
                return Err(LocalFieldError::Undecided);
            }
            sequence.try_reserve(1)?;
            sequence.push(row);
            Ok(true)
        };
        crate::integer_interpolation::rational_fiber_subresultants(
            first.iter().map(|c| c.numerator.as_slice()),
            second.iter().map(|c| c.numerator.as_slice()),
            retain,
        )?
        .ok_or(LocalFieldError::Undecided)?;
        proof
            .signed_polynomials
            .try_reserve(field.signed_polynomials.len())?;
        // Keep prior inverses and sign evidence; place the new STRICT decisions
        // first when an earlier policy-dependent query used the same polynomial.
        proof
            .signed_polynomials
            .append(&mut field.signed_polynomials);
        field.signed_polynomials = proof.signed_polynomials;
        field.root = proof.root;
        field.refinement_steps += proof.refinement_steps;
        field.observe_certainty(proof.certainty);
        Ok(sequence)
    };
    match build() {
        Ok(sequence) => Ok(Some(sequence)),
        Err(error @ (LocalFieldError::StorageUnavailable | LocalFieldError::BudgetExhausted)) => {
            Err(error)
        }
        Err(_) => Ok(None),
    }
}

/// Build a signed Sturm chain in the selected field, trying a rational subresultant sequence before local division.
fn local_sturm_sequence(
    first: Vec<LocalFieldElement>,
    field: &mut LocalAlgebraicField,
) -> Result<Vec<Vec<LocalFieldElement>>, LocalFieldError> {
    let second = derivative_local_polynomial(&first, field)?;
    if let Some(mut rows) = rational_local_subresultant_rows(&first, &second, field)? {
        // With consecutive degrees, every Brown PRS divisor is a square.
        // The signed Sturm rows therefore have signs +,-,-,+,+,-,-,...
        // after F. Degree gaps retain the general signed field sequence.
        if std::iter::once(&first)
            .chain(&rows)
            .zip(&rows)
            .all(|(previous, next)| previous.len() == next.len() + 1)
        {
            for (index, row) in rows.iter_mut().enumerate() {
                if index.div_ceil(2) % 2 == 1 {
                    for coefficient in row {
                        coefficient.negate();
                    }
                }
            }
            let mut sequence = reserved_row(rows.len() + 1)?;
            sequence.push(first);
            sequence.extend(rows);
            return Ok(sequence);
        }
    }
    let mut sequence = array_row([first, second])?;
    loop {
        let Some(last) = sequence.last() else {
            return Err(LocalFieldError::Undecided);
        };
        if last.len() == 1 {
            break;
        }
        let previous = copy_local_polynomial(&sequence[sequence.len() - 2])?;
        let mut remainder = local_polynomial_remainder(previous, last, field)?;
        if remainder.len() == 1 && remainder[0].is_zero(field)? {
            break;
        }
        for coefficient in &mut remainder {
            coefficient.negate();
        }
        let sign = remainder
            .last()
            .ok_or(LocalFieldError::Undecided)?
            .sign(field)?;
        let leading = match sign {
            Ordering::Less => Real::from(-1_i8),
            Ordering::Greater => Real::one(),
            Ordering::Equal => return Err(LocalFieldError::DivisionByZero),
        };
        sequence.try_reserve(1)?;
        sequence.push(normalize_local_polynomial(remainder, leading, field)?);
    }
    Ok(sequence)
}

/// Fixes a nonzero polynomial's leading coefficient to the requested unit.
/// Sturm supplies the original sign so its scale is positive; a GCD needs
/// only monic normalization and introduces no additional sign decision.
fn normalize_local_polynomial(
    mut polynomial: Vec<LocalFieldElement>,
    unit: Real,
    field: &mut LocalAlgebraicField,
) -> Result<Vec<LocalFieldElement>, LocalFieldError> {
    let leading = polynomial.pop().ok_or(LocalFieldError::Undecided)?;
    let normalized = LocalFieldElement::from_polynomial(vec![unit], field)?;
    if !polynomial.is_empty() {
        let scale = normalized.divide_after_nonzero(&leading, field)?;
        for coefficient in &mut polynomial {
            *coefficient = coefficient.multiply(&scale, field)?;
        }
    }
    polynomial.push(normalized);
    Ok(polynomial)
}

/// Subtract endpoint variations, declining a count if either endpoint is a root.
fn count_local_sturm_sequence_roots(
    sequence: &[Vec<LocalFieldElement>],
    fiber_lower: &Real,
    fiber_upper: &Real,
    field: &mut LocalAlgebraicField,
) -> Result<LocalRootCountOutcome, LocalFieldError> {
    let sequence_length = sequence.len();
    let Some(lower_variations) = local_sturm_boundary_variations(sequence, fiber_lower, field)?
    else {
        return Ok(LocalRootCountOutcome::EndpointRoot { sequence_length });
    };
    let Some(upper_variations) = local_sturm_boundary_variations(sequence, fiber_upper, field)?
    else {
        return Ok(LocalRootCountOutcome::EndpointRoot { sequence_length });
    };
    let count = lower_variations
        .checked_sub(upper_variations)
        .ok_or(LocalFieldError::Undecided)?;
    Ok(LocalRootCountOutcome::Counted {
        count,
        sequence_length,
    })
}

/// Remember both nonroot variation counts and proved endpoint roots.
/// A cache miss reserves its slot before evaluating the sign sequence.
/// On failure existing entries survive and this endpoint remains absent.
fn cached_local_sturm_boundary_variations<'a>(
    cache: &mut Vec<(&'a Real, Option<usize>)>,
    sequence: &[Vec<LocalFieldElement>],
    parameter: &'a Real,
    field: &mut LocalAlgebraicField,
) -> Result<Option<usize>, LocalFieldError> {
    if let Some((_, variations)) = cache
        .iter()
        .find(|(cached_parameter, _)| *cached_parameter == parameter)
    {
        return Ok(*variations);
    }
    cache.try_reserve(1)?;
    let variations = local_sturm_boundary_variations(sequence, parameter, field)?;
    cache.push((parameter, variations));
    Ok(variations)
}

/// Return no count at a root of the first row. At other points count sign changes through the remaining nonzero rows.
fn local_sturm_boundary_variations(
    sequence: &[Vec<LocalFieldElement>],
    parameter: &Real,
    field: &mut LocalAlgebraicField,
) -> Result<Option<usize>, LocalFieldError> {
    let Some(first) = sequence.first() else {
        return Err(LocalFieldError::Undecided);
    };
    let first_sign = local_polynomial_sign_at(first, parameter, field)?;
    if first_sign == Ordering::Equal {
        return Ok(None);
    }
    let mut previous = first_sign;
    let mut variations = 0_usize;
    for polynomial in &sequence[1..] {
        let sign = local_polynomial_sign_at(polynomial, parameter, field)?;
        if sign == Ordering::Equal {
            continue;
        }
        if sign != previous {
            variations += 1;
        }
        previous = sign;
    }
    Ok(Some(variations))
}

/// Remove every factor at this exact scalar by synthetic division. Report whether a distinct root was removed.
fn deflate_local_polynomial_at_point(
    mut polynomial: Vec<LocalFieldElement>,
    root: &Real,
    field: &mut LocalAlgebraicField,
) -> Result<(Vec<LocalFieldElement>, bool), LocalFieldError> {
    let mut had_root = false;
    while polynomial.len() > 1
        && local_polynomial_sign_at(&polynomial, root, field)? == Ordering::Equal
    {
        let degree = polynomial.len() - 1;
        let mut quotient = reserved_row(degree)?;
        quotient.push(
            polynomial
                .pop()
                .expect("a nonconstant polynomial has a leading term"),
        );
        for power in (1..degree).rev() {
            let coefficient = quotient
                .last()
                .ok_or(LocalFieldError::Undecided)?
                .scale(root, field)?
                .add(&polynomial[power], field)?;
            quotient.push(coefficient);
        }
        let remainder = quotient
            .last()
            .ok_or(LocalFieldError::Undecided)?
            .scale(root, field)?
            .add(&polynomial[0], field)?;
        if !remainder.is_zero(field)? {
            return Err(LocalFieldError::Undecided);
        }
        quotient.reverse();
        polynomial = quotient;
        had_root = true;
    }
    Ok((polynomial, had_root))
}

/// Differentiate in the fiber parameter, keeping the selected base
/// field. Reserve the derivative before scaling. A constant gives a
/// single zero. A refused row stops the Sturm proof before counting.
fn derivative_local_polynomial(
    polynomial: &[LocalFieldElement],
    field: &LocalAlgebraicField,
) -> Result<Vec<LocalFieldElement>, LocalFieldError> {
    if polynomial.len() <= 1 {
        return local_image_polynomial_zero().map_err(Into::into);
    }
    let mut derivative = reserved_row(polynomial.len() - 1)?;
    for (power, coefficient) in polynomial.iter().enumerate().skip(1) {
        derivative.push(coefficient.scale(&Real::from(power as u64), field)?);
    }
    Ok(derivative)
}

/// Return a GCD up to nonzero scale on the retained sheet. Try rational subresultants before Euclidean remainders.
fn local_polynomial_greatest_common_divisor(
    mut first: Vec<LocalFieldElement>,
    mut second: Vec<LocalFieldElement>,
    field: &mut LocalAlgebraicField,
) -> Result<Vec<LocalFieldElement>, LocalFieldError> {
    trim_local_polynomial(&mut first, field)?;
    trim_local_polynomial(&mut second, field)?;
    if local_polynomial_is_zero(&first, field)? {
        return Ok(second);
    }
    if local_polynomial_is_zero(&second, field)? {
        return Ok(first);
    }
    if first.len() < second.len() {
        std::mem::swap(&mut first, &mut second);
    }
    if let Some(mut rows) = rational_local_subresultant_rows(&first, &second, field)?
        && let Some(last) = rows.pop()
    {
        return Ok(last);
    }
    while !local_polynomial_is_zero(&second, field)? {
        let remainder = local_polynomial_remainder(first, &second, field)?;
        first = second;
        second = if local_polynomial_is_zero(&remainder, field)? {
            remainder
        } else {
            normalize_local_polynomial(remainder, Real::one(), field)?
        };
    }
    Ok(first)
}

/// Construct the polynomial quotient by long division and require a zero remainder. A nonzero divisor and sufficient dividend degree are required.
fn local_polynomial_divide_exact(
    mut dividend: Vec<LocalFieldElement>,
    divisor: &[LocalFieldElement],
    field: &mut LocalAlgebraicField,
) -> Result<Vec<LocalFieldElement>, LocalFieldError> {
    trim_local_polynomial(&mut dividend, field)?;
    if divisor.is_empty() || (divisor.len() == 1 && divisor[0].is_zero(field)?) {
        return Err(LocalFieldError::DivisionByZero);
    }
    if dividend.len() < divisor.len() {
        return Err(LocalFieldError::Undecided);
    }
    let divisor_degree = divisor.len() - 1;
    let quotient_len = dividend.len() - divisor_degree;
    // Long division discovers nonzero quotient terms from highest degree to
    // lowest. Retain that order until the end, inserting owning zeros only for
    // degrees genuinely skipped when exact cancellation trims the dividend.
    let mut quotient = reserved_row(quotient_len)?;
    let mut next_quotient_degree = quotient_len;
    while dividend.len() >= divisor.len() && !(dividend.len() == 1 && dividend[0].is_zero(field)?) {
        let degree_delta = dividend.len() - divisor.len();
        while next_quotient_degree > degree_delta + 1 {
            quotient.push(LocalFieldElement::constant(Real::zero())?);
            next_quotient_degree -= 1;
        }
        let scale = dividend.last().ok_or(LocalFieldError::Undecided)?.divide(
            divisor.last().ok_or(LocalFieldError::DivisionByZero)?,
            field,
        )?;
        for (power, divisor_coefficient) in divisor.iter().enumerate().take(divisor_degree) {
            let product = scale.multiply(divisor_coefficient, field)?;
            dividend[degree_delta + power] =
                dividend[degree_delta + power].subtract(&product, field)?;
        }
        dividend.pop().ok_or(LocalFieldError::Undecided)?;
        quotient.push(scale);
        next_quotient_degree = degree_delta;
        trim_local_polynomial(&mut dividend, field)?;
    }
    if !local_polynomial_is_zero(&dividend, field)? {
        return Err(LocalFieldError::Undecided);
    }
    while next_quotient_degree > 0 {
        quotient.push(LocalFieldElement::constant(Real::zero())?);
        next_quotient_degree -= 1;
    }
    quotient.reverse();
    trim_local_polynomial(&mut quotient, field)?;
    Ok(quotient)
}

/// Multiplies one local polynomial by the product of all coefficient
/// denominators, preserving its roots while exporting denominator-free
/// bivariate evidence.
fn local_polynomial_clear_denominators(
    mut polynomial: Vec<LocalFieldElement>,
    field: &mut LocalAlgebraicField,
) -> Result<Vec<LocalFieldElement>, LocalFieldError> {
    trim_local_polynomial(&mut polynomial, field)?;
    if polynomial
        .iter()
        .all(|coefficient| coefficient.denominator.is_none())
    {
        return Ok(polynomial);
    }
    let mut prefixes = reserved_row(polynomial.len() + 1)?;
    prefixes.push(array_row([Real::one()])?);
    for coefficient in &polynomial {
        let previous = prefixes.last().ok_or(LocalFieldError::Undecided)?;
        let prefix = match &coefficient.denominator {
            Some(denominator) => field.multiply_polynomials(previous, denominator)?,
            None => copy_row(previous)?,
        };
        prefixes.push(prefix);
    }
    let mut suffix = array_row([Real::one()])?;
    for index in (0..polynomial.len()).rev() {
        let scale = field.multiply_polynomials(&prefixes[index], &suffix)?;
        let numerator = field.multiply_polynomials(&polynomial[index].numerator, &scale)?;
        let denominator = polynomial[index].denominator.take();
        polynomial[index].numerator = numerator;
        if let Some(denominator) = denominator {
            suffix = field.multiply_polynomials(&denominator, &suffix)?;
        }
    }
    trim_local_polynomial(&mut polynomial, field)?;
    Ok(polynomial)
}

/// Divide in the selected coefficient field, proving each leading divisor nonzero and canceling its matching leading term.
fn local_polynomial_remainder(
    mut dividend: Vec<LocalFieldElement>,
    divisor: &[LocalFieldElement],
    field: &mut LocalAlgebraicField,
) -> Result<Vec<LocalFieldElement>, LocalFieldError> {
    trim_local_polynomial(&mut dividend, field)?;
    if divisor.is_empty() || (divisor.len() == 1 && divisor[0].is_zero(field)?) {
        return Err(LocalFieldError::DivisionByZero);
    }
    let divisor_degree = divisor.len() - 1;
    while dividend.len() >= divisor.len() && !(dividend.len() == 1 && dividend[0].is_zero(field)?) {
        let degree_delta = dividend.len() - divisor.len();
        let scale = dividend.last().ok_or(LocalFieldError::Undecided)?.divide(
            divisor.last().ok_or(LocalFieldError::DivisionByZero)?,
            field,
        )?;
        for (power, divisor_coefficient) in divisor.iter().enumerate().take(divisor_degree) {
            let product = scale.multiply(divisor_coefficient, field)?;
            dividend[degree_delta + power] =
                dividend[degree_delta + power].subtract(&product, field)?;
        }
        // Long division chose `scale` precisely to cancel this coefficient.
        // Preserve that field identity directly: expanded numerator and
        // denominator products need not have identical scalar-DAG ordering.
        dividend.pop().ok_or(LocalFieldError::Undecided)?;
        trim_local_polynomial(&mut dividend, field)?;
    }
    Ok(dividend)
}

/// Drop leading coefficients proved zero on the selected sheet and encode the zero polynomial as one zero coefficient.
fn trim_local_polynomial(
    polynomial: &mut Vec<LocalFieldElement>,
    field: &mut LocalAlgebraicField,
) -> Result<(), LocalFieldError> {
    while polynomial.len() > 1
        && polynomial
            .last()
            .ok_or(LocalFieldError::Undecided)?
            .is_zero(field)?
    {
        polynomial.pop();
    }
    if polynomial.is_empty() {
        polynomial.try_reserve_exact(1)?;
        polynomial.push(LocalFieldElement::constant(Real::zero())?);
    }
    Ok(())
}

/// Evaluate in the fiber variable by Horner steps, then sign the coefficient-field value at the retained root.
fn local_polynomial_sign_at(
    polynomial: &[LocalFieldElement],
    parameter: &Real,
    field: &mut LocalAlgebraicField,
) -> Result<Ordering, LocalFieldError> {
    crate::root_sign::field_polynomial_sign(polynomial, parameter, &mut LocalFieldContext { field })
}

/// Count sign changes at one fiber coordinate, skipping vanishing Sturm rows.
fn local_sign_variations(
    sequence: &[Vec<LocalFieldElement>],
    parameter: &Real,
    field: &mut LocalAlgebraicField,
) -> Result<usize, LocalFieldError> {
    let mut previous = None;
    let mut variations = 0_usize;
    for polynomial in sequence {
        let sign = local_polynomial_sign_at(polynomial, parameter, field)?;
        if sign == Ordering::Equal {
            continue;
        }
        if previous.is_some_and(|previous| previous != sign) {
            variations += 1;
        }
        previous = Some(sign);
    }
    Ok(variations)
}

#[derive(Clone, Debug)]
/// Quotient of two reduced polynomials evaluated at the same selected parameter.
struct LocalFieldElement {
    /// Ascending coefficients of the numerator in the retained generator.
    numerator: Vec<Real>,
    /// `None` is the canonical, allocation-free representation of one.
    denominator: Option<Vec<Real>>,
}

impl LocalFieldElement {
    /// Embed a scalar in the selected coefficient ring with unit denominator.
    fn constant(value: Real) -> Result<Self, TryReserveError> {
        Ok(Self {
            numerator: array_row([value])?,
            denominator: None,
        })
    }

    /// Duplicate both rows for a second owner, retaining
    /// the implicit unit when the source has no stored denominator.
    fn copy_coefficients(&self) -> Result<Self, TryReserveError> {
        Ok(Self {
            numerator: copy_row(&self.numerator)?,
            denominator: self.denominator.as_deref().map(copy_row).transpose()?,
        })
    }

    /// Reduce the numerator modulo the selected modulus and use the unit denominator.
    fn from_polynomial(
        numerator: Vec<Real>,
        field: &LocalAlgebraicField,
    ) -> Result<Self, LocalFieldError> {
        Ok(Self {
            numerator: field.reduce(numerator)?,
            denominator: None,
        })
    }

    /// Add two fractions of the same selected base, retaining a shared denominator when possible.
    fn add(&self, other: &Self, field: &LocalAlgebraicField) -> Result<Self, LocalFieldError> {
        self.combine(other, false, field)
    }

    /// Subtract the second fraction on the same selected sheet.
    fn subtract(&self, other: &Self, field: &LocalAlgebraicField) -> Result<Self, LocalFieldError> {
        self.combine(other, true, field)
    }

    /// Align unequal denominators by cross multiplication, then add or subtract reduced numerators.
    fn combine(
        &self,
        other: &Self,
        subtract: bool,
        field: &LocalAlgebraicField,
    ) -> Result<Self, LocalFieldError> {
        let (numerator, denominator) = match (&self.denominator, &other.denominator) {
            (None, None) => (
                field.add_polynomials(&self.numerator, &other.numerator, subtract)?,
                None,
            ),
            (Some(left_denominator), Some(right_denominator))
                if left_denominator == right_denominator =>
            {
                (
                    field.add_polynomials(&self.numerator, &other.numerator, subtract)?,
                    Some(copy_row(left_denominator)?),
                )
            }
            (Some(left_denominator), None) => {
                let right = field.multiply_polynomials(&other.numerator, left_denominator)?;
                (
                    field.add_polynomials(&self.numerator, &right, subtract)?,
                    Some(copy_row(left_denominator)?),
                )
            }
            (None, Some(right_denominator)) => {
                let left = field.multiply_polynomials(&self.numerator, right_denominator)?;
                (
                    field.add_polynomials(&left, &other.numerator, subtract)?,
                    Some(copy_row(right_denominator)?),
                )
            }
            (Some(left_denominator), Some(right_denominator)) => {
                let left = field.multiply_polynomials(&self.numerator, right_denominator)?;
                let right = field.multiply_polynomials(&other.numerator, left_denominator)?;
                (
                    field.add_polynomials(&left, &right, subtract)?,
                    Some(field.multiply_polynomials(left_denominator, right_denominator)?),
                )
            }
        };
        Ok(Self {
            numerator,
            denominator,
        })
    }

    /// Multiply reduced numerators and explicit denominators in the same base field.
    fn multiply(&self, other: &Self, field: &LocalAlgebraicField) -> Result<Self, LocalFieldError> {
        let denominator = match (&self.denominator, &other.denominator) {
            (None, None) => None,
            (Some(denominator), None) | (None, Some(denominator)) => Some(copy_row(denominator)?),
            (Some(left), Some(right)) => Some(field.multiply_polynomials(left, right)?),
        };
        Ok(Self {
            numerator: field.multiply_polynomials(&self.numerator, &other.numerator)?,
            denominator,
        })
    }

    /// Prove that the divisor’s numerator is nonzero on this sheet before inverting the quotient.
    fn divide(
        &self,
        other: &Self,
        field: &mut LocalAlgebraicField,
    ) -> Result<Self, LocalFieldError> {
        if other.is_zero(field)? {
            return Err(LocalFieldError::DivisionByZero);
        }
        self.divide_after_nonzero(other, field)
    }

    /// Given a nonzero divisor, keep a local denominator only when the
    /// inverse proof declines. A resource refusal stops the division.
    fn divide_after_nonzero(
        &self,
        other: &Self,
        field: &mut LocalAlgebraicField,
    ) -> Result<Self, LocalFieldError> {
        let numerator = match &other.denominator {
            Some(denominator) => field.multiply_polynomials(&self.numerator, denominator)?,
            None => copy_row(&self.numerator)?,
        };
        let denominator = match &self.denominator {
            Some(denominator) => field.multiply_polynomials(denominator, &other.numerator)?,
            None => copy_row(&other.numerator)?,
        };
        match field.inverse_polynomial(&denominator) {
            Ok(inverse) => Ok(Self {
                numerator: field.multiply_polynomials(&numerator, &inverse)?,
                denominator: None,
            }),
            Err(LocalFieldError::Undecided) => Ok(Self {
                numerator,
                denominator: field.canonical_denominator(denominator),
            }),
            Err(error) => Err(error),
        }
    }

    /// Multiply each numerator coefficient by an exact scalar and reduce, preserving the denominator.
    fn scale(&self, scale: &Real, field: &LocalAlgebraicField) -> Result<Self, LocalFieldError> {
        let mut numerator = reserved_row(self.numerator.len())?;
        numerator.extend(self.numerator.iter().map(|coefficient| coefficient * scale));
        Ok(Self {
            numerator: field.reduce(numerator)?,
            denominator: self.denominator.as_deref().map(copy_row).transpose()?,
        })
    }

    /// Reverse the signs of the numerator coefficients in place.
    fn negate(&mut self) {
        for coefficient in &mut self.numerator {
            *coefficient = -coefficient.clone();
        }
    }

    /// Test the numerator on the selected sheet. Construction already admitted the denominator.
    fn is_zero(&self, field: &mut LocalAlgebraicField) -> Result<bool, LocalFieldError> {
        field.is_zero_polynomial(&self.numerator)
    }

    /// Combine the numerator and denominator signs, rejecting a vanishing explicit denominator.
    fn sign(&self, field: &mut LocalAlgebraicField) -> Result<Ordering, LocalFieldError> {
        let numerator = field.sign_polynomial(&self.numerator)?;
        if numerator == Ordering::Equal {
            return Ok(Ordering::Equal);
        }
        let denominator = match &self.denominator {
            Some(denominator) => {
                let sign = field.sign_polynomial(denominator)?;
                if sign == Ordering::Equal {
                    return Err(LocalFieldError::DivisionByZero);
                }
                sign
            }
            None => Ordering::Greater,
        };
        Ok(if numerator == denominator {
            Ordering::Greater
        } else {
            Ordering::Less
        })
    }

    /// Use the field’s separation query on the numerator and any needed denominator. An unresolved sign yields no order.
    fn sign_if_separated(
        &self,
        field: &mut LocalAlgebraicField,
    ) -> Result<Option<Ordering>, LocalFieldError> {
        let Some(numerator) = field.sign_polynomial_if_separated(&self.numerator)? else {
            return Ok(None);
        };
        if numerator == Ordering::Equal {
            return Ok(Some(Ordering::Equal));
        }
        let denominator = match &self.denominator {
            Some(denominator) => match field.sign_polynomial_if_separated(denominator)? {
                Some(Ordering::Equal) => return Err(LocalFieldError::DivisionByZero),
                Some(sign) => sign,
                None => return Ok(None),
            },
            None => Ordering::Greater,
        };
        Ok(Some(if numerator == denominator {
            Ordering::Greater
        } else {
            Ordering::Less
        }))
    }
}

/// Working arithmetic on one selected real root. Its isolator can shrink and its modulus can lose factors proved foreign to the selection.
struct LocalAlgebraicField {
    /// Current modulus and isolator for the same selected value.
    root: AlgebraicRootRepresentation,
    /// Proved coefficient signs at that root, keyed by reduced coefficient vectors.
    signed_polynomials: Vec<(Vec<Real>, Ordering)>,
    /// Modular inverses established on the selected sheet.
    inverse_polynomials: Vec<(Vec<Real>, Vec<Real>)>,
    /// Certified predicate stages allowed to refine the field and order its intervals.
    policy: PredicatePolicy,
    /// Weakest certainty observed by this field, including reused work.
    certainty: Certainty,
    /// Accumulated bisections applied to the retained parameter.
    refinement_steps: usize,
}

/// Admit a replayed point witness or prove membership of an uncached singleton or uniqueness
/// in a proper half-open interval under STRICT. Retain a checked uniqueness
/// row refusal separately from invalid evidence and an undecided proof.
fn replay_local_algebraic_field_selection(
    root: &AlgebraicRootRepresentation,
) -> Result<(), LocalFieldError> {
    if !root.is_valid()
        || root.interval.distinct_root_count != 1
        || root.polynomial_coefficients.len() <= 1
    {
        return Err(LocalFieldError::InvalidEvidence);
    }
    match strict_root_payload_validity(root) {
        Some(true) => {}
        Some(false) => return Err(LocalFieldError::InvalidEvidence),
        None => return Err(LocalFieldError::Undecided),
    }
    if root.interval.exact_root.is_some() {
        // Structural replay above already checked this selected point.
        return Ok(());
    }
    // Public payloads are mutable, so a stored count is not a uniqueness proof.
    // An uncached singleton still selects its endpoint; a proper interval has
    // the isolator's (lower, upper] ownership.
    let valid = match compare_reals(
        &root.interval.lower,
        &root.interval.upper,
        PredicatePolicy::STRICT,
    )
    .value()
    .ok_or(LocalFieldError::Undecided)?
    {
        Ordering::Equal => compare_reals(
            &Real::eval_poly(&root.polynomial_coefficients, &root.interval.lower),
            &Real::zero(),
            PredicatePolicy::STRICT,
        )
        .value()
        .map(|sign| sign == Ordering::Equal),
        Ordering::Less => Some(crate::root_isolation::prove_one_owned_root(
            &root.polynomial_coefficients,
            &root.interval.lower,
            &root.interval.upper,
            PredicatePolicy::STRICT,
            false,
            true,
        )?),
        Ordering::Greater => Some(false),
    };
    match valid {
        Some(true) => Ok(()),
        Some(false) => Err(LocalFieldError::InvalidEvidence),
        None => Err(LocalFieldError::Undecided),
    }
}

impl LocalAlgebraicField {
    /// Replay the retained selection and start a field only if its enclosing work scope admits the operation.
    fn new(
        root: &AlgebraicRootRepresentation,
        policy: PredicatePolicy,
    ) -> Result<Self, LocalFieldError> {
        if crate::work_budget::exhaustion().is_some() {
            return Err(LocalFieldError::BudgetExhausted);
        }
        let selection = replay_local_algebraic_field_selection(root);
        if crate::work_budget::exhaustion().is_some() {
            return Err(LocalFieldError::BudgetExhausted);
        }
        selection?;
        Self::from_validated_root(root, policy)
    }

    /// Retain the admitted root with empty proof caches and certified decisions only.
    /// A failed polynomial or diagnostic copy leaves the source unchanged.
    fn from_validated_root(
        root: &AlgebraicRootRepresentation,
        policy: PredicatePolicy,
    ) -> Result<Self, LocalFieldError> {
        Ok(Self {
            root: copy_represented_root(root)?,
            signed_polynomials: Vec::new(),
            inverse_polynomials: Vec::new(),
            policy: policy.certified_only(),
            certainty: Certainty::Exact,
            refinement_steps: 0,
        })
    }

    /// Borrow the current defining polynomial, which may have lost factors foreign to this root.
    fn modulus(&self) -> &[Real] {
        &self.root.polynomial_coefficients
    }

    /// Accumulate the weaker of the existing and newly consumed predicate certainties.
    fn observe_certainty(&mut self, certainty: Certainty) {
        self.certainty = match (self.certainty, certainty) {
            (Certainty::Approximate, _) | (_, Certainty::Approximate) => Certainty::Approximate,
            (Certainty::Filtered, _) | (_, Certainty::Filtered) => Certainty::Filtered,
            (Certainty::Exact, Certainty::Exact) => Certainty::Exact,
        };
    }

    /// Retain the certainty of a decided predicate and propagate an unresolved predicate as a field error.
    fn consume<T>(&mut self, outcome: PredicateOutcome<T>) -> Result<T, LocalFieldError> {
        match outcome {
            PredicateOutcome::Decided {
                value, certainty, ..
            } => {
                self.observe_certainty(certainty);
                Ok(value)
            }
            PredicateOutcome::Unknown { .. } => Err(LocalFieldError::Undecided),
        }
    }

    /// Order two exact scalars with the field policy and retain the decision’s certainty.
    fn compare(&mut self, left: &Real, right: &Real) -> Result<Ordering, LocalFieldError> {
        self.consume(compare_reals(left, right, self.policy))
    }

    /// Trim structural leading zeros and reduce modulo the current defining
    /// polynomial. A declined rational representation permits field division.
    /// A refused pseudo-division or output row stops before that fallback.
    fn reduce(&self, mut polynomial: Vec<Real>) -> Result<Vec<Real>, LocalFieldError> {
        while polynomial.len() > 1
            && polynomial
                .last()
                .is_some_and(|coefficient| coefficient.zero_status() == ZeroKnowledge::Zero)
        {
            polynomial.pop();
        }
        if polynomial.is_empty() {
            polynomial.try_reserve_exact(1)?;
            polynomial.push(Real::zero());
        }
        if polynomial.len() < self.modulus().len() {
            return Ok(polynomial);
        }
        // The remainder over Q is unique. Exact rational inputs reach it by
        // integer pseudo-division, without normalizing a fraction at every
        // elimination; it is returned trimmed, as the field division below.
        if let Some(remainder) = rational_polynomial_remainder_modulo(&polynomial, self.modulus())
            .map_err(|_| LocalFieldError::StorageUnavailable)?
        {
            let mut output = crate::integer_interpolation::reserved_row(remainder.len())
                .map_err(|_| LocalFieldError::StorageUnavailable)?;
            output.extend(remainder);
            return Ok(output);
        }
        Ok(divide_for_proof(polynomial, self.modulus(), self.policy)?.1)
    }

    /// Inverts a nonzero coefficient on the retained real sheet. Exact
    /// Bezout division keeps subsequent arithmetic polynomial in the selected
    /// generator instead of repeatedly multiplying polynomial denominators.
    /// Foreign modulus factors may be removed only with a STRICT nonvanishing
    /// proof at that same selected root. Existing values and sign certificates
    /// remain valid because this changes the presentation, not the root.
    /// A refused scratch row or cache copy stops before committing a
    /// changed modulus. Cached polynomials are reduced again if necessary.
    fn inverse_polynomial(&mut self, polynomial: &[Real]) -> Result<Vec<Real>, LocalFieldError> {
        if let [constant] = polynomial {
            let inverse = (Real::one() / constant).map_err(|_| LocalFieldError::Undecided)?;
            return Ok(array_row([inverse])?);
        }
        if let Some((_, inverse)) = self
            .inverse_polynomials
            .iter()
            .find(|(known, _)| known == polynomial)
        {
            return self.reduce(copy_row(inverse)?);
        }
        let strict = PredicatePolicy::STRICT;
        let mut modulus = copy_row(self.modulus())?;
        let inverse = loop {
            if let Some(inverse) = rational_polynomial_inverse_modulo(polynomial, &modulus)? {
                break inverse;
            }
            // A modular inverse also declines at zero divisors of a reducible
            // presentation. Reuse the shared GCD before constructing Bezout
            // coefficients: those coefficients can be much larger than the
            // foreign factor that needs to be removed.
            let gcd = gcd_for_proof(copy_row(&modulus)?, copy_row(polynomial)?, strict)?;
            if gcd.len() > 1 {
                if polynomial_vanishes_at_owned_root(&modulus, &gcd, &self.root.interval, strict)? {
                    return Err(LocalFieldError::Undecided);
                }
                let (quotient, remainder) = divide_for_proof(copy_row(&modulus)?, &gcd, strict)?;
                if quotient.len() <= 1
                    || quotient.len() >= modulus.len()
                    || !remainder.iter().all(strict_exact_zero_for_storage)
                {
                    return Err(LocalFieldError::Undecided);
                }
                modulus = quotient;
                continue;
            }
            let mut previous = copy_row(&modulus)?;
            let mut current = divide_for_proof(copy_row(polynomial)?, &modulus, strict)?.1;
            let mut previous_coefficient = array_row([Real::zero()])?;
            let mut current_coefficient = array_row([Real::one()])?;
            while !current.iter().all(strict_exact_zero_for_storage) {
                // Scale the Euclidean row and its Bezout coefficient
                // together. Retaining irrelevant rational contents here
                // causes exponential height growth even when the reduced
                // inverse itself has moderate coefficients.
                let leading_inverse = (Real::one()
                    / current.last().ok_or(LocalFieldError::Undecided)?)
                .map_err(|_| LocalFieldError::Undecided)?;
                for coefficient in current.iter_mut().chain(&mut current_coefficient) {
                    *coefficient *= &leading_inverse;
                }
                let (quotient, remainder) = divide_for_proof(previous, &current, strict)?;
                let length = previous_coefficient
                    .len()
                    .max(quotient.len() + current_coefficient.len() - 1);
                let mut coefficient = reserved_row(length)?;
                coefficient.resize(length, Real::zero());
                for (power, value) in previous_coefficient.iter().enumerate() {
                    coefficient[power] += value;
                }
                for (first_power, first) in quotient.iter().enumerate() {
                    for (second_power, second) in current_coefficient.iter().enumerate() {
                        coefficient[first_power + second_power] -= first * second;
                    }
                }
                previous = current;
                current = remainder;
                previous_coefficient = current_coefficient;
                current_coefficient = divide_for_proof(coefficient, &modulus, strict)?.1;
            }
            let [constant] = previous.as_slice() else {
                return Err(LocalFieldError::Undecided);
            };
            let scale = (Real::one() / constant).map_err(|_| LocalFieldError::Undecided)?;
            for value in &mut previous_coefficient {
                *value *= &scale;
            }
            break previous_coefficient;
        };
        let entry = (copy_row(polynomial)?, copy_row(&inverse)?);
        self.inverse_polynomials.try_reserve(1)?;
        self.inverse_polynomials.push(entry);
        self.root.polynomial_coefficients = modulus;
        Ok(inverse)
    }

    /// Represent the unit constant denominator by absence and preserve every other coefficient vector.
    fn canonical_denominator(&self, denominator: Vec<Real>) -> Option<Vec<Real>> {
        if denominator.len() == 1 && denominator[0] == Real::one() {
            None
        } else {
            Some(denominator)
        }
    }

    /// Add or subtract corresponding powers and reduce the resulting numerator modulo the working polynomial.
    fn add_polynomials(
        &self,
        left: &[Real],
        right: &[Real],
        subtract: bool,
    ) -> Result<Vec<Real>, LocalFieldError> {
        let mut result = zero_power_row(left.len().max(right.len()))?;
        for (power, coefficient) in left.iter().enumerate() {
            result[power] = result[power].clone() + coefficient;
        }
        for (power, coefficient) in right.iter().enumerate() {
            result[power] = if subtract {
                result[power].clone() - coefficient
            } else {
                result[power].clone() + coefficient
            };
        }
        self.reduce(result)
    }

    /// Convolve and reduce in the working modulus. Wide rational inputs can use a shared integer denominator.
    fn multiply_polynomials(
        &self,
        left: &[Real],
        right: &[Real],
    ) -> Result<Vec<Real>, LocalFieldError> {
        // Keep small native products cheap. Wider rational coefficient fields
        // share one integer denominator through multiplication and reduction.
        if left.len().saturating_mul(right.len()) >= 64
            && let Some(product) = rational_polynomial_product_modulo(left, right, self.modulus())?
        {
            return Ok(product);
        }
        let length = left.len() + right.len() - 1;
        let mut result = reserved_row(length)?;
        result.resize(length, Real::zero());
        for (left_power, left_coefficient) in left.iter().enumerate() {
            for (right_power, right_coefficient) in right.iter().enumerate() {
                result[left_power + right_power] += left_coefficient * right_coefficient;
            }
        }
        self.reduce(result)
    }

    /// In debug builds, check that a reduced vector is nonempty, below the modulus degree and structurally trimmed.
    fn debug_assert_reduced_polynomial(&self, polynomial: &[Real]) {
        debug_assert!(!polynomial.is_empty());
        debug_assert!(polynomial.len() < self.modulus().len());
        debug_assert!(
            polynomial.len() == 1
                || polynomial
                    .last()
                    .is_some_and(|coefficient| coefficient.zero_status() != ZeroKnowledge::Zero)
        );
    }

    /// Read immediate constant signs, structural zero or a previous sign at this selected root.
    fn known_polynomial_sign(&self, polynomial: &[Real]) -> Option<Ordering> {
        // Constants do not depend on the selected root. Reuse native exact
        // facts without searching or populating the local polynomial cache.
        if let [constant] = polynomial
            && let Some(sign) = constant.immediate_sign()
        {
            return Some(match sign {
                RealSign::Negative => Ordering::Less,
                RealSign::Zero => Ordering::Equal,
                RealSign::Positive => Ordering::Greater,
            });
        }
        if polynomial
            .iter()
            .all(|coefficient| coefficient.zero_status() == ZeroKnowledge::Zero)
        {
            return Some(Ordering::Equal);
        }
        self.signed_polynomials
            .iter()
            .find(|(signed, _)| signed == polynomial)
            .map(|(_, sign)| *sign)
    }

    /// Retain a proved sign with the original reduced row. Either
    /// reservation can fail without inserting a partial cache entry.
    fn remember_sign(
        &mut self,
        polynomial: &[Real],
        sign: Ordering,
    ) -> Result<(), LocalFieldError> {
        let row = copy_row(polynomial)?;
        self.signed_polynomials.try_reserve(1)?;
        self.signed_polynomials.push((row, sign));
        Ok(())
    }

    /// Reduce against the current modulus as needed and cache a newly established sign.
    fn sign_polynomial(&mut self, polynomial: &[Real]) -> Result<Ordering, LocalFieldError> {
        let polynomial = trim_structural_leading_zeros(polynomial);
        // A prior inverse may have removed a foreign modulus factor.
        if polynomial.len() >= self.modulus().len() {
            let reduced = self.reduce(copy_row(polynomial)?)?;
            return self.sign_polynomial(&reduced);
        }
        self.debug_assert_reduced_polynomial(polynomial);
        if let Some(sign) = self.known_polynomial_sign(polynomial) {
            return Ok(sign);
        }
        let sign = self.sign_reduced_polynomial(polynomial)?;
        self.remember_sign(polynomial, sign)?;
        Ok(sign)
    }

    /// Try enclosure separation and one speculative source refinement, retaining a certified sign for later queries.
    fn sign_polynomial_if_separated(
        &mut self,
        polynomial: &[Real],
    ) -> Result<Option<Ordering>, LocalFieldError> {
        let polynomial = trim_structural_leading_zeros(polynomial);
        // A prior inverse may have removed a foreign modulus factor.
        if polynomial.len() >= self.modulus().len() {
            let reduced = self.reduce(copy_row(polynomial)?)?;
            return self.sign_polynomial_if_separated(&reduced);
        }
        self.debug_assert_reduced_polynomial(polynomial);
        if let Some(sign) = self.known_polynomial_sign(polynomial) {
            return Ok(Some(sign));
        }
        let evaluation = evaluate_polynomial_at_algebraic_root(&self.root, polynomial, self.policy);
        let mut sign = local_evaluation_sign(&evaluation)?;
        // The primitive-rational local field has a fast modular GCD identity
        // path and should continue discovering exact dyadic subdivision roots.
        // General `Real` fields deliberately stay on interval evidence here.
        if sign.is_none()
            && self
                .modulus()
                .iter()
                .chain(polynomial)
                .all(|coefficient| coefficient.exact_rational_ref().is_some())
        {
            sign = Some(self.sign_reduced_polynomial(polynomial)?);
        }
        // Subdividing the fiber cannot resolve uncertainty from a fixed
        // enclosure of its retained parameter. Advance that enclosure too,
        // sharing the refinement with every subsequent coefficient query.
        // This remains a bounded speculative step: repeated roots and
        // unresolved exact identities retain the complete algebraic fallback.
        if sign.is_none() && self.root.exact_point_witness().is_none() {
            match self.refine_root() {
                Ok(()) => {
                    let evaluation =
                        evaluate_polynomial_at_algebraic_root(&self.root, polynomial, self.policy);
                    sign = local_evaluation_sign(&evaluation)?;
                }
                Err(LocalFieldError::Undecided) => {}
                Err(error) => return Err(error),
            }
        }
        if let Some(sign) = sign {
            self.remember_sign(polynomial, sign)?;
        }
        Ok(sign)
    }

    /// Test a coefficient at the owned root and retain any singleton witness
    /// recovered by the same proof for subsequent field operations.
    fn owned_root_vanishing(
        &mut self,
        polynomial: &[Real],
    ) -> Result<Option<bool>, LocalFieldError> {
        let (vanishes, witness) = match crate::root_isolation::owned_root_vanishing_evidence(
            self.modulus(),
            polynomial,
            &self.root.interval,
            self.policy,
        ) {
            Ok(proof) => proof,
            Err(SturmError::StorageUnavailable) => return Err(LocalFieldError::StorageUnavailable),
            Err(_) => return Ok(None),
        };
        if let Some(point) = witness {
            self.root.interval.exact_root = Some(point.clone());
        }
        Ok(Some(vanishes))
    }

    /// Decide vanishing on the selected sheet using cached signs, enclosures and common-root evidence.
    fn is_zero_polynomial(&mut self, polynomial: &[Real]) -> Result<bool, LocalFieldError> {
        let polynomial = trim_structural_leading_zeros(polynomial);
        // A prior inverse may have removed a foreign modulus factor.
        if polynomial.len() >= self.modulus().len() {
            let reduced = self.reduce(copy_row(polynomial)?)?;
            return self.is_zero_polynomial(&reduced);
        }
        self.debug_assert_reduced_polynomial(polynomial);
        if let Some(sign) = self.known_polynomial_sign(polynomial) {
            return Ok(sign == Ordering::Equal);
        }
        let evaluation = evaluate_polynomial_at_algebraic_root(&self.root, polynomial, self.policy);
        if let Some(sign) = local_evaluation_sign(&evaluation)? {
            self.remember_sign(polynomial, sign)?;
            return Ok(sign == Ordering::Equal);
        }
        match self.owned_root_vanishing(polynomial)? {
            Some(true) => {
                self.remember_sign(polynomial, Ordering::Equal)?;
                return Ok(true);
            }
            Some(false) => return Ok(false),
            None => {}
        }
        // A nonzero local coefficient can remain interval-ambiguous before
        // the selected root is narrow enough. Keep the exact identity query
        // authoritative, but allow ordinary separation to finish first when
        // the general-`Real` GCD is itself undecided.
        for _ in 0..LOCAL_FIELD_INTERVAL_SIGN_REFINEMENT_ROUNDS {
            self.refine_root()?;
            let evaluation =
                evaluate_polynomial_at_algebraic_root(&self.root, polynomial, self.policy);
            if let Some(sign) = local_evaluation_sign(&evaluation)? {
                self.remember_sign(polynomial, sign)?;
                return Ok(sign == Ordering::Equal);
            }
        }
        match self.owned_root_vanishing(polynomial)? {
            Some(true) => {
                self.remember_sign(polynomial, Ordering::Equal)?;
                Ok(true)
            }
            Some(false) => Ok(false),
            None => Err(LocalFieldError::Undecided),
        }
    }

    /// Sign a reduced polynomial at the selected root using point evaluation, refinement, common-root tests or a Sturm–Tarski query.
    /// Only an inconclusive query permits further refinement. A resource
    /// failure stops before the next refinement or cache publication.
    fn sign_reduced_polynomial(
        &mut self,
        polynomial: &[Real],
    ) -> Result<Ordering, LocalFieldError> {
        if self.root.exact_point_witness().is_some() {
            return evaluate_polynomial_at_algebraic_root(&self.root, polynomial, self.policy)
                .sign
                .ok_or(LocalFieldError::Undecided);
        }

        // Most local-field coefficients separate from zero over the existing
        // isolating interval.  Prove that cheap case before constructing a
        // polynomial GCD; a zero coefficient necessarily leaves zero inside
        // the conservative interval enclosure and still reaches the exact
        // common-root test below.
        let evaluation = evaluate_polynomial_at_algebraic_root(&self.root, polynomial, self.policy);
        if let Some(sign) = local_evaluation_sign(&evaluation)? {
            return Ok(sign);
        }
        // Ordered sign queries usually need only a tighter isolating interval.
        // Refine once before paying for a common-root GCD.  Exact zero tests
        // use `is_zero_polynomial`, which takes the identity path directly.
        self.refine_root()?;
        let evaluation = evaluate_polynomial_at_algebraic_root(&self.root, polynomial, self.policy);
        if let Some(sign) = local_evaluation_sign(&evaluation)? {
            return Ok(sign);
        }

        let vanishes = polynomial_vanishes_at_owned_root(
            self.modulus(),
            polynomial,
            &self.root.interval,
            PredicatePolicy::STRICT,
        );
        if vanishes == Err(SturmError::StorageUnavailable) {
            return Err(LocalFieldError::StorageUnavailable);
        }
        if vanishes == Ok(true) {
            return Ok(Ordering::Equal);
        }

        // A certified nonzero rational polynomial on an isolated rational
        // defining polynomial has a finite separation bound. Reuse that proof
        // by refining its owned root; a new Sturm-Tarski chain need not certify
        // the same sign. The refined interval also serves later coefficients.
        // General exact coefficients or unresolved identities keep the bounded
        // interval schedule and their independent exact sign fallback.
        let complete_by_refinement = vanishes == Ok(false)
            && self
                .modulus()
                .iter()
                .chain(polynomial)
                .all(|coefficient| coefficient.exact_rational_ref().is_some());
        let mut rounds = 0_usize;
        loop {
            let evaluation =
                evaluate_polynomial_at_algebraic_root(&self.root, polynomial, self.policy);
            if let Some(sign) = local_evaluation_sign(&evaluation)? {
                return Ok(sign);
            }
            if !complete_by_refinement && rounds == LOCAL_FIELD_INTERVAL_SIGN_REFINEMENT_ROUNDS {
                break;
            }
            self.refine_root()?;
            rounds += 1;
        }
        // Sign determination by a Sturm-Tarski query avoids narrowing the
        // source root to the magnitude of an expanded field coefficient.
        match crate::root_sign::sign_at_selected_root(
            self.modulus(),
            polynomial,
            &self.root.interval,
        ) {
            Ok(Some(sign)) => return Ok(sign),
            Ok(None) => {}
            Err(UncertaintyReason::StorageUnavailable) => {
                return Err(LocalFieldError::StorageUnavailable);
            }
            Err(UncertaintyReason::BudgetExhausted) => {
                return Err(LocalFieldError::BudgetExhausted);
            }
            Err(_) => return Err(LocalFieldError::Undecided),
        }
        // A certified nonzero polynomial image of a selected algebraic root
        // eventually separates from zero. The hot refinement budget must not
        // reject that proof merely because field arithmetic produced a small
        // nonzero coefficient. An unresolved identity still returns Undecided.
        if vanishes == Ok(false) {
            loop {
                if self.root.exact_point_witness().is_some() {
                    return Err(LocalFieldError::Undecided);
                }
                self.refine_root()?;
                let evaluation =
                    evaluate_polynomial_at_algebraic_root(&self.root, polynomial, self.policy);
                if let Some(sign) = local_evaluation_sign(&evaluation)? {
                    return Ok(sign);
                }
            }
        }
        Err(LocalFieldError::Undecided)
    }

    /// Refines the already-certified singleton interval by its retained sign
    /// change. This is the compact exact path for a simple root over general
    /// `Real` coefficients: the representation owns uniqueness, while
    /// opposite endpoint signs select the unique child without rebuilding a
    /// square-free factorization over the coefficient field.
    fn refine_root_by_sign_change(
        &mut self,
        max_refinement_steps: usize,
    ) -> Result<bool, LocalFieldError> {
        if self.root.exact_point_witness().is_some() {
            return Ok(true);
        }
        let mut lower = self.root.interval.lower.clone();
        let mut upper = self.root.interval.upper.clone();
        let mut lower_sign = match self.consume(compare_reals(
            &Real::eval_poly(self.modulus(), &lower),
            &Real::zero(),
            self.policy,
        )) {
            Ok(sign) => sign,
            Err(_) => return Ok(false),
        };
        let upper_sign = match self.consume(compare_reals(
            &Real::eval_poly(self.modulus(), &upper),
            &Real::zero(),
            self.policy,
        )) {
            Ok(sign) => sign,
            Err(_) => return Ok(false),
        };
        if upper_sign == Ordering::Equal {
            self.root.interval = IsolatedRootInterval {
                lower: upper.clone(),
                upper: upper.clone(),
                exact_root: Some(upper),
                distinct_root_count: 1,
            };
            return Ok(true);
        }
        // A positive-width isolator owns (lower, upper], not its lower
        // endpoint. Let the shared refiner recover the square-free sign
        // bracket when that excluded endpoint is another root.
        if lower_sign == Ordering::Equal || lower_sign == upper_sign {
            return Ok(false);
        }

        let mut steps = 0_usize;
        for _ in 0..max_refinement_steps {
            crate::work_budget::consume(crate::work_budget::WorkKind::RootRefinement, 1)
                .map_err(|_| LocalFieldError::BudgetExhausted)?;
            let midpoint = Real::average_pair(&lower, &upper);
            let midpoint_sign = self.consume(compare_reals(
                &Real::eval_poly(self.modulus(), &midpoint),
                &Real::zero(),
                self.policy,
            ))?;
            steps += 1;
            if midpoint_sign == Ordering::Equal {
                lower = midpoint.clone();
                upper = midpoint;
                break;
            }
            if midpoint_sign == lower_sign {
                lower = midpoint;
                lower_sign = midpoint_sign;
            } else if midpoint_sign == upper_sign {
                upper = midpoint;
            } else {
                return Err(LocalFieldError::Undecided);
            }
        }
        if steps == 0 {
            return Ok(false);
        }
        self.refinement_steps += steps;
        self.root.interval = IsolatedRootInterval {
            exact_root: (lower == upper).then(|| lower.clone()),
            lower,
            upper,
            distinct_root_count: 1,
        };
        Ok(true)
    }

    /// Narrow the selected base by sign changes or the owning univariate refiner, then validate the updated payload.
    fn refine_root(&mut self) -> Result<(), LocalFieldError> {
        if !self.refine_root_by_sign_change(4)? {
            let refinement = refine_isolated_univariate_polynomial_interval(
                self.modulus(),
                &self.root.interval,
                RootIsolationConfig {
                    policy: self.policy,
                    max_interval_width: None,
                    max_refinement_steps: 4,
                },
            );
            let Some(refined_interval) = refinement.refined_interval else {
                return Err(match refinement.status {
                    IsolatedRootRefinementStatus::BudgetExhausted => {
                        LocalFieldError::BudgetExhausted
                    }
                    IsolatedRootRefinementStatus::StorageUnavailable => {
                        LocalFieldError::StorageUnavailable
                    }
                    IsolatedRootRefinementStatus::InvalidPolynomial
                    | IsolatedRootRefinementStatus::InvalidInterval
                    | IsolatedRootRefinementStatus::NonUnitIsolation => {
                        LocalFieldError::InvalidEvidence
                    }
                    IsolatedRootRefinementStatus::Refined
                    | IsolatedRootRefinementStatus::ExactRoot
                    | IsolatedRootRefinementStatus::Undecided => LocalFieldError::Undecided,
                });
            };
            if refined_interval == self.root.interval {
                return Err(LocalFieldError::Undecided);
            }
            self.refinement_steps += refinement.refinement_steps;
            self.root.interval = refined_interval;
        }
        self.root.validation = validate_algebraic_root_representation(&self.root, self.policy);
        if !self.root.is_valid() {
            return Err(LocalFieldError::InvalidEvidence);
        }
        Ok(())
    }
}

/// Return an empty isolation result with the corresponding failure and consumed certainty.
#[cold]
fn fiber_root_isolation_error_report(
    error: LocalFieldError,
    certainty: Certainty,
) -> AlgebraicFiberRootIsolationReport {
    let (status, message) = match error {
        LocalFieldError::StorageUnavailable => (
            AlgebraicFiberRootIsolationStatus::StorageUnavailable,
            "could not reserve storage for fiber root isolation",
        ),
        LocalFieldError::BudgetExhausted => (
            AlgebraicFiberRootIsolationStatus::BudgetExhausted,
            "the enclosing work budget denied the operation",
        ),
        LocalFieldError::InvalidEvidence => (
            AlgebraicFiberRootIsolationStatus::InvalidEvidence,
            "the retained algebraic-root evidence is invalid",
        ),
        LocalFieldError::InvalidInterval => (
            AlgebraicFiberRootIsolationStatus::InvalidInterval,
            "the fiber interval must be strictly ordered",
        ),
        LocalFieldError::UnsupportedCoefficient => (
            AlgebraicFiberRootIsolationStatus::UnsupportedCoefficient,
            "a specialized coefficient could not be represented in the selected field",
        ),
        LocalFieldError::DivisionByZero => (
            AlgebraicFiberRootIsolationStatus::Undecided,
            "a local-field Sturm divisor vanished at the retained root",
        ),
        LocalFieldError::Undecided => (
            AlgebraicFiberRootIsolationStatus::Undecided,
            "exact local-field arithmetic or coefficient signing did not complete",
        ),
    };
    AlgebraicFiberRootIsolationReport {
        status,
        intervals: Vec::new(),
        sturm_sequence_length: 0,
        subdivision_steps: 0,
        retained_refinement_steps: 0,
        certainty,
        message: Some(message),
    }
}

/// Include the prepared chain length and completed source and fiber refinements in a failed isolation.
#[cold]
fn fiber_root_isolation_error_report_with_progress(
    error: LocalFieldError,
    sturm_sequence_length: usize,
    subdivision_steps: usize,
    field: &LocalAlgebraicField,
) -> AlgebraicFiberRootIsolationReport {
    let mut report = fiber_root_isolation_error_report(error, field.certainty);
    report.sturm_sequence_length = sturm_sequence_length;
    report.subdivision_steps = subdivision_steps;
    report.retained_refinement_steps = field.refinement_steps;
    report
}

/// Record the cause and completed work of a failed count, with no numeric root count.
fn fiber_root_count_error_report(
    error: LocalFieldError,
    sturm_sequence_length: usize,
    retained_refinement_steps: usize,
    certainty: Certainty,
) -> AlgebraicFiberRootCountReport {
    let (status, message) = match error {
        LocalFieldError::StorageUnavailable => (
            AlgebraicFiberRootCountStatus::StorageUnavailable,
            "could not reserve storage for fiber root counting",
        ),
        LocalFieldError::BudgetExhausted => (
            AlgebraicFiberRootCountStatus::BudgetExhausted,
            "the enclosing work budget denied the operation",
        ),
        LocalFieldError::InvalidEvidence => (
            AlgebraicFiberRootCountStatus::InvalidEvidence,
            "the retained algebraic-root evidence is invalid",
        ),
        LocalFieldError::InvalidInterval => (
            AlgebraicFiberRootCountStatus::InvalidInterval,
            "the fiber bounds are reversed or the open interval has zero width",
        ),
        LocalFieldError::UnsupportedCoefficient => (
            AlgebraicFiberRootCountStatus::UnsupportedCoefficient,
            "a specialized coefficient could not be represented in the selected field",
        ),
        LocalFieldError::DivisionByZero => (
            AlgebraicFiberRootCountStatus::Undecided,
            "a local-field Sturm divisor vanished at the retained root",
        ),
        LocalFieldError::Undecided => (
            AlgebraicFiberRootCountStatus::Undecided,
            "exact local-field arithmetic or coefficient signing did not complete",
        ),
    };
    fiber_root_count_report(
        status,
        None,
        sturm_sequence_length,
        retained_refinement_steps,
        certainty,
        Some(message),
    )
}

/// Assemble the root count, status, work counters and weakest consumed certainty for one query.
fn fiber_root_count_report(
    status: AlgebraicFiberRootCountStatus,
    distinct_root_count: Option<usize>,
    sturm_sequence_length: usize,
    retained_refinement_steps: usize,
    certainty: Certainty,
    message: Option<&'static str>,
) -> AlgebraicFiberRootCountReport {
    AlgebraicFiberRootCountReport {
        status,
        distinct_root_count,
        sturm_sequence_length,
        retained_refinement_steps,
        certainty,
        message,
    }
}

/// Preserves a bounded selected-fiber isolator as the hot schedule without
/// treating dyadic root separation depth as a mathematical boundary.
#[inline]
pub fn isolate_bivariate_fiber_roots_at_algebraic_parameter_complete(
    polynomial: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    retained_root: &AlgebraicRootRepresentation,
    fiber_lower: &Real,
    fiber_upper: &Real,
    config: AlgebraicFiberRootIsolationConfig,
    predicate_policy: crate::PredicatePolicy,
) -> AlgebraicFiberRootIsolationReport {
    let report = isolate_bivariate_fiber_roots_at_algebraic_parameter(
        polynomial,
        retained_parameter,
        retained_root,
        fiber_lower,
        fiber_upper,
        config,
        predicate_policy,
    );
    if report.status != AlgebraicFiberRootIsolationStatus::DepthLimit
        || config.max_subdivision_depth == usize::MAX
    {
        return report;
    }
    #[cfg(feature = "dispatch-trace")]
    hyperreal::dispatch_trace::record(
        "hypersolve",
        "selected-fiber-root-isolation",
        "unbounded-cold-continuation",
    );
    isolate_bivariate_fiber_roots_at_algebraic_parameter(
        polynomial,
        retained_parameter,
        retained_root,
        fiber_lower,
        fiber_upper,
        AlgebraicFiberRootIsolationConfig {
            max_subdivision_depth: usize::MAX,
            ..config
        },
        predicate_policy,
    )
}

#[cfg(test)]
mod tests;
