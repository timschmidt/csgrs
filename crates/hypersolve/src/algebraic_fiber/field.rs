//! Owned residues and strict substitution between selected algebraic parameters.
//!
//! A field keeps the mutable isolator and temporary proofs together. Values
//! share immutable evidence so a later field can reuse an admitted selection.

use std::{borrow::Cow, cell::RefCell, cmp::Ordering, collections::TryReserveError};

use hyperlimit::PredicatePolicy;
use hyperreal::{Real, RealSign};
use triomphe::Arc;

use super::{
    LocalAlgebraicField, LocalFieldElement, LocalFieldError,
    local_field_element_is_structurally_zero, replay_local_algebraic_field_selection,
};
use crate::algebraic::{AlgebraicRootAffineRelation, AlgebraicRootRepresentation};
use crate::classification::UncertaintyReason;
use crate::integer_interpolation::array_row;
use crate::represented_root::copy_represented_root;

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

/// Distinguish a caller-editable presentation from an immutable selection
/// already admitted by this module. Only the latter can skip cold replay.
enum TransportSource<'a> {
    /// A rational-function argument whose interval and count may have changed.
    Supplied(
        /// Borrow the complete presentation until replay and any required cache copy finish.
        &'a AlgebraicRootRepresentation,
    ),
    /// An owned value keeps its original or refined certificate alive.
    Admitted(
        /// Share the value's root owner if the substitution needs a new cache entry.
        &'a Arc<AlgebraicRootRepresentation>,
    ),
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
/// Equality compares the original presentation and stored coefficient rows.
/// Finishing may refine the saved interval without changing equality. To
/// compare mathematical values, subtract them in a compatible field and
/// certify the sign of the difference.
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

/// Replay a new external selection before inferring a substitution. A strict
/// sign change in a proper linear or quadratic interval proves exactly one
/// interior root. Use immediate endpoint signs when available, without
/// constructing comparison operands or invoking refinement. Endpoint zeros,
/// equal signs and higher degrees need the full field admission proof.
fn replay_import(root: &AlgebraicRootRepresentation) -> Result<(), LocalFieldError> {
    let polynomial = &root.polynomial_coefficients;
    if polynomial.len() <= 3
        && root.interval.exact_root.is_none()
        && root.has_valid_local_evidence()
    {
        let sign = |point| Real::eval_poly_up_to_positive_scale(polynomial, point).immediate_sign();
        if matches!(
            (sign(&root.interval.lower), sign(&root.interval.upper)),
            (Some(RealSign::Negative), Some(RealSign::Positive))
                | (Some(RealSign::Positive), Some(RealSign::Negative))
        ) {
            return Ok(());
        }
    }
    replay_local_algebraic_field_selection(root)
}

/// Keep a certificate or residue alive across field batches. The owner
/// needs its own allocation even when all coefficient rows already exist.
fn share<T>(value: T) -> Result<Arc<T>, AlgebraicFieldError> {
    Arc::try_new(value).map_err(|_| AlgebraicFieldError::StorageUnavailable)
}

impl AlgebraicField {
    /// Start a strict arithmetic batch. Replay an explicit point or an uncached
    /// singleton against the polynomial. Otherwise require exactly one
    /// distinct root in `(lower, upper]`, including for repeated roots.
    /// Invalid selections and inconclusive strict proofs have distinct errors.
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

    /// Resolve the source parameter as the current one or an exact affine
    /// image of it. Immutable cache keys include the entire presentation.
    /// On a miss, prove ownership before a comparison can use nesting.
    /// Poll the active scope before consulting a cached relation and before
    /// retaining a new one. A refused proof leaves the cache unchanged.
    /// Only a completed search without a certificate permits trying another presentation.
    fn parameter_transport(
        &self,
        source: TransportSource<'_>,
    ) -> Result<Option<AlgebraicRootAffineRelation>, AlgebraicFieldError> {
        crate::work_budget::check_work().map_err(|_| AlgebraicFieldError::BudgetExhausted)?;
        let root = match source {
            TransportSource::Supplied(root) => root,
            TransportSource::Admitted(owner) => owner.as_ref(),
        };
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
        if let TransportSource::Supplied(root) = source {
            let replay = replay_import(root);
            crate::work_budget::check_work().map_err(|_| AlgebraicFieldError::BudgetExhausted)?;
            replay?;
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
        let owner = match source {
            TransportSource::Supplied(root) => share(copy_represented_root(root)?)?,
            TransportSource::Admitted(owner) => owner.clone(),
        };
        self.cache_transport(owner, relation.clone())?;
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
        let relation = self
            .parameter_transport(TransportSource::Admitted(&value.source))
            .or_else(|error| {
                if error != AlgebraicFieldError::Undecided
                    || Arc::ptr_eq(&value.root, &value.source)
                {
                    return Err(error);
                }
                let relation = self.parameter_transport(TransportSource::Admitted(&value.root))?;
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
    /// A first import must prove the same point membership or half-open
    /// interval ownership as [`Self::new`]. A stored unit count alone cannot
    /// select a conjugate. A changed presentation needs its own proof.
    /// The denominator check applies even when the numerator is zero.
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
        let (numerator, denominator) =
            match self.parameter_transport(TransportSource::Supplied(parameter))? {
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

#[cfg(test)]
mod tests;
