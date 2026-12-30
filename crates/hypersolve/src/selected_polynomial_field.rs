//! Finite polynomial extensions with retained real-root selections.
//!
//! A value is a rational function in one selected generator over its parent
//! field. Parent fields are shared, so dependent roots retain a construction
//! graph rather than becoming independently projected coordinates. Recursive
//! quadratic fields remain the native base specialization. Local monic
//! reduction preserves values on the original relation, including when that
//! relation is reducible or repeated; denominators need only be nonzero at
//! the selected root. No irreducibility or global inverse is assumed.
//!
//! One shared promotion unit admits each new extension's selection proof.
//! Arithmetic and remainder work inside that proof are not a total work,
//! coefficient-size, memory or cancellation bound. Common fields retain exact
//! embeddings of independent selections; construction-identity checks alone
//! do not decide equality of arbitrary algebraic values.
//!
//! [`SelectedPolynomialArithmeticError::Uncertain`] carries a refused buffer,
//! stopped work scope or undecided native reduction through field arithmetic.
//! Predicates and replay preserve the original [`UncertaintyReason`].
//! Refused shared field and value allocations give
//! [`UncertaintyReason::StorageUnavailable`]. Interrupted construction
//! gives [`UncertaintyReason::BudgetExhausted`]. Scalar arithmetic can
//! allocate separately.

mod definition;
/// Carries shared scalar definitions for replay without geometric incidence history.
///
pub use definition::SelectedPolynomialDefinition;
/// References earlier records to preserve dependencies among selected values.
///
pub use definition::SelectedPolynomialDefinitionNode;
/// Distinguishes an oversized definition graph from a refused allocation.
///
pub use definition::SelectedPolynomialExportError;
/// Reports that the graph cannot fit within the inclusive record allowance.
///
pub use definition::SelectedPolynomialNodeLimit;
/// Rejects incomplete or incompatible definitions before releasing any replayed output.
///
pub use definition::SelectedPolynomialReplayError;
/// Retains the polynomial and selection data needed to recheck a native root.
///
pub use definition::SelectedPolynomialRootDefinition;

mod filter;
mod inverse;
mod normalize;
mod witness;

mod bounds;
/// Bounds a retained field element without changing its exact representation.
///
pub use bounds::SelectedPolynomialEnclosure;
mod join;
/// Embeds both operand fields in a common field while preserving generator relations.
///
pub use join::SelectedPolynomialJoin;

use std::cmp::Ordering;
use triomphe::Arc;

use hyperreal::{Real, RealSign};

use crate::classification::{
    Classification, UncertaintyReason, check_arithmetic_work, share_coefficient,
};
use crate::integer_interpolation::{array_row, reserved_row};
use crate::ordered_field_roots::OrderedFieldPolynomialContext;
use crate::recursive_quadratic_field::{
    RecursiveQuadraticField, RecursiveQuadraticProjectiveScalar, RecursiveQuadraticValue,
};
use crate::root_isolation::copy_row;
use crate::{
    IsolatedRootInterval, SelectedAlgebraContext, ordered_field_count_roots,
    ordered_field_sign_at_selected_root,
};

/// Arithmetic that could not retain the requested field value.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SelectedPolynomialArithmeticError {
    /// The operands need an embedding not supplied by their ancestor chain.
    IncompatibleField,
    /// An underlying construction declined without a more specific cause.
    /// An optional representation may give way to another exact construction.
    ConstructionUnavailable,
    /// A native base has no adjoined polynomial generator.
    NoPolynomialGenerator,
    /// A checked buffer, work limit or undecided reduction stopped construction.
    /// Preserve the reason through selection and exact predicates.
    Uncertain(
        /// Original failure from coefficient storage or transport.
        UncertaintyReason,
    ),
}

/// Checked extent overflow and unavailable tensor rows have the same
/// retry contract as a failed reservation.
const STORAGE_UNAVAILABLE: SelectedPolynomialArithmeticError =
    SelectedPolynomialArithmeticError::Uncertain(UncertaintyReason::StorageUnavailable);

impl From<UncertaintyReason> for SelectedPolynomialArithmeticError {
    /// A missing native construction permits another representation.
    /// Preserve all other reasons, including work and storage refusal.
    fn from(reason: UncertaintyReason) -> Self {
        match reason {
            UncertaintyReason::Unsupported => Self::ConstructionUnavailable,
            reason => Self::Uncertain(reason),
        }
    }
}

impl From<std::collections::TryReserveError> for SelectedPolynomialArithmeticError {
    /// A refused coefficient buffer does not imply a configured work limit.
    fn from(_: std::collections::TryReserveError) -> Self {
        STORAGE_UNAVAILABLE
    }
}

impl<E> From<std::collections::TryReserveError> for SelectedPolynomialError<E> {
    /// Keep a rejected proof or join buffer retryable across field predicates.
    fn from(_: std::collections::TryReserveError) -> Self {
        Self::Uncertain(UncertaintyReason::StorageUnavailable)
    }
}

/// A failed selection or exact field operation.
#[derive(Debug)]
pub enum SelectedPolynomialError<E> {
    /// Failure from the caller's selected-algebra authority.
    Context(
        /// Original error from the supplied decision context.
        E,
    ),
    /// A field construction could not be completed. Checked
    /// storage and transport failures enter the classification path through [`Self::Uncertain`].
    Arithmetic(
        /// Underlying field construction or arithmetic failure.
        SelectedPolynomialArithmeticError,
    ),
    /// The open selector is reversed, empty, or has a defining root at an endpoint.
    InvalidSelector,
    /// Supplied closed bounds are reversed or do not contain the retained value.
    InvalidEnclosure,
    /// The defining equation vanishes identically in the parent field.
    ZeroPolynomial,
    /// The selector contains no real root of the defining equation.
    NoRoot,
    /// The selector contains this many distinct roots and selects none uniquely.
    MultipleRoots(
        /// Strict distinct-root count in the open selector.
        usize,
    ),
    /// A rational value's denominator vanishes at the selected root.
    ZeroDenominator,
    /// Internal ordered-field contexts propagate an undecided predicate.
    /// Public selection and value predicates return this as `Classification`.
    Uncertain(
        /// Reason the underlying decision did not complete.
        UncertaintyReason,
    ),
}

impl<E> From<SelectedPolynomialArithmeticError> for SelectedPolynomialError<E> {
    /// Forward the original uncertainty through optional field
    /// optimizations and classification. Preserve other arithmetic causes.
    fn from(error: SelectedPolynomialArithmeticError) -> Self {
        match error {
            SelectedPolynomialArithmeticError::Uncertain(reason) => Self::Uncertain(reason),
            other => Self::Arithmetic(other),
        }
    }
}

/// Unclassified failures of representation or arithmetic before a predicate is requested.
type ArithmeticResult<T> = Result<T, SelectedPolynomialArithmeticError>;
/// Carry predicate certainty separately from invalid input and construction errors.
type ExactResult<T, E> = Result<Classification<T>, SelectedPolynomialError<E>>;

/// An admitted coefficient field or one selected polynomial extension.
#[derive(Clone)]
pub struct SelectedPolynomialField(
    /// Shared construction authority for values and dependent selections.
    Arc<FieldData>,
);

impl std::fmt::Debug for SelectedPolynomialField {
    /// Report the field kind. For an extension, include the defining coefficient count,
    /// whether the selected interval records an exact root, and whether it retains an origin.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let mut debug = f.debug_struct("SelectedPolynomialField");
        match self.0.as_ref() {
            FieldData::Recursive(_) => {
                debug.field("kind", &"recursive");
            }
            FieldData::Extension {
                defining,
                interval,
                origin,
                ..
            } => {
                debug
                    .field("kind", &"extension")
                    .field("defining_coefficients", &defining.len())
                    .field("exact_root", &interval.exact_root.is_some())
                    .field("has_origin", &origin.is_some());
            }
        }
        // Parent selections and coefficient values form a shared graph.
        debug.finish_non_exhaustive()
    }
}

#[derive(Debug)]
/// Coefficient authority for a native field or a single certified real-root extension.
enum FieldData {
    /// Reuse a native recursive field and its existing selected sources.
    Recursive(
        /// Native construction authority for this coefficient field.
        RecursiveQuadraticField,
    ),
    /// One root selected by an original equation over its parent.
    Extension {
        /// Shared field in which the defining coefficients are interpreted.
        parent: SelectedPolynomialField,
        /// Original ascending coefficients lifted into the parent, including trailing zeros.
        defining: Vec<SelectedPolynomialValue>,
        /// Relation for arithmetic reduction, possibly linear after proving a parent image.
        monic: Vec<SelectedPolynomialValue>,
        /// Open interval containing precisely the selected distinct root of the original equation.
        interval: IsolatedRootInterval,
        /// Source selection whose image a join proved by replay or by checking a parent generator.
        origin: Option<GeneratorOrigin>,
    },
}

/// Retain a join's source selection for subsequent embeddings and replay.
struct GeneratorOrigin(
    /// Original field whose generator maps to this extension's generator.
    SelectedPolynomialField,
);

impl std::fmt::Debug for GeneratorOrigin {
    /// Omit the recursive source graph when formatting origin diagnostics.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        // Do not expand a shared proof graph into a diagnostic tree.
        f.debug_struct("GeneratorOrigin").finish_non_exhaustive()
    }
}

/// A finite rational value retaining its selected field and denominator proof.
#[derive(Clone)]
pub struct SelectedPolynomialValue(
    /// Shared coordinates and the field in which their denominator was certified.
    Arc<ValueData>,
);

impl std::fmt::Debug for SelectedPolynomialValue {
    /// Report coordinate kind and stored term counts without expanding shared coefficients.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let mut debug = f.debug_struct("SelectedPolynomialValue");
        debug.field("field", &self.0.field);
        match &self.0.coordinates {
            Coordinates::Recursive(_) => {
                debug.field("kind", &"recursive");
            }
            Coordinates::Extension {
                numerator,
                denominator,
            } => {
                debug
                    .field("numerator_terms", &numerator.len())
                    .field("denominator_terms", &denominator.len());
            }
        }
        // Never expand repeated parent values into a diagnostic tree.
        debug.finish_non_exhaustive()
    }
}

#[derive(Debug)]
/// Bind projective coordinates to the construction that gives them meaning.
struct ValueData {
    /// Native or polynomial coefficient authority shared with other operands.
    field: SelectedPolynomialField,
    /// Quotient evaluated in this particular field.
    coordinates: Coordinates,
}

#[derive(Debug)]
/// Native scalar quotient or two polynomials evaluated at one selected generator.
enum Coordinates {
    /// Projective numerator and certified positive denominator in the native field.
    Recursive(
        /// Selected native numerator and its positive denominator.
        RecursiveQuadraticProjectiveScalar,
    ),
    /// Reduced polynomials with coefficients in the immediate parent.
    Extension {
        /// Ascending coefficients of the dividend.
        numerator: Vec<SelectedPolynomialValue>,
        /// Ascending coefficients of a divisor proved positive at the selected generator.
        denominator: Vec<SelectedPolynomialValue>,
    },
}

/// Publish a decision or propagate uncertainty, giving reached shared budget limits precedence.
fn finish<T, E>(result: Result<T, SelectedPolynomialError<E>>) -> ExactResult<T, E> {
    if crate::work_budget::exhaustion().is_some() {
        return Ok(Classification::Uncertain(
            UncertaintyReason::BudgetExhausted,
        ));
    }
    match result {
        Ok(value) => Ok(Classification::Decided(value)),
        Err(SelectedPolynomialError::Uncertain(reason)) => Ok(Classification::Uncertain(reason)),
        Err(error) => Err(error),
    }
}

/// Let a failed optional representation yield to another exact construction.
/// Propagate explicit work and storage refusals, context errors and invalid
/// selections. Missing construction support or ordinary uncertainty can decline.
fn optional_representation<T, E>(
    result: Result<Option<T>, SelectedPolynomialError<E>>,
) -> Result<Option<T>, SelectedPolynomialError<E>> {
    match result {
        Err(SelectedPolynomialError::Arithmetic(
            SelectedPolynomialArithmeticError::ConstructionUnavailable,
        )) => Ok(None),
        Err(SelectedPolynomialError::Uncertain(reason)) if !reason.is_resource_failure() => {
            Ok(None)
        }
        result => result,
    }
}

/// Map absent native arithmetic to a construction error without inferring budget exhaustion.
fn unavailable<T>(value: Option<T>) -> ArithmeticResult<T> {
    value.ok_or(SelectedPolynomialArithmeticError::ConstructionUnavailable)
}

/// Translate native absence into a construction error and preserve undecided predicate reasons.
fn require_native<T, E>(value: Classification<Option<T>>) -> Result<T, SelectedPolynomialError<E>> {
    match value {
        Classification::Decided(value) => Ok(unavailable(value)?),
        Classification::Uncertain(reason) => Err(SelectedPolynomialError::Uncertain(reason)),
    }
}

impl SelectedPolynomialField {
    /// Retains an existing admitted native coefficient field without projection.
    /// Its existing selected-root and positive-radical preconditions still apply.
    /// A refused owner or work interruption gives
    /// [`SelectedPolynomialArithmeticError::Uncertain`] with the original reason.
    pub fn from_recursive(field: RecursiveQuadraticField) -> ArithmeticResult<Self> {
        Self::from_data(FieldData::Recursive(field))
    }

    /// Share a native authority or a selection whose singleton proof is
    /// complete. Release the entire recipe on a refusal or work stop.
    fn from_data(data: FieldData) -> ArithmeticResult<Self> {
        Ok(Self(share_coefficient(data)?))
    }

    /// Test shared construction authority. Two wrappers around the same
    /// native handle share authority. Independently selected polynomial
    /// extensions need an embedding even when their roots are equal.
    pub fn shares_authority(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.0, &other.0)
            || match (self.0.as_ref(), other.0.as_ref()) {
                (FieldData::Recursive(a), FieldData::Recursive(b)) => a.same_field(b),
                _ => false,
            }
    }

    /// The retained coefficient field of a polynomial extension.
    pub fn parent(&self) -> Option<&Self> {
        match self.0.as_ref() {
            FieldData::Extension { parent, .. } => Some(parent),
            _ => None,
        }
    }

    /// Original coefficients lifted into the parent, in ascending powers.
    /// Preserves repeated factors and authored trailing zeros, even if arithmetic
    /// can reduce by a lower-degree relation. Returns `None` for a native field.
    pub fn defining_polynomial(&self) -> Option<&[SelectedPolynomialValue]> {
        match self.0.as_ref() {
            FieldData::Extension { defining, .. } => Some(defining),
            _ => None,
        }
    }

    /// Certified open singleton bounds; the defining equation is nonzero at both.
    pub fn isolating_bounds(&self) -> Option<[&Real; 2]> {
        match self.0.as_ref() {
            FieldData::Extension { interval, .. } => Some([&interval.lower, &interval.upper]),
            _ => None,
        }
    }

    /// Embed a scalar at every level with denominator one. Propagate
    /// refused rows and shared values or a stop in the active work scope.
    pub fn constant(&self, value: Real) -> ArithmeticResult<SelectedPolynomialValue> {
        match self.0.as_ref() {
            FieldData::Recursive(field) => {
                self.recursive_value(field.constant(value)?, field.constant(Real::one())?)
            }
            FieldData::Extension { parent, .. } => self.extension_value(
                array_row([parent.constant(value)?])?,
                array_row([parent.constant(Real::one())?])?,
            ),
        }
    }

    /// Imports a native value through the same native field or its descendants.
    pub fn import_recursive(
        &self,
        value: &RecursiveQuadraticValue,
    ) -> ArithmeticResult<SelectedPolynomialValue> {
        match self.0.as_ref() {
            FieldData::Recursive(field) => {
                if !field.contains_field(&value.field()) {
                    return Err(SelectedPolynomialArithmeticError::IncompatibleField);
                }
                self.recursive_value(field.lift(value)?, field.constant(Real::one())?)
            }
            FieldData::Extension { parent, .. } => self.lift(&parent.import_recursive(value)?),
        }
    }

    /// Lift through certified ancestor inclusions, retaining selections.
    /// An unrelated authority needs an explicit join. Even when both
    /// authorities coincide, a stopped work scope blocks publication.
    pub fn lift(
        &self,
        value: &SelectedPolynomialValue,
    ) -> ArithmeticResult<SelectedPolynomialValue> {
        check_arithmetic_work()?;
        if self.shares_authority(value.field()) {
            return Ok(value.clone());
        }
        match (self.0.as_ref(), &value.0.coordinates) {
            (FieldData::Recursive(field), Coordinates::Recursive(scalar)) => {
                if !field.contains_field(&scalar.numerator.field()) {
                    return Err(SelectedPolynomialArithmeticError::IncompatibleField);
                }
                self.recursive_value(
                    field.lift(&scalar.numerator)?,
                    field.lift(&scalar.denominator)?,
                )
            }
            (FieldData::Extension { parent, .. }, _) => self.extension_value(
                array_row([parent.lift(value)?])?,
                array_row([parent.constant(Real::one())?])?,
            ),
            _ => Err(SelectedPolynomialArithmeticError::IncompatibleField),
        }
    }

    /// Return the selected root and its full original relation. A native
    /// field has no polynomial generator. A refused coordinate row or owner returns
    /// [`SelectedPolynomialArithmeticError::Uncertain`] with [`UncertaintyReason::StorageUnavailable`].
    pub fn generator(&self) -> ArithmeticResult<SelectedPolynomialValue> {
        let Some(parent) = self.parent() else {
            return Err(SelectedPolynomialArithmeticError::NoPolynomialGenerator);
        };
        self.extension_value(
            array_row([
                parent.constant(Real::zero())?,
                parent.constant(Real::one())?,
            ])?,
            array_row([parent.constant(Real::one())?])?,
        )
    }

    /// Evaluates ascending coefficients at an exact represented scalar.
    /// Coefficients must belong to this field or an admitted ancestor. The
    /// existing field arithmetic retains their selections and denominator
    /// proofs; this operation makes no root-selection or nonzero claim.
    pub fn evaluate_polynomial(
        &self,
        coefficients: &[SelectedPolynomialValue],
        point: &Real,
    ) -> ArithmeticResult<SelectedPolynomialValue> {
        self.lift(&evaluate(coefficients, point, self)?)
    }

    /// Adjoins the unique distinct root in the supplied open interval.
    ///
    /// Strict Sturm root counting replays the selector; repeated and reducible
    /// relations remain valid. No caller-supplied root count is trusted. Zero
    /// equations, no root, multiple roots and invalid selectors are distinct
    /// errors. Unavailable decisions and reached work limits remain uncertain.
    /// A new extension charges one promotion before counting roots. If a
    /// represented linear or quadratic root replays in the parent field,
    /// arithmetic can use a linear relation. [`Self::defining_polynomial`]
    /// still returns the original lifted coefficients. Refused storage
    /// for a defining row, monic row or shared owner gives
    /// [`UncertaintyReason::StorageUnavailable`].
    pub fn select<C: SelectedAlgebraContext>(
        &self,
        coefficients: Vec<SelectedPolynomialValue>,
        lower: Real,
        upper: Real,
        policy: &C,
    ) -> ExactResult<Self, C::Error> {
        finish(
            policy.strict_predicate_pass(|| self.select_strict(coefficients, lower, upper, policy)),
        )
    }

    /// Select in the current coefficient field without attaching a join origin.
    fn select_strict<C: SelectedAlgebraContext>(
        &self,
        coefficients: Vec<SelectedPolynomialValue>,
        lower: Real,
        upper: Real,
        policy: &C,
    ) -> Result<Self, SelectedPolynomialError<C::Error>> {
        self.select_strict_with_origin(coefficients, lower, upper, None, policy)
    }

    /// Validate the bounds, lift the original coefficients, charge the promotion, then
    /// prove a singleton by strict root counting. A join can retain the source whose
    /// coefficients it transported. A proved parent image permits linear reduction.
    fn select_strict_with_origin<C: SelectedAlgebraContext>(
        &self,
        coefficients: Vec<SelectedPolynomialValue>,
        lower: Real,
        upper: Real,
        origin: Option<Self>,
        policy: &C,
    ) -> Result<Self, SelectedPolynomialError<C::Error>> {
        match policy.real_sign(&(&upper - &lower)) {
            Some(RealSign::Positive) => {}
            Some(_) => return Err(SelectedPolynomialError::InvalidSelector),
            None => {
                return Err(SelectedPolynomialError::Uncertain(
                    UncertaintyReason::RealSign,
                ));
            }
        }
        let mut defining = reserved_row(coefficients.len())?;
        for value in &coefficients {
            defining.push(self.lift(value)?);
        }
        crate::work_budget::consume(crate::work_budget::WorkKind::AlgebraicPromotion, 1)
            .map_err(|_| SelectedPolynomialError::Uncertain(UncertaintyReason::BudgetExhausted))?;
        let mut reduced = defining.as_slice();
        while let Some((value, rest)) = reduced.split_last() {
            if value.sign_strict(policy)? != RealSign::Zero {
                break;
            }
            reduced = rest;
        }
        if reduced.is_empty() {
            return Err(SelectedPolynomialError::ZeroPolynomial);
        }
        if reduced.len() == 1 {
            return Err(SelectedPolynomialError::NoRoot);
        }
        for endpoint in [&lower, &upper] {
            if evaluate(reduced, endpoint, self)?.sign_strict(policy)? == RealSign::Zero {
                return Err(SelectedPolynomialError::InvalidSelector);
            }
        }
        let mut context = SelectedPolynomialContext {
            field: self.clone(),
            policy,
        };
        match ordered_field_count_roots(reduced, &lower, &upper, &mut context)? {
            Some(0) => return Err(SelectedPolynomialError::NoRoot),
            Some(1) => {}
            Some(count) => return Err(SelectedPolynomialError::MultipleRoots(count)),
            None => {
                return Err(SelectedPolynomialError::Uncertain(
                    UncertaintyReason::Predicate,
                ));
            }
        }
        let leading = reduced
            .last()
            .expect("a nonconstant relation has a leading term");
        let inverse = leading.reciprocal_strict(policy)?;
        let mut monic = reserved_row(reduced.len())?;
        for value in reduced {
            monic.push(value.multiply(&inverse)?);
        }
        if let Some(image) = witness::parent_image(self, &defining, &monic, &lower, &upper, policy)?
        {
            // The reduced relation has at least two terms.
            monic.clear();
            monic.push(image.scale(&Real::from(-1))?);
            monic.push(self.constant(Real::one())?);
        }
        Ok(Self::from_data(FieldData::Extension {
            parent: self.clone(),
            defining,
            monic,
            origin: origin.map(GeneratorOrigin),
            interval: IsolatedRootInterval {
                lower,
                upper,
                exact_root: None,
                distinct_root_count: 1,
            },
        })?)
    }

    /// Bind reduced coordinates to this field after the caller has
    /// proved denominator positivity. Tuple normalization also uses
    /// this path so it can preserve a single scale across all entries.
    fn value(&self, coordinates: Coordinates) -> ArithmeticResult<SelectedPolynomialValue> {
        Ok(SelectedPolynomialValue(share_coefficient(ValueData {
            field: self.clone(),
            coordinates,
        })?))
    }

    /// Construct a native quotient from a denominator the caller has proved positive.
    /// Normalize its positive scale and compact a rational quotient when available.
    /// An inconclusive inverse leaves the original pair intact. A refused
    /// inverse or product row propagates through the arithmetic result.
    fn recursive_value(
        &self,
        numerator: RecursiveQuadraticValue,
        denominator: RecursiveQuadraticValue,
    ) -> ArithmeticResult<SelectedPolynomialValue> {
        let mut pair = [numerator, denominator];
        RecursiveQuadraticValue::normalize_positive_scale(&mut pair)?;
        let [numerator, denominator] = pair;
        let scalar = RecursiveQuadraticProjectiveScalar {
            numerator,
            denominator,
        };
        let scalar = scalar.normalized_rational_quotient()?.unwrap_or(scalar);
        self.value(Coordinates::Recursive(scalar))
    }

    /// Reduce numerator and denominator independently. Callers supply a proof of positivity at this root.
    fn extension_value(
        &self,
        numerator: Vec<SelectedPolynomialValue>,
        denominator: Vec<SelectedPolynomialValue>,
    ) -> ArithmeticResult<SelectedPolynomialValue> {
        self.value(Coordinates::Extension {
            numerator: self.reduce(numerator)?,
            denominator: self.reduce(denominator)?,
        })
    }

    /// Eliminate high powers with the stored monic relation, trim known zero terms, and retain a constant for zero.
    fn reduce(
        &self,
        mut polynomial: Vec<SelectedPolynomialValue>,
    ) -> ArithmeticResult<Vec<SelectedPolynomialValue>> {
        let FieldData::Extension { parent, monic, .. } = self.0.as_ref() else {
            return Err(SelectedPolynomialArithmeticError::NoPolynomialGenerator);
        };
        let degree = monic.len() - 1;
        while polynomial.len() > degree {
            let leading = polynomial.pop().expect("one coefficient is eliminated");
            let shift = polynomial.len() - degree;
            if leading.has_structurally_zero_numerator() {
                continue;
            }
            for (index, coefficient) in monic[..degree].iter().enumerate() {
                polynomial[shift + index] =
                    polynomial[shift + index].subtract(&leading.multiply(coefficient)?)?;
            }
        }
        while polynomial.len() > 1
            && polynomial
                .last()
                .is_some_and(SelectedPolynomialValue::has_structurally_zero_numerator)
        {
            polynomial.pop();
        }
        if polynomial.is_empty() {
            polynomial.try_reserve_exact(1)?;
            polynomial.push(parent.constant(Real::zero())?);
        }
        Ok(polynomial)
    }
}

impl SelectedPolynomialValue {
    /// Field retaining this value's selected dependencies.
    pub fn field(&self) -> &SelectedPolynomialField {
        &self.0.field
    }

    /// Prove the numerator zero from its coefficients alone. Denominators
    /// are positive by construction. A native coefficient can have a
    /// structural zero proof even without a stored rational zero. A false
    /// result leaves cancellations at the selected roots undecided.
    fn has_structurally_zero_numerator(&self) -> bool {
        match &self.0.coordinates {
            Coordinates::Recursive(scalar) => scalar.numerator.is_structurally_zero(),
            Coordinates::Extension { numerator, .. } => {
                numerator.iter().all(Self::has_structurally_zero_numerator)
            }
        }
    }

    /// Recognize a stored unit numerator and unit denominator, including constant parent polynomials.
    fn stored_one(&self) -> bool {
        match &self.0.coordinates {
            Coordinates::Recursive(scalar) => {
                scalar.numerator.is_coefficientwise_stored_one()
                    && scalar.denominator.is_coefficientwise_stored_one()
            }
            Coordinates::Extension {
                numerator,
                denominator,
            } => {
                matches!(numerator.as_slice(), [one] if one.stored_one())
                    && matches!(denominator.as_slice(), [one] if one.stored_one())
            }
        }
    }

    /// Lift the ancestor operand into the descendant field, trying the opposite direction on an incompatible lift.
    fn align(&self, other: &Self) -> ArithmeticResult<(SelectedPolynomialField, Self, Self)> {
        match self.field().lift(other) {
            Ok(other) => Ok((self.field().clone(), self.clone(), other)),
            Err(SelectedPolynomialArithmeticError::IncompatibleField) => Ok((
                other.field().clone(),
                other.field().lift(self)?,
                other.clone(),
            )),
            Err(error) => Err(error),
        }
    }

    /// Exact addition through the common ancestor chain.
    /// Cross products of extension numerators and denominators use the
    /// same checked coefficient reservations as [`Self::multiply`].
    pub fn add(&self, other: &Self) -> ArithmeticResult<Self> {
        let (field, left, right) = self.align(other)?;
        // Values already own their denominator proofs. These structural
        // identities preserve the aligned field and its selected dependencies.
        if left.has_structurally_zero_numerator() {
            return Ok(right);
        }
        if right.has_structurally_zero_numerator() {
            return Ok(left);
        }
        match (&left.0.coordinates, &right.0.coordinates) {
            (Coordinates::Recursive(a), Coordinates::Recursive(b)) => field.recursive_value(
                a.numerator
                    .multiply(&b.denominator)?
                    .add(&b.numerator.multiply(&a.denominator)?)?,
                a.denominator.multiply(&b.denominator)?,
            ),
            (
                Coordinates::Extension {
                    numerator: a,
                    denominator: b,
                },
                Coordinates::Extension {
                    numerator: c,
                    denominator: d,
                },
            ) => {
                let parent = field.parent().expect("extension coordinates have a parent");
                field.extension_value(
                    add(&multiply(a, d, parent)?, &multiply(c, b, parent)?, parent)?,
                    multiply(b, d, parent)?,
                )
            }
            _ => Err(SelectedPolynomialArithmeticError::IncompatibleField),
        }
    }

    /// Exact subtraction without changing either operand's selection.
    pub fn subtract(&self, other: &Self) -> ArithmeticResult<Self> {
        self.add(&other.scale(&Real::from(-1))?)
    }

    /// Exact multiplication with local defining-relation reduction.
    ///
    /// Each extension convolution reserves its output before evaluating
    /// coefficient products. A length overflow or refused reservation returns
    /// [`SelectedPolynomialArithmeticError::Uncertain`] with [`UncertaintyReason::StorageUnavailable`] without
    /// changing either operand. This check does not bound other allocations
    /// or the arithmetic needed for individual coefficients.
    pub fn multiply(&self, other: &Self) -> ArithmeticResult<Self> {
        let (field, left, right) = self.align(other)?;
        if left.has_structurally_zero_numerator() || right.has_structurally_zero_numerator() {
            return field.constant(Real::zero());
        }
        if left.stored_one() {
            return Ok(right);
        }
        if right.stored_one() {
            return Ok(left);
        }
        match (&left.0.coordinates, &right.0.coordinates) {
            (Coordinates::Recursive(a), Coordinates::Recursive(b)) => field.recursive_value(
                a.numerator.multiply(&b.numerator)?,
                a.denominator.multiply(&b.denominator)?,
            ),
            (
                Coordinates::Extension {
                    numerator: a,
                    denominator: b,
                },
                Coordinates::Extension {
                    numerator: c,
                    denominator: d,
                },
            ) => {
                let parent = field.parent().expect("extension coordinates have a parent");
                field.extension_value(multiply(a, c, parent)?, multiply(b, d, parent)?)
            }
            _ => Err(SelectedPolynomialArithmeticError::IncompatibleField),
        }
    }

    /// Scale the numerator and retain the denominator proof. Refusal
    /// of either extension row leaves the original value available for retry.
    pub fn scale(&self, scale: &Real) -> ArithmeticResult<Self> {
        match &self.0.coordinates {
            Coordinates::Recursive(scalar) => self
                .field()
                .recursive_value(scalar.numerator.scale(scale)?, scalar.denominator.clone()),
            Coordinates::Extension {
                numerator,
                denominator,
            } => self
                .field()
                .extension_value(scaled_row(numerator, scale)?, copy_row(denominator)?),
        }
    }

    /// Divide after aligning the operands and proving the divisor's sign on
    /// its selected root. A zero divisor there returns
    /// [`SelectedPolynomialError::ZeroDenominator`]. If a factor vanishes
    /// only at a different root of the defining polynomial, the quotient can
    /// still be represented locally with a denominator proved positive.
    /// A global Bézout inverse, when available, keeps subsequent products in
    /// reduced polynomial coordinates. Refused Euclidean, local quotient,
    /// convolution, modular reconstruction and replay rows give uncertainty with
    /// [`UncertaintyReason::StorageUnavailable`], including during the
    /// optional inverse calculation.
    pub fn divide<C: SelectedAlgebraContext>(
        &self,
        other: &Self,
        policy: &C,
    ) -> ExactResult<Self, C::Error> {
        finish(policy.strict_predicate_pass(|| {
            let (_, left, right) = self.align(other)?;
            Ok(left.multiply(&right.reciprocal_strict(policy)?)?)
        }))
    }

    /// Prove a nonzero sign, try a compact inverse, and otherwise swap the local quotient with a positive denominator.
    fn reciprocal_strict<C: SelectedAlgebraContext>(
        &self,
        policy: &C,
    ) -> Result<Self, SelectedPolynomialError<C::Error>> {
        let scale = match self.sign_strict(policy)? {
            RealSign::Zero => return Err(SelectedPolynomialError::ZeroDenominator),
            RealSign::Positive => Real::one(),
            RealSign::Negative => Real::from(-1),
        };
        // A global inverse can keep the selected quotient compact. Nonunits
        // elsewhere retain their original local quotient and denominator proof.
        if let Some(value) = optional_representation(inverse::reciprocal(self, policy))? {
            return Ok(value);
        }
        Ok(match &self.0.coordinates {
            Coordinates::Recursive(scalar) => self.field().recursive_value(
                scalar
                    .denominator
                    .scale(&scale)
                    .map_err(SelectedPolynomialError::Uncertain)?,
                scalar
                    .numerator
                    .scale(&scale)
                    .map_err(SelectedPolynomialError::Uncertain)?,
            )?,
            Coordinates::Extension {
                numerator,
                denominator,
            } => self.field().extension_value(
                scaled_row(denominator, &scale)?,
                scaled_row(numerator, &scale)?,
            )?,
        })
    }

    /// Exact sign on the retained selection, with no approximate terminal.
    pub fn sign<C: SelectedAlgebraContext>(&self, policy: &C) -> ExactResult<RealSign, C::Error> {
        finish(policy.strict_predicate_pass(|| self.sign_strict(policy)))
    }

    /// Retry a declined whole-value predicate in the strict counterpart of an unbounded approximate policy.
    fn sign_strict<C: SelectedAlgebraContext>(
        &self,
        policy: &C,
    ) -> Result<RealSign, SelectedPolynomialError<C::Error>> {
        let result = self.sign_strict_once(policy);
        // This API promises an exact sign. Suppressing the approximate
        // terminal alone still leaves native tensor replay at the caller's
        // 512-step stopping point. Complete a declined whole-value proof in
        // the strict counterpart; bounded speculative passes keep their
        // original decline and every successful predicate keeps its order.
        if matches!(
            result,
            Err(SelectedPolynomialError::Uncertain(
                UncertaintyReason::Predicate
            ))
        ) && policy.selects_approximate_512()
            && !policy.has_bounded_exact_predicate_budget()
        {
            self.sign_strict_once(&policy.strict_counterpart())
        } else {
            result
        }
    }

    /// Check exhaustion, structural and enclosure witnesses, then resolve the numerator sign at the retained selection.
    fn sign_strict_once<C: SelectedAlgebraContext>(
        &self,
        policy: &C,
    ) -> Result<RealSign, SelectedPolynomialError<C::Error>> {
        if crate::work_budget::exhaustion().is_some() {
            return Err(SelectedPolynomialError::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
        }
        if self.has_structurally_zero_numerator() {
            return Ok(RealSign::Zero);
        }
        if let Some(sign) = self
            .sign_from_selection_bounds()
            .map_err(SelectedPolynomialError::Uncertain)?
        {
            return Ok(sign);
        }
        if let Coordinates::Extension { numerator, .. } = &self.0.coordinates {
            if let [constant] = numerator.as_slice() {
                return constant.sign_strict(policy);
            }
            if !self.has_rational_sign_coefficients() {
                for steps in [4, 8, 16, 32] {
                    let sign = self
                        .sign_from_refined_selection_bounds(steps)
                        .map_err(SelectedPolynomialError::Uncertain)?;
                    if crate::work_budget::exhaustion().is_some() {
                        return Err(SelectedPolynomialError::Uncertain(
                            UncertaintyReason::BudgetExhausted,
                        ));
                    }
                    if let Some(sign) = sign {
                        return Ok(sign);
                    }
                }
            }
        }
        match (&self.field().0.as_ref(), &self.0.coordinates) {
            (_, Coordinates::Recursive(scalar)) => match scalar
                .numerator
                .sign(policy)
                .map_err(SelectedPolynomialError::Context)?
            {
                Classification::Decided(sign) => Ok(sign),
                Classification::Uncertain(reason) => {
                    Err(SelectedPolynomialError::Uncertain(reason))
                }
            },
            (
                FieldData::Extension {
                    parent,
                    defining,
                    interval,
                    ..
                },
                Coordinates::Extension { numerator, .. },
            ) => {
                let mut context = SelectedPolynomialContext {
                    field: parent.clone(),
                    policy,
                };
                match ordered_field_sign_at_selected_root(
                    defining,
                    numerator,
                    interval,
                    &mut context,
                )? {
                    Some(Ordering::Less) => Ok(RealSign::Negative),
                    Some(Ordering::Equal) => Ok(RealSign::Zero),
                    Some(Ordering::Greater) => Ok(RealSign::Positive),
                    None => Err(SelectedPolynomialError::Uncertain(
                        UncertaintyReason::Predicate,
                    )),
                }
            }
            _ => Err(SelectedPolynomialArithmeticError::IncompatibleField.into()),
        }
    }
}

/// Adapter to the shared ordered-field isolator and remainder/sign machinery.
/// All coefficient signs run inside a strict pass, even with an approximate policy.
pub struct SelectedPolynomialContext<'a, C> {
    /// Shared selected coefficient field.
    pub field: SelectedPolynomialField,
    /// Caller-owned decision and resource context.
    pub policy: &'a C,
}

impl<C: SelectedAlgebraContext> OrderedFieldPolynomialContext<SelectedPolynomialValue>
    for SelectedPolynomialContext<'_, C>
{
    /// Preserve coefficient construction failures, predicate uncertainty and errors from the caller’s policy.
    type Error = SelectedPolynomialError<C::Error>;
    /// Terminate the selected proof if the polynomial workspace cannot be reserved.
    fn storage_error(_: std::collections::TryReserveError) -> Self::Error {
        Self::Error::Uncertain(UncertaintyReason::StorageUnavailable)
    }
    /// A stopped work scope supplies no coefficient proof.
    fn work_error(_: crate::work_budget::BudgetExceeded) -> Self::Error {
        Self::Error::Uncertain(UncertaintyReason::BudgetExhausted)
    }
    /// Share the value without copying coordinates or charging work.
    /// An interrupted scope cannot supply a coefficient to the next step.
    fn copy_coefficient(
        &mut self,
        value: &SelectedPolynomialValue,
    ) -> Result<SelectedPolynomialValue, Self::Error> {
        check_arithmetic_work().map_err(Self::Error::Uncertain)?;
        Ok(value.clone())
    }
    /// Embed a scalar into the current ordered coefficient field.
    fn constant(&mut self, value: &Real) -> Result<SelectedPolynomialValue, Self::Error> {
        Ok(self.field.constant(value.clone())?)
    }
    /// Lift both coefficients into this context before adding them.
    fn add(
        &mut self,
        a: &SelectedPolynomialValue,
        b: &SelectedPolynomialValue,
    ) -> Result<SelectedPolynomialValue, Self::Error> {
        Ok(self.field.lift(a)?.add(&self.field.lift(b)?)?)
    }
    /// Lift both coefficients into this context before multiplying them.
    fn multiply(
        &mut self,
        a: &SelectedPolynomialValue,
        b: &SelectedPolynomialValue,
    ) -> Result<SelectedPolynomialValue, Self::Error> {
        Ok(self.field.lift(a)?.multiply(&self.field.lift(b)?)?)
    }
    /// Lift the coefficient into this field before applying a scalar factor.
    fn scale(
        &mut self,
        value: &SelectedPolynomialValue,
        scale: &Real,
    ) -> Result<SelectedPolynomialValue, Self::Error> {
        Ok(self.field.lift(value)?.scale(scale)?)
    }
    /// Replace the entire slice only after positive rescaling succeeds for every coefficient.
    fn normalize_positive_scale(
        &mut self,
        values: &mut [SelectedPolynomialValue],
    ) -> Result<(), Self::Error> {
        match normalize::positive_scale(&self.field, values) {
            Ok(normalized) => values.clone_from_slice(&normalized),
            Err(SelectedPolynomialArithmeticError::Uncertain(reason)) => {
                return Err(SelectedPolynomialError::Uncertain(reason));
            }
            // An unavailable representation leaves the original exact tuple usable.
            Err(_) => {}
        }
        Ok(())
    }
    /// Decide the ordering relative to zero inside a strict predicate pass.
    fn sign(&mut self, value: &SelectedPolynomialValue) -> Result<Ordering, Self::Error> {
        self.policy
            .strict_predicate_pass(|| self.field.lift(value)?.sign_strict(self.policy))
            .map(sign_order)
    }
    /// Try a structural numerator proof, a native sign witness or selected
    /// interval bounds. Return `None` if they do not decide the sign.
    fn sign_if_separated(
        &mut self,
        value: &SelectedPolynomialValue,
    ) -> Result<Option<Ordering>, Self::Error> {
        let value = self.field.lift(value)?;
        if value.has_structurally_zero_numerator() {
            return Ok(Some(Ordering::Equal));
        }
        let sign = match &value.0.coordinates {
            Coordinates::Recursive(scalar) => {
                match scalar.numerator.bounded_or_exact_real_witness_sign() {
                    Classification::Decided(sign) => sign,
                    Classification::Uncertain(reason) => {
                        return Err(SelectedPolynomialError::Uncertain(reason));
                    }
                }
            }
            Coordinates::Extension { .. } => value
                .sign_from_selection_bounds()
                .map_err(SelectedPolynomialError::Uncertain)?,
        };
        Ok(sign.map(sign_order))
    }
    /// Allow ten leading eliminations in bounded speculative passes and the full chain otherwise.
    fn remainder_elimination_budget(&self) -> Option<usize> {
        // A speculative bounded pass declines after ten leading eliminations;
        // an unbounded strict pass retains the complete finite remainder chain.
        self.policy
            .has_bounded_exact_predicate_budget()
            .then_some(10)
    }
}

/// Translate an exact real sign to comparison with zero.
fn sign_order(sign: RealSign) -> Ordering {
    match sign {
        RealSign::Negative => Ordering::Less,
        RealSign::Zero => Ordering::Equal,
        RealSign::Positive => Ordering::Greater,
    }
}

/// Evaluate by descending Horner steps from field zero. Coefficients must align through ancestor lifts.
fn evaluate(
    polynomial: &[SelectedPolynomialValue],
    point: &Real,
    field: &SelectedPolynomialField,
) -> ArithmeticResult<SelectedPolynomialValue> {
    let mut result = field.constant(Real::zero())?;
    for coefficient in polynomial.iter().rev() {
        result = result.scale(point)?.add(coefficient)?;
    }
    Ok(result)
}

/// Scale an entire parent row in order. Reserve it before evaluating
/// any coefficient, including for a local reciprocal with a negative sign.
fn scaled_row(
    values: &[SelectedPolynomialValue],
    scale: &Real,
) -> ArithmeticResult<Vec<SelectedPolynomialValue>> {
    let mut output = reserved_row(values.len())?;
    for value in values {
        output.push(value.scale(scale)?);
    }
    Ok(output)
}

/// Add ascending parent-field coefficient vectors, padding the shorter one with zero.
/// A storage failure discards the partial sum.
fn add(
    a: &[SelectedPolynomialValue],
    b: &[SelectedPolynomialValue],
    field: &SelectedPolynomialField,
) -> ArithmeticResult<Vec<SelectedPolynomialValue>> {
    let zero = field.constant(Real::zero())?;
    let count = a.len().max(b.len());
    let mut sum = reserved_row(count)?;
    for i in 0..count {
        sum.push(a.get(i).unwrap_or(&zero).add(b.get(i).unwrap_or(&zero))?);
    }
    Ok(sum)
}

/// Convolve the nonempty parent-field numerator or denominator vectors with checked result storage.
fn multiply(
    a: &[SelectedPolynomialValue],
    b: &[SelectedPolynomialValue],
    field: &SelectedPolynomialField,
) -> ArithmeticResult<Vec<SelectedPolynomialValue>> {
    let count = a
        .len()
        .checked_add(b.len())
        .and_then(|n| n.checked_sub(1))
        .ok_or(STORAGE_UNAVAILABLE)?;
    let mut result = reserved_row(count)?;
    result.resize(count, field.constant(Real::zero())?);
    for (i, left) in a.iter().enumerate() {
        for (j, right) in b.iter().enumerate() {
            result[i + j] = result[i + j].add(&left.multiply(right)?)?;
        }
    }
    Ok(result)
}

/// An optional inverse or parent image may decline an unsupported construction.
/// A refused coefficient buffer must stop the attempt before a fallback can succeed.
#[test]
fn optional_representation_preserves_storage_refusals() {
    let attempt = |error: SelectedPolynomialArithmeticError| {
        finish(optional_representation::<(), ()>(Err(error.into())))
    };
    assert!(matches!(
        attempt(SelectedPolynomialArithmeticError::ConstructionUnavailable),
        Ok(Classification::Decided(None))
    ));
    assert!(matches!(
        attempt(STORAGE_UNAVAILABLE),
        Ok(Classification::Uncertain(
            UncertaintyReason::StorageUnavailable
        ))
    ));
}
