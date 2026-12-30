//! Check field and value definitions against previously admitted records before resolving outputs.

use super::super::{
    FieldData, STORAGE_UNAVAILABLE, SelectedPolynomialField, array_row, copy_row, require_native,
    reserved_row, unavailable,
};
use super::*;
use crate::classification::{Classification, UncertaintyReason};
use crate::radical_expression::ExactPolynomialRing;
use crate::recursive_quadratic_field::{RecursiveQuadraticField, RecursiveQuadraticValue};
use crate::represented_root::copy_represented_root;
use crate::tensor_resultant::unit_extents;
use crate::{
    AlgebraicField, AlgebraicFieldError, AlgebraicRootRepresentation,
    AlgebraicRootValidationReport, AlgebraicRootValidationStatus, IsolatedRootInterval,
    SelectedAlgebraContext,
};
use hyperreal::RealSign;

/// Replay failure retaining the selected algebra context’s error type.
type Error<E> = SelectedPolynomialReplayError<E>;
/// Internal outcome of reading a reference or validating a single record.
type Result<T, E> = std::result::Result<T, Error<E>>;

/// Preserve an undecided reason until the public replay boundary restores its classification.
fn exact<T, E>(result: Classification<T>) -> Result<T, E> {
    match result {
        Classification::Decided(value) => Ok(value),
        Classification::Uncertain(reason) => Err(SelectedPolynomialError::Uncertain(reason).into()),
    }
}

/// Charge one shared algebraic promotion before admitting a native field.
fn promotion<E>() -> Result<(), E> {
    crate::work_budget::consume(crate::work_budget::WorkKind::AlgebraicPromotion, 1)
        .map_err(|_| SelectedPolynomialError::Uncertain(UncertaintyReason::BudgetExhausted).into())
}

/// Require a decided sign under the caller’s strict replay pass.
fn native_sign<C: SelectedAlgebraContext>(
    value: &RecursiveQuadraticValue,
    policy: &C,
) -> Result<RealSign, C::Error> {
    exact(
        value
            .sign(policy)
            .map_err(SelectedPolynomialError::Context)?,
    )
}

/// A reconstructed record available to later dependencies after its checks succeed.
enum Admitted {
    /// A base or extension in the recursive quadratic tower.
    NativeField(
        /// Native field supplying the radical basis.
        RecursiveQuadraticField,
    ),
    /// A value represented in a recursive quadratic field.
    NativeValue(
        /// Native coefficient expression and its field.
        RecursiveQuadraticValue,
    ),
    /// A selected polynomial field or a common-field construction.
    Field(
        /// Owned handle to its defining field.
        SelectedPolynomialField,
    ),
    /// A selected scalar with native or polynomial quotient coordinates.
    Value(
        /// Owned handle to the scalar and its field.
        SelectedPolynomialValue,
    ),
}

/// Resolves typed references exclusively against the validated graph prefix.
struct Reader<'a>(
    /// Prior records in the input graph’s order.
    &'a [Admitted],
);

impl Reader<'_> {
    /// Identify the offending index and the record or output list that requested it.
    fn invalid<E>(&self, reference: usize) -> Error<E> {
        Error::InvalidReference {
            node: self.0.len(),
            reference,
        }
    }

    /// Resolve an earlier recursive quadratic field record.
    fn native_field<E>(&self, reference: usize) -> Result<RecursiveQuadraticField, E> {
        match self.0.get(reference) {
            Some(Admitted::NativeField(value)) => Ok(value.clone()),
            _ => Err(self.invalid(reference)),
        }
    }

    /// Resolve an earlier recursive quadratic coefficient value.
    fn native_value<E>(&self, reference: usize) -> Result<RecursiveQuadraticValue, E> {
        match self.0.get(reference) {
            Some(Admitted::NativeValue(value)) => Ok(value.clone()),
            _ => Err(self.invalid(reference)),
        }
    }

    /// Resolve an earlier selected field, including a reconstructed join.
    fn field<E>(&self, reference: usize) -> Result<SelectedPolynomialField, E> {
        match self.0.get(reference) {
            Some(Admitted::Field(value)) => Ok(value.clone()),
            _ => Err(self.invalid(reference)),
        }
    }

    /// Resolve an earlier selected scalar with its original field authority.
    fn value<E>(&self, reference: usize) -> Result<SelectedPolynomialValue, E> {
        match self.0.get(reference) {
            Some(Admitted::Value(value)) => Ok(value.clone()),
            _ => Err(self.invalid(reference)),
        }
    }

    /// Resolve all selected values in reference order, preserving repeated indices.
    fn values<E>(&self, references: &[usize]) -> Result<Vec<SelectedPolynomialValue>, E> {
        let mut values = reserved_row(references.len()).map_err(|_| STORAGE_UNAVAILABLE)?;
        for id in references {
            values.push(self.value(*id)?);
        }
        Ok(values)
    }

    /// Attribute a failed coordinate compatibility check to the record under construction.
    fn coordinates<E>(&self, valid: bool) -> Result<(), E> {
        if valid {
            Ok(())
        } else {
            Err(Error::InvalidCoordinates { node: self.0.len() })
        }
    }

    /// Rebuild one field or value using validated dependencies, checking original selections, signs and coordinate ownership.
    fn admit<C: SelectedAlgebraContext>(
        &self,
        definition: &SelectedPolynomialDefinitionNode,
        policy: &C,
    ) -> Result<Admitted, C::Error> {
        use SelectedPolynomialDefinitionNode as Node;
        let node = self.0.len();
        Ok(match definition {
            Node::NativeBase {
                sources,
                first_speed_squared,
                second_speed_squared,
            } => {
                self.coordinates(
                    [first_speed_squared, second_speed_squared]
                        .iter()
                        .all(|p| p.dimensions().len() == sources.len()),
                )?;
                promotion()?;
                let mut admitted = reserved_row(sources.len()).map_err(|_| STORAGE_UNAVAILABLE)?;
                for (source, definition) in sources.iter().enumerate() {
                    let root = AlgebraicRootRepresentation {
                        constraint_index: definition.constraint_index,
                        symbol: definition.symbol,
                        interval_index: definition.interval_index,
                        polynomial_coefficients: copy_row(&definition.polynomial)
                            .map_err(|_| STORAGE_UNAVAILABLE)?,
                        interval: IsolatedRootInterval {
                            lower: definition.lower.clone(),
                            upper: definition.upper.clone(),
                            exact_root: definition.exact_root.clone(),
                            distinct_root_count: 1,
                        },
                        // This provisional payload is never published without
                        // full strict selection replay below. A count of one or
                        // this flag alone is not a uniqueness proof.
                        validation: AlgebraicRootValidationReport {
                            status: AlgebraicRootValidationStatus::Valid,
                            message: None,
                        },
                    };
                    if let Err(error) = AlgebraicField::new(&root) {
                        let reason = match error {
                            AlgebraicFieldError::StorageUnavailable => {
                                UncertaintyReason::StorageUnavailable
                            }
                            AlgebraicFieldError::BudgetExhausted => {
                                UncertaintyReason::BudgetExhausted
                            }
                            AlgebraicFieldError::Undecided => UncertaintyReason::Predicate,
                            AlgebraicFieldError::InvalidEvidence
                            | AlgebraicFieldError::DivisionByZero => {
                                return Err(Error::InvalidNativeRoot { node, source });
                            }
                        };
                        return Err(SelectedPolynomialError::Uncertain(reason).into());
                    }
                    admitted.push(root);
                }
                // Prove native speed squares in an already valid unit-radical
                // base, before constructing any field with the supplied squares.
                let one = unavailable(DenseTensorPolynomial::try_new(
                    unit_extents(admitted.len()).ok_or(STORAGE_UNAVAILABLE)?,
                    array_row([Real::one()]).map_err(|_| STORAGE_UNAVAILABLE)?,
                ))?;
                let mut validation_sources =
                    reserved_row(admitted.len()).map_err(|_| STORAGE_UNAVAILABLE)?;
                for root in &admitted {
                    validation_sources
                        .push(copy_represented_root(root).map_err(|_| STORAGE_UNAVAILABLE)?);
                }
                let RecursiveQuadraticField::Base(validation) =
                    require_native(RecursiveQuadraticField::base(
                        validation_sources,
                        one.checked_copy().ok_or(STORAGE_UNAVAILABLE)?,
                        one,
                    ))?
                else {
                    unreachable!()
                };
                for square in [first_speed_squared, second_speed_squared] {
                    let expression = TwoSquareRootExpression::from_rational(
                        square.checked_copy().ok_or(STORAGE_UNAVAILABLE)?,
                    )
                    .map_err(SelectedPolynomialError::Uncertain)?;
                    let value = RecursiveQuadraticValue::from_base(validation.clone(), expression)
                        .map_err(SelectedPolynomialError::Uncertain)?;
                    if native_sign(&value, policy)? == RealSign::Negative {
                        return Err(Error::InvalidRadicand { node });
                    }
                }
                Admitted::NativeField(require_native(RecursiveQuadraticField::base(
                    admitted,
                    first_speed_squared
                        .checked_copy()
                        .ok_or(STORAGE_UNAVAILABLE)?,
                    second_speed_squared
                        .checked_copy()
                        .ok_or(STORAGE_UNAVAILABLE)?,
                ))?)
            }
            Node::NativeExtension { parent, radicand } => {
                let parent = self.native_field(*parent)?;
                let radicand = self.native_value(*radicand)?;
                self.coordinates(parent.same_field(&radicand.field()))?;
                promotion()?;
                if native_sign(&radicand, policy)? != RealSign::Positive {
                    return Err(Error::InvalidRadicand { node });
                }
                Admitted::NativeField(
                    parent
                        .extension(radicand)
                        .map_err(SelectedPolynomialError::Uncertain)?,
                )
            }
            Node::NativeBaseValue { field, expression } => {
                let RecursiveQuadraticField::Base(field) = self.native_field(*field)? else {
                    return Err(Error::InvalidCoordinates { node });
                };
                self.coordinates(
                    [
                        &expression.rational,
                        &expression.first,
                        &expression.second,
                        &expression.product,
                    ]
                    .iter()
                    .all(|p| p.dimensions().len() == field.sources().len()),
                )?;
                Admitted::NativeValue(
                    RecursiveQuadraticValue::from_base(
                        field,
                        expression.checked_copy().ok_or(STORAGE_UNAVAILABLE)?,
                    )
                    .map_err(SelectedPolynomialError::Uncertain)?,
                )
            }
            Node::NativeExtensionValue {
                field,
                retained,
                radical,
            } => {
                let RecursiveQuadraticField::Extension(field) = self.native_field(*field)? else {
                    return Err(Error::InvalidCoordinates { node });
                };
                let retained = self.native_value(*retained)?;
                let radical = self.native_value(*radical)?;
                self.coordinates(
                    field.parent().same_field(&retained.field())
                        && field.parent().same_field(&radical.field()),
                )?;
                Admitted::NativeValue(
                    RecursiveQuadraticValue::from_extension(field, retained, radical)
                        .map_err(SelectedPolynomialError::Uncertain)?,
                )
            }
            Node::NativeField { native } => Admitted::Field(
                SelectedPolynomialField::from_recursive(self.native_field(*native)?)?,
            ),
            Node::PolynomialField {
                parent,
                coefficients,
                lower,
                upper,
            } => {
                let parent = self.field(*parent)?;
                Admitted::Field(parent.select_strict(
                    self.values(coefficients)?,
                    lower.clone(),
                    upper.clone(),
                    policy,
                )?)
            }
            Node::JoinedField { first, second } => {
                let first = self.field(*first)?;
                let second = self.field(*second)?;
                let joined = exact(first.joined_with(&second, policy)?)?;
                Admitted::Field(joined.field().clone())
            }
            Node::NativeValue {
                field,
                numerator,
                denominator,
            } => {
                let field = self.field(*field)?;
                let FieldData::Recursive(native) = field.0.as_ref() else {
                    return Err(Error::InvalidCoordinates { node });
                };
                let numerator = self.native_value(*numerator)?;
                let denominator = self.native_value(*denominator)?;
                self.coordinates(
                    native.same_field(&numerator.field())
                        && native.same_field(&denominator.field()),
                )?;
                // Validate the original denominator before retaining its
                // ratio. Multiplying by a reconstructed reciprocal loses
                // the graph's shared coordinate nodes even for positive one.
                let (numerator, denominator) = match native_sign(&denominator, policy)? {
                    RealSign::Zero => return Err(SelectedPolynomialError::ZeroDenominator.into()),
                    RealSign::Positive => (numerator, denominator),
                    RealSign::Negative => (
                        numerator
                            .scale(&Real::from(-1))
                            .map_err(SelectedPolynomialError::Uncertain)?,
                        denominator
                            .scale(&Real::from(-1))
                            .map_err(SelectedPolynomialError::Uncertain)?,
                    ),
                };
                Admitted::Value(field.recursive_value(numerator, denominator)?)
            }
            Node::PolynomialValue {
                field,
                numerator,
                denominator,
            } => {
                let field = self.field(*field)?;
                let Some(parent) = field.parent() else {
                    return Err(Error::InvalidCoordinates { node });
                };
                let numerator = self.values(numerator)?;
                let denominator = self.values(denominator)?;
                self.coordinates(
                    numerator
                        .iter()
                        .chain(&denominator)
                        .all(|v| parent.shares_authority(v.field())),
                )?;
                let guard = field.extension_value(
                    copy_row(&denominator).map_err(|_| STORAGE_UNAVAILABLE)?,
                    array_row([parent.constant(Real::one())?]).map_err(|_| STORAGE_UNAVAILABLE)?,
                )?;
                let (mut numerator, mut denominator) = (numerator, denominator);
                match guard.sign_strict(policy)? {
                    RealSign::Zero => return Err(SelectedPolynomialError::ZeroDenominator.into()),
                    RealSign::Positive => {}
                    RealSign::Negative => {
                        for coefficient in numerator.iter_mut().chain(&mut denominator) {
                            *coefficient = coefficient.scale(&Real::from(-1))?;
                        }
                    }
                }
                Admitted::Value(field.extension_value(numerator, denominator)?)
            }
        })
    }
}

impl SelectedPolynomialDefinition {
    /// Re-establishes every selection and denominator, including unused records.
    /// No root is exposed until all records and root references pass.
    /// A refused record table, native equation or tensor copy, selected
    /// coefficient row, shared field or value owner, or output list gives
    /// [`UncertaintyReason::StorageUnavailable`].
    /// The original definition remains available for a fresh attempt.
    ///
    /// The caller's record limit is separate from the shared promotion counter:
    /// each native base/extension admission uses one promotion, and polynomial
    /// selection uses its existing promotion charge. Neither bounds internal
    /// arithmetic work, coefficient size, memory, elapsed time or cancellation.
    /// Strict passes forbid approximate terminals even in an approximate context.
    pub fn replay<C: SelectedAlgebraContext>(
        &self,
        node_limit: usize,
        policy: &C,
    ) -> Result<Classification<Vec<SelectedPolynomialValue>>, C::Error> {
        if self.nodes.len() > node_limit {
            return Err(Error::NodeLimit(SelectedPolynomialNodeLimit {
                limit: node_limit,
            }));
        }
        let result = policy.strict_predicate_pass(|| {
            let mut admitted = reserved_row(self.nodes.len()).map_err(|_| STORAGE_UNAVAILABLE)?;
            for node in &self.nodes {
                let value = Reader(&admitted).admit(node, policy)?;
                admitted.push(value);
            }
            Reader(&admitted).values(&self.roots)
        });
        if crate::work_budget::exhaustion().is_some() {
            return Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
        }
        match result {
            Ok(values) => Ok(Classification::Decided(values)),
            Err(Error::Field(SelectedPolynomialError::Uncertain(reason))) => {
                Ok(Classification::Uncertain(reason))
            }
            Err(error) => Err(error),
        }
    }
}
