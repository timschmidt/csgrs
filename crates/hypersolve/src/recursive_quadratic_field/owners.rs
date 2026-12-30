//! Checked construction of immutable recursive fields and values.
//! A field handle carries its own selections and refinement state.
//! A value keeps its coordinates and scalar witness under one owner.

use super::*;

/// Reserve a single shared node. Observe cancellation again after
/// allocation so that an interrupted construction releases the node
/// and its child handles before the caller can cache or return it.
pub(super) fn share<T>(data: T) -> Result<Arc<T>, UncertaintyReason> {
    check_arithmetic_work()?;
    let owner = Arc::try_new(data).map_err(|_| UncertaintyReason::StorageUnavailable)?;
    check_arithmetic_work()?;
    Ok(owner)
}

impl RecursiveQuadraticField {
    /// Build the two-radical base of an upstream-isolated root tuple.
    /// Each squared speed needs one axis per source, in source order.
    /// The caller supplies nonnegative squared speeds and establishes
    /// isolation for interval-only selections. This constructor checks local
    /// evidence and returns `Decided(None)` on a rank or evidence mismatch.
    ///
    /// Reuse an explicit point or seek a proved compact scalar witness for
    /// each remaining source. An absent witness leaves the original root and
    /// its isolator authoritative. A refused base owner, witness table or
    /// compact equation copy returns [`UncertaintyReason::StorageUnavailable`].
    /// An unresolved
    /// source equation gives [`UncertaintyReason::Predicate`]. A stopped work
    /// scope gives [`UncertaintyReason::BudgetExhausted`]. No partial field
    /// escapes. Scalar arithmetic can allocate separately.
    pub fn base(
        sources: Vec<AlgebraicRootRepresentation>,
        first_speed_squared: DenseTensorPolynomial,
        second_speed_squared: DenseTensorPolynomial,
    ) -> Classification<Option<Self>> {
        use crate::classification::coefficient_storage;
        use crate::integer_interpolation::reserved_row;
        if crate::work_budget::exhaustion().is_some() {
            return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
        }
        let rank = sources.len();
        let replay = if first_speed_squared.dimensions().len() == rank
            && second_speed_squared.dimensions().len() == rank
        {
            replay_tensor_sources(&sources)
        } else {
            Err(UncertaintyReason::Unsupported)
        };
        if crate::work_budget::exhaustion().is_some() {
            return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
        }
        match replay {
            Ok(()) => {}
            Err(UncertaintyReason::Unsupported) => return Classification::Decided(None),
            Err(reason) => return Classification::Uncertain(reason),
        }
        let mut source_real_witnesses = decided!(coefficient_storage(reserved_row(rank)));
        for source in &sources {
            if crate::work_budget::exhaustion().is_some() {
                return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
            }
            let witness = if let Some(point) = source.exact_point_witness() {
                Some(point.clone())
            } else {
                decided!(coefficient_storage(
                    crate::algebraic_tensor_image::selected_root_compaction(source).transpose()
                ))
                .and_then(|root| root.exact_point_witness().cloned())
            };
            source_real_witnesses.push(witness);
        }
        if crate::work_budget::exhaustion().is_some() {
            return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
        }
        Classification::from(
            share(RecursiveQuadraticBaseField {
                sources,
                source_real_witnesses,
                source_refinement: OnceLock::new(),
                first_speed_squared,
                second_speed_squared,
            })
            .map(|base| Some(Self::Base(base))),
        )
    }

    /// Adjoin the positive root of a caller-proved positive radicand.
    /// Only a value of this exact field can define the next generator.
    /// A foreign field gives `Unsupported`. A refused owner or stopped
    /// work returns the corresponding uncertainty without extending the tower.
    pub fn extension(&self, radicand: RecursiveQuadraticValue) -> Result<Self, UncertaintyReason> {
        check_arithmetic_work()?;
        if !self.same_field(&radicand.field()) {
            return Err(UncertaintyReason::Unsupported);
        }
        share(RecursiveQuadraticExtension {
            parent: self.clone(),
            radicand,
        })
        .map(Self::Extension)
    }

    /// Embed the scalar with zero radical coefficients at every level.
    /// A stored rational zero shares one parent value between the two
    /// coefficients at each extension. Other scalars keep a separate
    /// zero radical coefficient. Refused rows and owners give
    /// `StorageUnavailable`. Interrupted work gives `BudgetExhausted`.
    pub fn constant(&self, value: Real) -> Result<RecursiveQuadraticValue, UncertaintyReason> {
        check_arithmetic_work()?;
        match self {
            Self::Base(field) => {
                let polynomial = constant_coefficient(field.sources.len(), value)
                    .ok_or(UncertaintyReason::StorageUnavailable)?;
                // A constant has no selected-axis factor to reduce. Sending
                // every zero coefficient introduced by a tower lift through
                // dense tuple reduction can dominate an otherwise linear
                // recursive predicate without changing its normal form.
                Ok(RecursiveQuadraticValue {
                    data: share(RecursiveQuadraticValueData::Base {
                        field: field.clone(),
                        expression: TwoSquareRootExpression::from_rational(polynomial)?,
                        real_witness: std::sync::OnceLock::new(),
                    })?,
                })
            }
            Self::Extension(field) => {
                let is_zero = value
                    .exact_rational_ref()
                    .is_some_and(|value| value.is_zero());
                let retained = field.parent.constant(value)?;
                let radical = if is_zero {
                    retained.clone()
                } else {
                    field.parent.constant(Real::zero())?
                };
                RecursiveQuadraticValue::from_extension(field.clone(), retained, radical)
            }
        }
    }

    /// Forms a retained term plus a multiple of the extension generator. Both
    /// coefficients must belong to its immediate parent. A base or mismatched
    /// coefficient gives `Unsupported`. Refused storage and stopped work propagate.
    pub fn element(
        &self,
        retained: RecursiveQuadraticValue,
        radical: RecursiveQuadraticValue,
    ) -> Result<RecursiveQuadraticValue, UncertaintyReason> {
        check_arithmetic_work()?;
        let Self::Extension(field) = self else {
            return Err(UncertaintyReason::Unsupported);
        };
        RecursiveQuadraticValue::from_extension(field.clone(), retained, radical)
    }
}

impl RecursiveQuadraticValue {
    /// Embed four owned coefficient tensors in this selected base, reusing
    /// rows already reduced on every axis. Check all ranks before computing
    /// the first remainder. Incompatible ranks give [`UncertaintyReason::Unsupported`].
    /// A failed reduction preserves its original cause. A refused owner or
    /// row gives `StorageUnavailable`. Work interruption gives `BudgetExhausted`.
    pub fn from_base(
        field: Arc<RecursiveQuadraticBaseField>,
        expression: TwoSquareRootExpression<DenseTensorPolynomial>,
    ) -> Result<Self, UncertaintyReason> {
        check_arithmetic_work()?;
        let rank = field.sources.len();
        if ![
            &expression.rational,
            &expression.first,
            &expression.second,
            &expression.product,
        ]
        .iter()
        .all(|polynomial| polynomial.dimensions().len() == rank)
        {
            return Err(UncertaintyReason::Unsupported);
        }
        let expression = expression.reduced_at_source_tuple(&field.sources)?;
        Ok(Self {
            data: share(RecursiveQuadraticValueData::Base {
                field,
                expression,
                real_witness: std::sync::OnceLock::new(),
            })?,
        })
    }

    /// Represent a + b√r at the supplied generator. Both coefficients
    /// must belong to its immediate parent. A mismatch gives `Unsupported`.
    /// Refused shared storage or interrupted work leaves the generator
    /// unchanged and publishes no value.
    pub fn from_extension(
        field: Arc<RecursiveQuadraticExtension>,
        retained: Self,
        radical: Self,
    ) -> Result<Self, UncertaintyReason> {
        check_arithmetic_work()?;
        if !field.parent.same_field(&retained.field()) || !field.parent.same_field(&radical.field())
        {
            return Err(UncertaintyReason::Unsupported);
        }
        Ok(Self {
            data: share(RecursiveQuadraticValueData::Extension {
                field,
                retained,
                radical,
                real_witness: OnceLock::new(),
            })?,
        })
    }
}
