//! Reuse prepared normalized Lie coefficients at a lower polynomial order.
use super::*;

/// Invalid order restriction or original structural-resource diagnostic.
#[derive(Clone, Debug)]
pub enum FlowTaylorOrderError {
    /// Restriction cannot generate coefficients beyond the supplied program.
    UnpreparedOrder {
        /// Requested polynomial order, excluding its mandatory remainder stage.
        requested: usize,
        /// Highest polynomial order admitted by the supplied program.
        prepared: usize,
    },
    /// Original graph-entry, cumulative-work, storage or cancellation failure.
    Resource(
        /// Cause from checked sizing, work charging, stage storage or a cancellation poll.
        ExpressionError,
    ),
}
impl fmt::Display for FlowTaylorOrderError {
    /// Print the restriction context and the variant with its order or resource details.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "trajectory Taylor order restriction: {self:?}")
    }
}
impl std::error::Error for FlowTaylorOrderError {
    /// Expose the underlying expression error for resource failures.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Resource(error) => Some(error),
            Self::UnpreparedOrder { .. } => None,
        }
    }
}
impl From<ExpressionError> for FlowTaylorOrderError {
    /// Preserve the expression diagnostic as the source of a restriction failure.
    fn from(error: ExpressionError) -> Self {
        Self::Resource(error)
    }
}
impl<const N: usize> FlowTaylorProgram<N> {
    /// Reuse this program at any prepared polynomial order, including zero.
    ///
    /// The result retains stages `1..=order+1`; the last is the complete original
    /// normalized Lie coefficient used for the remainder. Original source guards,
    /// time/state bindings and coefficient associations are preserved. Use
    /// [`Self::certify_step`] to certify a step on a particular domain.
    /// No coefficient is differentiated or evaluated during restriction.
    ///
    /// Equal order shares the entire stage slice. Lower orders copy `order + 1`
    /// stage records, including their output indices and any derivative program
    /// wrappers. The underlying expression graphs and derivative request slices
    /// remain shared. A lower order checks the
    /// combined number of stages and output indices against the entry limit.
    /// For dimension N, equal-order reuse charges one graph work unit. A lower
    /// order charges `1 + (N + 9) * (order + 1)`. No scalar work units are spent.
    /// Cancellation is polled before comparing orders and before returning a
    /// constructed program. A failed attempt can
    /// spend work while leaving the source program available for retry.
    /// Shared input graphs, scalar payloads and total heap bytes have separate costs.
    /// To reproduce the restriction, replay the field definition, prepared
    /// order, coefficient method and requested order. The choice of coefficient
    /// method affects subsequent step enclosures.
    pub fn restrict_order(
        &self,
        order: usize,
        budget: &mut EnclosureBudget,
    ) -> Result<Self, FlowTaylorOrderError> {
        budget.graph.charge(0)?;
        if order > self.order {
            return Err(FlowTaylorOrderError::UnpreparedOrder {
                requested: order,
                prepared: self.order,
            });
        }
        budget.graph.charge(1)?;
        if order == self.order {
            let result = self.clone();
            budget.graph.charge(0)?;
            return Ok(result);
        }
        let count = order.checked_add(1).ok_or(ExpressionError::SizeExhausted)?;
        let outputs = count.checked_mul(N).ok_or(ExpressionError::SizeExhausted)?;
        budget.graph.check_entries(&[count, outputs])?;
        let copy_work = N.checked_add(8).ok_or(ExpressionError::SizeExhausted)?;
        for _ in 0..count {
            budget.graph.charge(copy_work)?;
        }
        budget.graph.charge(count)?;
        let result = Self {
            field: self.field.clone(),
            order,
            stages: Shared::try_from_header_and_iter((), self.stages[..count].iter().cloned())
                .map_err(|_| ExpressionError::StorageUnavailable)?
                .into(),
            coefficients: self.coefficients,
        };
        budget.graph.charge(0)?;
        Ok(result)
    }
}
