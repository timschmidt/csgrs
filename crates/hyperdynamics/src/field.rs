//! Owned dyadic fields. Scalar refinement and payload costs retain the
//! Hypersolve accounting exclusions; these are not yet whole-work-bounded ODEs.

/// Exact rational physical time through a source-bound affine clock.
pub mod clock;
/// Bounded native proposals and certified finite-horizon composition.
pub mod evolution;
/// Source-bound Picard self-map and contraction verification for dyadic steps.
pub mod picard;
#[cfg(any(feature = "flow-sensitivity", feature = "taylor-flow"))]
use std::sync::Arc;
use std::{collections::HashSet, fmt};
use triomphe::Arc as Shared;

use hyperinterval::{DyadicBudget, DyadicInterval, IntervalError};
use hyperlattice_interval::{BoxN, IntervalLatticeError, IntervalMatrix, IntervalVector};
use hypersolve::{
    SymbolId,
    expression_program::{
        ExpressionBudget, ExpressionDefinition, ExpressionError, ExpressionProgram, JacobianProgram,
    },
    work_budget::CancellationToken,
};

/// Reserve a field-owned table before inserting entries. Scalar payloads
/// and any work inside their constructors have separate limits.
#[inline]
fn field_row<T>(count: usize) -> Result<Vec<T>, ExpressionError> {
    let mut row = Vec::new();
    row.try_reserve_exact(count)?;
    Ok(row)
}

/// Retain a completed field or chart without an infallible owner allocation.
#[inline]
fn share<T>(value: T) -> Result<Shared<T>, ExpressionError> {
    Shared::try_new(value).map_err(|_| ExpressionError::StorageUnavailable)
}

/// Explicit precision and resource configuration, shared by nested field calls.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct EnclosurePolicy {
    /// Requested dyadic grid exponent, not a final-width guarantee.
    pub precision: i32,
    /// Maximum aggregate structural entries in one checked stage.
    pub graph_entries: usize,
    /// Cumulative structural work, including adapter bookkeeping.
    pub graph_work: usize,
    /// Maximum native scalar bit reservation per arithmetic stage.
    pub scalar_bits: u64,
    /// Cumulative native dyadic arithmetic work.
    pub scalar_work: u64,
}
impl Default for EnclosurePolicy {
    /// Use a dyadic grid exponent of −64 with the standard graph and scalar work limits.
    fn default() -> Self {
        Self {
            precision: -64,
            graph_entries: 1_000_000,
            graph_work: 100_000_000,
            scalar_bits: 16_384,
            scalar_work: 1_000_000_000_000,
        }
    }
}

/// Mutable work remaining under one explicit enclosure policy.
///
/// Cloning copies the remaining counters. A configured cancellation token
/// continues to refer to the same cancellation signal in both copies.
///
/// Pass the same budget through construction and subsequent/nested calls to
/// aggregate work. Source ingestion/serde, scalar payload cloning and Hyperreal
/// constant refinement are outside total-work accounting. Heap bytes are not
/// bounded. Cancellation cannot interrupt one native scalar/refinement stage.
#[derive(Clone, Debug)]
pub struct EnclosureBudget {
    /// Configuration used to initialize both counters and select the evaluation grid.
    policy: EnclosurePolicy,
    /// Structural work remaining and the cooperative graph cancellation token.
    graph: ExpressionBudget,
    /// Native dyadic work remaining across input preparation and evaluation.
    arithmetic: DyadicBudget,
}
impl EnclosureBudget {
    /// Start fresh counters; constructing another budget explicitly starts a retry.
    pub fn new(policy: EnclosurePolicy) -> Self {
        Self {
            graph: ExpressionBudget::new(policy.graph_entries, policy.graph_work),
            arithmetic: DyadicBudget::new(policy.scalar_bits, policy.scalar_work),
            policy,
        }
    }
    /// The immutable configuration governing these counters.
    pub fn policy(&self) -> EnclosurePolicy {
        self.policy
    }
    /// Remaining structural work units.
    pub fn remaining_graph_work(&self) -> usize {
        self.graph.remaining_work()
    }
    /// Remaining native scalar arithmetic units.
    pub fn remaining_scalar_work(&self) -> u64 {
        self.arithmetic.remaining_work()
    }
    /// Reserve one more record after its caller has checked entry and work
    /// limits. Observe cancellation during growth before publishing a record
    /// or invoking a search whose evidence needs that slot.
    fn reserve_record<T>(&mut self, records: &mut Vec<T>) -> Result<(), ExpressionError> {
        records.try_reserve(1)?;
        self.graph.charge(0)
    }
    /// Set or remove cooperative cancellation for subsequent charged stages.
    pub fn set_cancellation(&mut self, token: Option<CancellationToken>) {
        self.graph.cancellation = token;
    }
}

/// Replay data, not a certificate. Load with `ExpressionField::from_definition`.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct FieldDefinition {
    /// Full exact source with ordered bindings and outputs.
    pub source: ExpressionDefinition,
    /// Source variable denoting time.
    pub time: SymbolId,
    /// State variables in coordinate order; time must not occur here.
    pub state: Vec<SymbolId>,
}

/// Structural replay identity retained alongside a validated field executable.
#[derive(Debug)]
struct IdentityData {
    /// Validated source executable whose exact definition identifies this field.
    source: ExpressionProgram,
    /// Variable interpreted as physical or normalized time in this field.
    time: SymbolId,
    /// Variables in the order of the field outputs and state coordinates.
    state: Vec<SymbolId>,
}

/// Shared immutable structural identity, including time/state interpretation.
///
/// Equality is structural, not equality of functions. Serialization emits only
/// `FieldDefinition`; validation and derivative regeneration are required on load.
#[derive(Clone, Debug)]
pub struct FieldIdentity(
    /// Shared definition and binding interpretation used for structural comparison.
    Shared<IdentityData>,
);
impl FieldIdentity {
    /// Exact source definition.
    pub fn source(&self) -> &ExpressionDefinition {
        self.0.source.definition()
    }
    /// Time variable.
    pub fn time(&self) -> SymbolId {
        self.0.time
    }
    /// State variables in coordinate order.
    pub fn state(&self) -> &[SymbolId] {
        &self.0.state
    }
}
impl PartialEq for FieldIdentity {
    /// Compare the ordered state symbols, time symbol and exact source definition.
    fn eq(&self, other: &Self) -> bool {
        self.time() == other.time()
            && self.state() == other.state()
            && self.source() == other.source()
    }
}
#[cfg(feature = "serde")]
impl serde::Serialize for FieldIdentity {
    /// Emit a replayable field definition by borrowing the validated source data.
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        /// Borrow the exact wire fields of [`FieldDefinition`] without cloning the source DAG.
        #[derive(serde::Serialize)]
        struct DefinitionRef<'a> {
            /// Exact source graph, bindings and outputs.
            source: &'a ExpressionDefinition,
            /// Source symbol used as time.
            time: SymbolId,
            /// Source symbols in state-coordinate order.
            state: &'a [SymbolId],
        }
        DefinitionRef {
            source: self.source(),
            time: self.time(),
            state: self.state(),
        }
        .serialize(serializer)
    }
}

/// Shape, binding, expression or native enclosure failure, retaining its source.
#[derive(Clone, Debug)]
pub enum FieldError {
    /// The replay state list has a different length from the field dimension.
    StateCount {
        /// Required count.
        expected: usize,
        /// Supplied count.
        actual: usize,
    },
    /// Expected `N` field outputs or `N + N²` entries in the combined
    /// source and Jacobian evaluation.
    OutputCount {
        /// Required count.
        expected: usize,
        /// Supplied count.
        actual: usize,
    },
    /// The source must bind exactly one time and N state variables.
    BindingCount {
        /// Required count.
        expected: usize,
        /// Supplied count.
        actual: usize,
    },
    /// Two state coordinates name the same variable.
    DuplicateState(
        /// Symbol repeated in the state list.
        SymbolId,
    ),
    /// Time also occurs in the state coordinate list.
    TimeIsState(
        /// Time symbol supplied as a state coordinate.
        SymbolId,
    ),
    /// A source binding is not the declared time or any declared state variable.
    UnexpectedBinding(
        /// Undeclared source variable.
        SymbolId,
    ),
    /// Validation, graph resource, derivative or expression-image failure.
    Expression(
        /// Original graph or expression diagnostic.
        ExpressionError,
    ),
    /// Native scalar failure while preparing field inputs.
    Scalar(
        /// Original scalar arithmetic diagnostic.
        IntervalError,
    ),
    /// Native Cartesian carrier failure.
    Lattice(
        /// Original Cartesian enclosure diagnostic.
        IntervalLatticeError,
    ),
}
impl fmt::Display for FieldError {
    /// Format the field enclosure context and typed diagnostic.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "field enclosure: {self:?}")
    }
}
impl std::error::Error for FieldError {
    /// Expose the underlying layer failure when this diagnostic wraps one.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Expression(e) => Some(e),
            Self::Scalar(e) => Some(e),
            Self::Lattice(e) => Some(e),
            _ => None,
        }
    }
}
impl From<ExpressionError> for FieldError {
    /// Preserve the originating expression failure in the error chain.
    fn from(e: ExpressionError) -> Self {
        Self::Expression(e)
    }
}
impl From<IntervalError> for FieldError {
    /// Preserve the originating dyadic arithmetic failure in the error chain.
    fn from(e: IntervalError) -> Self {
        Self::Scalar(e)
    }
}
impl From<IntervalLatticeError> for FieldError {
    /// Preserve the originating Cartesian enclosure failure in the error chain.
    fn from(e: IntervalLatticeError) -> Self {
        Self::Lattice(e)
    }
}

/// Restrict implementations to fields whose binding and derivative contracts are validated here.
mod sealed {
    /// Marker required by the public enclosure interface.
    pub trait Sealed {}
}
/// A field with an owned validated definition, rather than an unchecked closure.
///
/// This initial sealed interface uses dyadic boxes. Images retain full-domain
/// checks. Jacobian success is a source-bound formula enclosure, not a general
/// continuity/existence/uniqueness certificate. Dependency overestimation and
/// removable chain-rule singularities can prevent a Jacobian proof even when
/// the field's value image succeeds.
pub trait EnclosedVectorField<const N: usize>: sealed::Sealed {
    /// Shared complete source/time/state identity.
    fn identity(&self) -> FieldIdentity;
    /// Enclose values on the Cartesian time/state product.
    fn image(
        &self,
        time: &DyadicInterval,
        state: &BoxN<DyadicInterval, N>,
        budget: &mut EnclosureBudget,
    ) -> Result<IntervalVector<DyadicInterval, N>, FieldError>;
    /// Enclose state partials as a row-major native interval matrix.
    fn jacobian(
        &self,
        time: &DyadicInterval,
        state: &BoxN<DyadicInterval, N>,
        budget: &mut EnclosureBudget,
    ) -> Result<IntervalMatrix<DyadicInterval, N, N>, FieldError>;
}

/// Interpretation of one slot in the validated source binding list.
#[derive(Clone, Copy, Debug)]
enum Input {
    /// Read the supplied time interval.
    Time,
    /// Read the indicated zero-based lane of the state product.
    State(
        /// Index in the validated coordinate order.
        usize,
    ),
}
/// Source, derivative and argument mapping prepared together at field admission.
#[derive(Debug)]
struct FieldData {
    /// Original definition and ordered coordinate interpretation shared by reports.
    identity: FieldIdentity,
    /// Validated source and derivative graph with a partial-output index per matrix entry.
    jacobian: JacobianProgram,
    /// Slot-to-coordinate map in source variable order, shared by derived programs.
    inputs: Vec<Input>,
}

/// A validated Hypersolve expression field with exactly N outputs and state lanes.
///
/// The source may bind variables in any order. Clones share immutable source,
/// derivative and binding-map storage. No executable field is deserialized.
#[derive(Clone, Debug)]
pub struct ExpressionField<const N: usize> {
    /// Share the executable and its binding map across clones and prepared operations.
    data: Shared<FieldData>,
}
impl<const N: usize> ExpressionField<N> {
    /// Validate shape, all source references and bindings, then regenerate partials.
    /// Rows, copied names and shared field owners report storage refusal
    /// through [`FieldError::Expression`] with [`ExpressionError::StorageUnavailable`].
    /// Construction consumes the definition even on failure. Retain replay
    /// data for retry. Scalar payloads and local boxed derivative rules
    /// retain their separate allocation behavior.
    pub fn from_definition(
        definition: FieldDefinition,
        budget: &mut EnclosureBudget,
    ) -> Result<Self, FieldError> {
        budget.graph.charge(0)?;
        let inputs = N.checked_add(1).ok_or(ExpressionError::SizeExhausted)?;
        if definition.state.len() != N {
            return Err(FieldError::StateCount {
                expected: N,
                actual: definition.state.len(),
            });
        }
        if definition.source.outputs.len() != N {
            return Err(FieldError::OutputCount {
                expected: N,
                actual: definition.source.outputs.len(),
            });
        }
        if definition.source.variables.len() != inputs {
            return Err(FieldError::BindingCount {
                expected: inputs,
                actual: definition.source.variables.len(),
            });
        }
        budget.graph.check_entries(&[
            N,
            definition.source.variables.len(),
            definition.source.nodes.len(),
            definition.source.outputs.len(),
        ])?;
        // Check in input order. The hash set only answers membership queries.
        let mut seen = HashSet::new();
        for (index, id) in definition.state.iter().enumerate() {
            budget.graph.charge(1)?;
            if *id == definition.time {
                return Err(FieldError::TimeIsState(*id));
            }
            let duplicate = if N <= 4 {
                definition.state[..index].contains(id)
            } else {
                seen.try_reserve(1).map_err(ExpressionError::from)?;
                !seen.insert(*id)
            };
            if duplicate {
                return Err(FieldError::DuplicateState(*id));
            }
        }
        drop(seen);
        let source = ExpressionProgram::from_definition(definition.source, &mut budget.graph)?;
        Self::from_validated_source(source, definition.time, definition.state, budget)
    }

    /// Bind the validated source slots to time and state and regenerate the
    /// Jacobian in state order. Callers establish shape, distinct state symbols
    /// and time/state separation. An unknown variable still fails here.
    #[inline(always)]
    fn from_validated_source(
        source: ExpressionProgram,
        time: SymbolId,
        state: Vec<SymbolId>,
        budget: &mut EnclosureBudget,
    ) -> Result<Self, FieldError> {
        let inputs = source.definition().variables.len();
        // Each slot spends the full binding-scan charge before insertion.
        let mut bindings = field_row(inputs.min(budget.remaining_graph_work() / inputs))?;
        for id in &source.definition().variables {
            budget.graph.charge(inputs)?;
            bindings.push(if *id == time {
                Input::Time
            } else {
                Input::State(
                    state
                        .iter()
                        .position(|state| state == id)
                        .ok_or(FieldError::UnexpectedBinding(*id))?,
                )
            });
        }
        let jacobian = source.jacobian(&state, &mut budget.graph)?;
        budget.graph.charge(2)?;
        let identity = FieldIdentity(share(IdentityData {
            source,
            time,
            state,
        })?);
        let field = Self {
            data: share(FieldData {
                identity,
                jacobian,
                inputs: bindings,
            })?,
        };
        budget.graph.charge(0)?;
        Ok(field)
    }

    /// Copy the original coordinate interpretation for a transformed
    /// graph. The caller charges for the state list before copying.
    fn copy_state_order(&self) -> Result<Vec<SymbolId>, ExpressionError> {
        let mut order = field_row(N)?;
        order.extend_from_slice(self.data.identity.state());
        Ok(order)
    }

    /// Bind a validated clock or state substitution with unchanged
    /// input order and regenerate its own source-bound state partials.
    fn transformed(
        &self,
        program: &ExpressionProgram,
        budget: &mut EnclosureBudget,
    ) -> Result<Self, FieldError> {
        Self::from_validated_source(
            program.clone(),
            self.data.identity.time(),
            self.copy_state_order()?,
            budget,
        )
    }

    /// Each binding slot as time or a state lane, for ODE series.
    #[cfg(feature = "taylor-flow")]
    pub(crate) fn ode_bindings(
        &self,
        budget: &mut EnclosureBudget,
    ) -> Result<Vec<hypersolve::expression_program::OdeBinding>, ExpressionError> {
        use hypersolve::expression_program::OdeBinding;
        budget.graph.check_entries(&[self.data.inputs.len()])?;
        budget.graph.charge(self.data.inputs.len())?;
        let mut result = field_row(self.data.inputs.len())?;
        result.extend(self.data.inputs.iter().map(|input| match input {
            Input::Time => OdeBinding::Time,
            Input::State(i) => OdeBinding::State(*i),
        }));
        budget.graph.charge(0)?;
        Ok(result)
    }
    /// Prepare dyadic arguments in source order after checking the graph size.
    /// An empty factor yields `None`. A nonempty zero-dimensional state still
    /// supplies the time argument. Scalar reservation and graph charges can fail.
    fn arguments(
        &self,
        program: &ExpressionProgram,
        time: &DyadicInterval,
        state: &BoxN<DyadicInterval, N>,
        budget: &mut EnclosureBudget,
    ) -> Result<Option<Vec<DyadicInterval>>, FieldError> {
        budget.graph.charge(0)?;
        let source = program.definition();
        budget.graph.check_entries(&[
            source.variables.len(),
            source.nodes.len(),
            source.outputs.len(),
            self.data.inputs.len(),
        ])?;
        budget.graph.charge(1)?;
        if time.is_empty() || state.is_empty() {
            return Ok(None);
        }
        let lanes = state.lanes().expect("nonempty state");
        let mut values = field_row(self.data.inputs.len().min(budget.remaining_graph_work()))?;
        for input in &self.data.inputs {
            budget.graph.charge(1)?;
            let value = match input {
                Input::Time => time,
                Input::State(i) => &lanes[*i],
            };
            values.push(value.checked_pow(1, &mut budget.arithmetic)?);
        }
        budget.graph.charge(0)?;
        Ok(Some(values))
    }

    /// Move each partial from its unique column-major output slot to
    /// the row-major matrix. The source prefix is disjoint. Empty slots
    /// are private move markers and are never read again.
    fn take_partials(
        &self,
        values: &mut [DyadicInterval],
    ) -> Result<IntervalMatrix<DyadicInterval, N, N>, IntervalLatticeError> {
        IntervalMatrix::new(core::array::from_fn(|row| {
            core::array::from_fn(|column| {
                let index = self
                    .data
                    .jacobian
                    .partial_output(row, column)
                    .expect("validated matrix shape");
                std::mem::replace(&mut values[index], DyadicInterval::empty())
            })
        }))
    }
}
impl<const N: usize> sealed::Sealed for ExpressionField<N> {}
impl<const N: usize> EnclosedVectorField<N> for ExpressionField<N> {
    /// Clone the shared handle to the exact source and binding interpretation.
    fn identity(&self) -> FieldIdentity {
        self.data.identity.clone()
    }
    /// Evaluate the source on the reordered arguments and return its state lanes.
    fn image(
        &self,
        time: &DyadicInterval,
        state: &BoxN<DyadicInterval, N>,
        budget: &mut EnclosureBudget,
    ) -> Result<IntervalVector<DyadicInterval, N>, FieldError> {
        let source = self.data.jacobian.source();
        let Some(values) = self.arguments(source, time, state, budget)? else {
            let output = IntervalVector::empty()?;
            budget.graph.charge(0)?;
            return Ok(output);
        };
        let output = source.eval_dyadic(
            &values,
            budget.policy.precision,
            &mut budget.graph,
            &mut budget.arithmetic,
        )?;
        budget.graph.charge(N)?;
        let lanes = output
            .try_into()
            .map_err(|v: Vec<_>| FieldError::OutputCount {
                expected: N,
                actual: v.len(),
            })?;
        let image = IntervalVector::new(lanes)?;
        budget.graph.charge(0)?;
        Ok(image)
    }
    /// Evaluate the original guards and all partials together, then use the
    /// recorded output indices to assemble derivatives in row-major order.
    fn jacobian(
        &self,
        time: &DyadicInterval,
        state: &BoxN<DyadicInterval, N>,
        budget: &mut EnclosureBudget,
    ) -> Result<IntervalMatrix<DyadicInterval, N, N>, FieldError> {
        let source = self.data.jacobian.program();
        let Some(values) = self.arguments(source, time, state, budget)? else {
            let output = IntervalMatrix::empty()?;
            budget.graph.charge(0)?;
            return Ok(output);
        };
        let output = source.eval_dyadic(
            &values,
            budget.policy.precision,
            &mut budget.graph,
            &mut budget.arithmetic,
        )?;
        let entries = N
            .checked_mul(N)
            .and_then(|v| v.checked_add(N))
            .ok_or(ExpressionError::SizeExhausted)?;
        if output.len() != entries {
            return Err(FieldError::OutputCount {
                expected: entries,
                actual: output.len(),
            });
        }
        budget.graph.charge(entries)?;
        let mut values = output;
        budget.graph.charge(entries)?;
        let image = self.take_partials(&mut values)?;
        budget.graph.charge(0)?;
        Ok(image)
    }
}

/// Source-bound primitive RK4 estimates consumed only through exact verification.
#[cfg(feature = "rk-proposal")]
pub mod proposal;

/// Finite source-bound endpoint covers with explicit infinity-norm accuracy.
#[cfg(feature = "reachability")]
pub mod reachability;

/// Exact centered field polynomials with certified finite remainders.
#[cfg(feature = "taylor-model")]
pub mod taylor;

/// Certified fixed state charts and original-coordinate Picard transport.
#[cfg(feature = "coordinates")]
pub mod coordinates;

/// Source-bound trajectory Taylor enclosures over certified Picard tubes.
#[cfg(feature = "taylor-flow")]
pub mod taylor_flow;

/// Certified initial-state sensitivity of native Picard evolutions.
#[cfg(feature = "flow-sensitivity")]
pub mod sensitivity;

/// Charge lower-layer graph operations to the field caller's structural budget.
mod budget_adapter;
/// Graph operations charged to the caller’s existing enclosure budget, including its cancellation token.
pub use budget_adapter::EnclosureGraphBudget;
