//! Finite trajectory Taylor formulas, justified by the original field's
//! analyticity on a certified Picard tube. For a1=F and
//! a(k+1)=(partial_t a(k)+D_x a(k)*F)/(k+1), the complete remainder is
//! a(n+1)(T,Y)*h^(n+1). A spatial Taylor model of F alone is not a flow proof.
use super::picard::{PicardFailure, PicardProposal, PicardReport, PicardStatus};
use super::taylor::{FieldTaylorError, FieldTaylorModel, FieldTaylorRequest};
use super::*;
use hyperreal::Real;
use hypersolve::expression_program::{
    BinaryOperation, CoefficientProgram, CoefficientRequest, ExpressionNode, TaylorError,
};

/// Preparation, original Picard, analytic-domain or resource failure.
#[derive(Clone, Debug)]
pub enum FlowTaylorError {
    /// The requested remainder order cannot be represented.
    OrderOverflow,
    /// The original existence/uniqueness attempt did not certify this step.
    Picard(
        /// Failure retained by the existence and uniqueness attempt.
        PicardFailure,
    ),
    /// Original field, graph, native arithmetic or cancellation diagnostic.
    Field(
        /// Failure returned during field preparation or evaluation.
        FieldError,
    ),
    /// Original source-bound symbolic derivative diagnostic.
    Coefficient(
        /// Cause reported by the derivative or Taylor-mode coefficient engine.
        TaylorError,
    ),
    /// Original whole-tube analytic Taylor-domain proof diagnostic.
    Analytic(
        /// Whole-tube field model failure.
        FieldTaylorError,
    ),
    /// Independently certified enclosures unexpectedly have empty intersection.
    InconsistentEnclosure,
}
impl fmt::Display for FlowTaylorError {
    /// Format the trajectory Taylor enclosure context and typed diagnostic.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "trajectory Taylor enclosure: {self:?}")
    }
}
impl std::error::Error for FlowTaylorError {
    /// Expose the underlying layer failure when this diagnostic wraps one.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Picard(e) => Some(e),
            Self::Field(e) => Some(e),
            Self::Coefficient(e) => Some(e),
            Self::Analytic(e) => Some(e),
            _ => None,
        }
    }
}
impl From<FieldError> for FlowTaylorError {
    /// Preserve the originating field failure in the error chain.
    fn from(e: FieldError) -> Self {
        Self::Field(e)
    }
}
impl From<ExpressionError> for FlowTaylorError {
    /// Preserve the originating expression failure in the error chain.
    fn from(e: ExpressionError) -> Self {
        Self::Field(e.into())
    }
}
impl From<IntervalError> for FlowTaylorError {
    /// Preserve the originating dyadic arithmetic failure in the error chain.
    fn from(e: IntervalError) -> Self {
        Self::Field(e.into())
    }
}
impl From<IntervalLatticeError> for FlowTaylorError {
    /// Preserve the originating Cartesian enclosure failure in the error chain.
    fn from(e: IntervalLatticeError) -> Self {
        Self::Field(e.into())
    }
}

/// One exact normalized Lie coefficient, with retained derivative association.
#[derive(Clone, Debug)]
pub struct FlowTaylorStage<const N: usize> {
    /// Positive exponent of elapsed time in this stage.
    degree: usize,
    /// Source-bound partials retained when constructing degrees two and above.
    derivatives: Option<CoefficientProgram>,
    /// Executable DAG containing the field guards and normalized coefficients.
    program: ExpressionProgram,
    /// Output positions for the normalized coefficients in state-coordinate order.
    outputs: [usize; N],
}
impl<const N: usize> FlowTaylorStage<N> {
    /// Power of elapsed time multiplying this coefficient.
    pub fn degree(&self) -> usize {
        self.degree
    }
    /// First partials of the preceding symbolic stage used to build this formula.
    ///
    /// Degree one uses the field directly and returns `None`. For every later
    /// degree, the requests visit the previous stage's coefficient outputs in
    /// state order. Each row starts with the time partial, then one partial per
    /// state coordinate in field order, regardless of the graph's binding order.
    /// Use [`CoefficientProgram::coefficient_output`] to locate the partial in
    /// the derivative executable after its original output rows.
    pub fn derivatives(&self) -> Option<&CoefficientProgram> {
        self.derivatives.as_ref()
    }
    /// Exact executable including every original and generated guard output.
    pub fn program(&self) -> &ExpressionProgram {
        &self.program
    }
    /// Coefficient rows in state order. Index the output vector of [`Self::program`]
    /// with these positions. From degree two onward they follow the retained
    /// source and derivative rows.
    pub fn outputs(&self) -> &[usize; N] {
        &self.outputs
    }
}

/// Prepared coefficients through the required remainder order, not a flow proof.
///
/// Rebuild the stages from the original field definition and order, then restore
/// the configured method with [`Self::with_coefficients`]. Stages retain exact flat DAGs
/// and demanded derivative associations, never sampled trajectories. Preparation
/// does not assert that a source domain is analytic or an ODE solution exists.
/// Graph budgets cover new structural work and per-stage entries, not total live
/// heap bytes or retained input graphs. Existing scalar-payload/refinement and
/// within-scalar cancellation exclusions remain those of `EnclosureBudget`.
#[derive(Clone, Debug)]
pub struct FlowTaylorProgram<const N: usize> {
    /// Validated source with its time and ordered state bindings.
    field: ExpressionField<N>,
    /// Highest degree evaluated at the initial time and state.
    order: usize,
    /// Stage records through the remainder degree. Clones share this slice.
    stages: Shared<[FlowTaylorStage<N>]>,
    /// Requested evaluation method for subsequent steps.
    coefficients: FlowTaylorCoefficients,
}

/// How each step encloses its trajectory Taylor coefficients.
///
/// Both methods enclose the same normalized derivatives a(k) on the same boxes,
/// so either supplies a sound step; their enclosures, and hence widths and
/// later step choices, can differ.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum FlowTaylorCoefficients {
    /// Natural interval evaluation of each prepared stage formula.
    Formulas,
    /// Hypersolve's Taylor-mode ODE recurrence `x_(k+1) = [F(t, x)]_k / (k+1)`
    /// on the original field, falling back to the stage formulas whenever a
    /// recurrence is unavailable on the step's boxes (default).
    #[default]
    Recurrence,
}
impl<const N: usize> ExpressionField<N> {
    /// Prepare a finite trajectory Taylor formula including its next-order remainder.
    /// Refused stage, request or graph storage fails preparation without
    /// publishing a partial program. Scalar and boxed local derivative
    /// allocations keep the exclusions of the underlying expression engine.
    /// This never changes the ordinary Picard or evolution algorithm.
    pub fn flow_taylor(
        &self,
        order: usize,
        budget: &mut EnclosureBudget,
    ) -> Result<FlowTaylorProgram<N>, FlowTaylorError> {
        self.continue_flow_taylor(&[], order, budget)
    }
    /// Prepare `order` after a retained prefix of this field's own stages.
    ///
    /// An empty prefix starts at the field itself. The adaptive controller supplies
    /// consecutive degrees starting at one and shorter than `order + 1`. This
    /// method relies on the caller for that invariant and the field identity.
    /// It copies each retained record for `N + 8` graph work units, sharing graph
    /// definitions and request slices. Publication charges one more unit per
    /// stage, including new stages. Only missing degrees require differentiation.
    /// Each uses its predecessor and the original field, so the formulas agree
    /// with fresh preparation. Failure publishes no program.
    pub(crate) fn continue_flow_taylor(
        &self,
        prefix: &[FlowTaylorStage<N>],
        order: usize,
        budget: &mut EnclosureBudget,
    ) -> Result<FlowTaylorProgram<N>, FlowTaylorError> {
        budget.graph.charge(0)?;
        let count = order.checked_add(1).ok_or(FlowTaylorError::OrderOverflow)?;
        debug_assert!(prefix.len() < count, "a continuation must add stages");
        let columns = N.checked_add(1).ok_or(ExpressionError::SizeExhausted)?;
        let requests_len = N
            .checked_mul(columns)
            .ok_or(ExpressionError::SizeExhausted)?;
        budget
            .graph
            .check_entries(&[count, N, columns, requests_len, requests_len])?;
        let mut stages;
        if prefix.is_empty() {
            budget.graph.charge(N)?;
            stages = field_row(1)?;
            stages.push(FlowTaylorStage {
                degree: 1,
                derivatives: None,
                program: self.data.jacobian.source().clone(),
                outputs: std::array::from_fn(|i| i),
            });
        } else {
            budget.graph.charge(
                N.checked_add(8)
                    .and_then(|work| work.checked_mul(prefix.len()))
                    .ok_or(ExpressionError::SizeExhausted)?,
            )?;
            stages = field_row(prefix.len())?;
            stages.extend_from_slice(prefix);
        }
        let start = stages
            .len()
            .checked_add(1)
            .ok_or(ExpressionError::SizeExhausted)?;
        for degree in start..=count {
            budget.graph.charge(1)?;
            let previous = stages.last().expect("first coefficient exists");
            let mut requests = field_row(requests_len.min(budget.remaining_graph_work() / 2))?;
            for &output in &previous.outputs {
                for variable in std::iter::once(self.data.identity.time())
                    .chain(self.data.identity.state().iter().copied())
                {
                    budget.graph.charge(2)?;
                    let mut powers = field_row(1)?;
                    powers.push((variable, 1));
                    requests.push(CoefficientRequest { output, powers });
                }
            }
            let derivatives = previous
                .program
                .coefficients(&requests, &mut budget.graph)
                .map_err(FlowTaylorError::Coefficient)?;
            let source = derivatives.program().definition();
            let added_nodes = N
                .checked_mul(
                    N.checked_mul(2)
                        .and_then(|v| v.checked_add(1))
                        .ok_or(ExpressionError::SizeExhausted)?,
                )
                .and_then(|v| v.checked_add(1))
                .ok_or(ExpressionError::SizeExhausted)?;
            let nodes = source
                .nodes
                .len()
                .checked_add(added_nodes)
                .ok_or(ExpressionError::SizeExhausted)?;
            let outputs = source
                .outputs
                .len()
                .checked_add(N)
                .ok_or(ExpressionError::SizeExhausted)?;
            budget.graph.check_entries(&[
                count,
                source.variables.len(),
                nodes,
                outputs,
                requests_len,
                requests_len,
                N,
            ])?;
            // No public graph builder exists. This is only the ODE recurrence:
            // differentiation, validation and scalar evaluation stay in Hypersolve.
            let mut definition = derivatives.program().copy_definition(&mut budget.graph)?;
            definition
                .nodes
                .try_reserve_exact(added_nodes)
                .map_err(ExpressionError::from)?;
            definition
                .outputs
                .try_reserve_exact(N)
                .map_err(ExpressionError::from)?;
            budget.graph.charge(1)?;
            let denominator = definition.nodes.len();
            definition
                .nodes
                .push(ExpressionNode::Constant(Real::from(degree as u128)));
            let first = definition.outputs.len();
            for row in 0..N {
                budget.graph.charge(1)?;
                let partial = |column: usize| {
                    source.outputs[derivatives
                        .coefficient_output(row * columns + column)
                        .expect("requested partial")]
                };
                let mut sum = partial(0);
                #[allow(
                    clippy::needless_range_loop,
                    reason = "Clippy 1.100 extended this lint; the index loop is kept so generated code is unchanged"
                )]
                for state in 0..N {
                    budget.graph.charge(2)?;
                    let product = definition.nodes.len();
                    definition.nodes.push(ExpressionNode::Binary {
                        operation: BinaryOperation::Mul,
                        left: partial(state + 1),
                        right: source.outputs[state],
                    });
                    let next = definition.nodes.len();
                    definition.nodes.push(ExpressionNode::Binary {
                        operation: BinaryOperation::Add,
                        left: sum,
                        right: product,
                    });
                    sum = next;
                }
                budget.graph.charge(2)?;
                let value = definition.nodes.len();
                definition.nodes.push(ExpressionNode::Binary {
                    operation: BinaryOperation::Div,
                    left: sum,
                    right: denominator,
                });
                definition.outputs.push(value);
            }
            let program = ExpressionProgram::from_definition(definition, &mut budget.graph)?;
            budget.graph.charge(N)?;
            budget.reserve_record(&mut stages)?;
            stages.push(FlowTaylorStage {
                degree,
                derivatives: Some(derivatives),
                program,
                outputs: std::array::from_fn(|i| first + i),
            });
        }
        budget.graph.charge(count)?;
        let result = FlowTaylorProgram {
            field: self.clone(),
            order,
            stages: Shared::try_from_header_and_vec((), stages)
                .map_err(|_| ExpressionError::StorageUnavailable)?
                .into(),
            coefficients: FlowTaylorCoefficients::default(),
        };
        budget.graph.charge(0)?;
        Ok(result)
    }
}

/// Mathematical completion of one attempted trajectory formula.
#[derive(Clone, Debug)]
pub enum FlowTaylorStatus {
    /// Existence, uniqueness and the entire Taylor remainder are certified.
    Certified,
    /// The initial product is empty; no nonempty trajectory claim is made.
    Empty,
    /// An incomplete attempt; this is not proof of no solution.
    Rejected(
        /// First failure preventing certification of the full step.
        FlowTaylorError,
    ),
}
/// Completed intermediate stages. Partial stages alone are not a flow certificate.
#[derive(Clone, Debug, Default)]
pub struct FlowTaylorEvidence<const N: usize> {
    /// Order-zero analytic field model over the certified Picard time and tube.
    analytic: Option<FieldTaylorModel<N>>,
    /// Initial coefficient enclosures completed before return, in degree order.
    coefficients: Vec<IntervalVector<DyadicInterval, N>>,
    /// Whole-tube bound for the next normalized coefficient, before time scaling.
    remainder: Option<IntervalVector<DyadicInterval, N>>,
    /// Contributions already added using powers of the complete step duration.
    end_terms: Vec<IntervalVector<DyadicInterval, N>>,
    /// Contributions already added using powers of the forward elapsed-time interval.
    tube_terms: Vec<IntervalVector<DyadicInterval, N>>,
    /// Final endpoint intersected with the Picard bound, or canonical empty.
    end: Option<BoxN<DyadicInterval, N>>,
    /// Final trajectory range intersected with the Picard tube, or canonical empty.
    tube: Option<BoxN<DyadicInterval, N>>,
}
impl<const N: usize> FlowTaylorEvidence<N> {
    /// Original field's analytic-domain proof over the whole certified Picard tube.
    pub fn analytic(&self) -> Option<&FieldTaylorModel<N>> {
        self.analytic.as_ref()
    }
    /// a1..an enclosed at the original initial time and uncertain initial state.
    pub fn coefficients(&self) -> &[IntervalVector<DyadicInterval, N>] {
        &self.coefficients
    }
    /// a(n+1) enclosed on the complete physical time and trajectory product.
    pub fn remainder(&self) -> Option<&IntervalVector<DyadicInterval, N>> {
        self.remainder.as_ref()
    }
    /// Completed endpoint contributions in degree order. The final term of a
    /// certified nonempty step includes the full remainder.
    pub fn end_terms(&self) -> &[IntervalVector<DyadicInterval, N>] {
        &self.end_terms
    }
    /// Completed whole-path contributions in degree order, scaled using elapsed
    /// time `[0,h]`. A rejected attempt can retain a prefix.
    pub fn tube_terms(&self) -> &[IntervalVector<DyadicInterval, N>] {
        &self.tube_terms
    }
}
/// One step's Picard and Taylor evidence, including the outcome of verification.
///
/// For a fresh replay, load the field definition, prepare the order, select the
/// coefficient method and certify the proposal under the original enclosure
/// policy. To reproduce remaining work, start with the same counters and
/// perform the same budgeted operations. Only replay inputs are deserializable.
#[derive(Clone, Debug)]
pub struct FlowTaylorReport<const N: usize> {
    /// Source and coefficient configuration used for this attempt.
    program: FlowTaylorProgram<N>,
    /// Existence and uniqueness attempt on the original proposal.
    picard: PicardReport<N>,
    /// Intermediate quantities completed under the shared step budget.
    evidence: FlowTaylorEvidence<N>,
    /// Outcome controlling access to the completed endpoint and tube.
    status: FlowTaylorStatus,
}
impl<const N: usize> FlowTaylorReport<N> {
    /// Exact source and normalized coefficient construction.
    pub fn program(&self) -> &FlowTaylorProgram<N> {
        &self.program
    }
    /// Original source-bound existence/uniqueness attempt and its policy.
    pub fn picard(&self) -> &PicardReport<N> {
        &self.picard
    }
    /// Completed stages, including those from rejected attempts.
    pub fn evidence(&self) -> &FlowTaylorEvidence<N> {
        &self.evidence
    }
    /// Whole-step completion or typed failure.
    pub fn status(&self) -> &FlowTaylorStatus {
        &self.status
    }
    /// Certified endpoint, available only after the complete remainder and final checks.
    pub fn end_enclosure(&self) -> Option<&BoxN<DyadicInterval, N>> {
        match self.status {
            FlowTaylorStatus::Certified | FlowTaylorStatus::Empty => self.evidence.end.as_ref(),
            _ => None,
        }
    }
    /// Certified complete trajectory enclosure, including successful canonical empty.
    pub fn tube(&self) -> Option<&BoxN<DyadicInterval, N>> {
        match self.status {
            FlowTaylorStatus::Certified | FlowTaylorStatus::Empty => self.evidence.tube.as_ref(),
            _ => None,
        }
    }
}
impl<const N: usize> FlowTaylorProgram<N> {
    /// Original field and time/state interpretation.
    pub fn identity(&self) -> FieldIdentity {
        self.field.identity()
    }
    /// Retained polynomial order (the next order always supplies the remainder).
    pub fn order(&self) -> usize {
        self.order
    }
    /// All normalized coefficient stages through order+1.
    pub fn stages(&self) -> &[FlowTaylorStage<N>] {
        &self.stages
    }
    /// Configured coefficient method. Recurrence can fall back independently on
    /// the initial box and on the whole tube used for the remainder.
    pub fn coefficients(&self) -> FlowTaylorCoefficients {
        self.coefficients
    }
    /// The same prepared stages with another coefficient method.
    pub fn with_coefficients(mut self, coefficients: FlowTaylorCoefficients) -> Self {
        self.coefficients = coefficients;
        self
    }
    /// Verify Picard existence/uniqueness, then the full trajectory Taylor formula.
    /// One shared budget covers both attempts. A failed Taylor stage never publishes
    /// the earlier Picard result as Taylor success. It remains separately
    /// inspectable. The coefficient can survive a later failure to store its
    /// contributions. Endpoint and path terms always have equal lengths.
    pub fn certify_step(
        &self,
        proposal: PicardProposal<N>,
        budget: &mut EnclosureBudget,
    ) -> FlowTaylorReport<N> {
        let picard = self.field.certify_step(proposal, budget);
        let mut report = FlowTaylorReport {
            program: self.clone(),
            picard,
            evidence: FlowTaylorEvidence::default(),
            status: FlowTaylorStatus::Empty,
        };
        report.status = match self.verify(&report.picard, &mut report.evidence, budget) {
            Ok(status) => status,
            Err(e) => FlowTaylorStatus::Rejected(e),
        };
        report
    }
    /// Check the Picard outcome and analyticity, then accumulate normalized terms
    /// at the endpoint and over the path. Publish both intersections together.
    fn verify(
        &self,
        picard: &PicardReport<N>,
        evidence: &mut FlowTaylorEvidence<N>,
        budget: &mut EnclosureBudget,
    ) -> Result<FlowTaylorStatus, FlowTaylorError> {
        budget.graph.charge(0)?;
        match picard.status() {
            PicardStatus::Rejected(e) => return Err(FlowTaylorError::Picard(e.clone())),
            PicardStatus::Empty => {
                evidence.end = Some(BoxN::empty()?);
                evidence.tube = Some(BoxN::empty()?);
                budget.graph.charge(0)?;
                return Ok(FlowTaylorStatus::Empty);
            }
            PicardStatus::Certified => {}
        }
        let count = self.stages.len();
        let lanes = count.checked_mul(N).ok_or(ExpressionError::SizeExhausted)?;
        budget
            .graph
            .check_entries(&[count, count, count, lanes, lanes, lanes, N, N, N, N])?;
        let time = picard.evidence().time().expect("certified time");
        let domain = picard.tube().expect("certified tube");
        // Reuse the existing exhaustive analytic-grammar/domain authority. Order
        // zero is enough for analyticity; this spatial model is not itself a flow.
        evidence.analytic = Some(
            self.field
                .taylor_model(
                    FieldTaylorRequest {
                        time: time.clone(),
                        state: domain.clone(),
                        order: 0,
                    },
                    budget,
                )
                .map_err(FlowTaylorError::Analytic)?,
        );
        let initial = &picard.proposal().initial;
        let start = &picard.proposal().start;
        let h = picard.evidence().duration().expect("certified duration");
        let elapsed = DyadicInterval::point(0.into(), 0)?.hull(h, &mut budget.arithmetic)?;
        let mut end_power = DyadicInterval::point(1.into(), 0)?;
        let mut tube_power = end_power.clone();
        budget
            .graph
            .charge(N.checked_mul(2).ok_or(ExpressionError::SizeExhausted)?)?;
        let mut end = initial.clone();
        let mut tube = initial.clone();
        let (series, remainder) = match self.coefficients {
            FlowTaylorCoefficients::Formulas => (None, None),
            FlowTaylorCoefficients::Recurrence => (
                self.recurrence(start, initial, count - 1, budget)?,
                self.recurrence(time, domain, count, budget)?,
            ),
        };
        for stage in self.stages.iter() {
            budget.graph.charge(1)?;
            let last = stage.degree == count;
            let recurred = if last { &remainder } else { &series };
            let coefficient = if let Some(series) = recurred {
                budget.graph.charge(N)?;
                IntervalVector::new(std::array::from_fn(|i| series[i][stage.degree].clone()))?
            } else {
                let arguments = self
                    .field
                    .arguments(
                        &stage.program,
                        if last { time } else { start },
                        if last { domain } else { initial },
                        budget,
                    )?
                    .expect("nonempty certified domains");
                let values = stage.program.eval_dyadic(
                    &arguments,
                    budget.policy.precision,
                    &mut budget.graph,
                    &mut budget.arithmetic,
                )?;
                budget.graph.charge(N)?;
                IntervalVector::new(std::array::from_fn(|i| values[stage.outputs[i]].clone()))?
            };
            if last {
                evidence.remainder = Some(coefficient.clone());
            } else {
                budget.reserve_record(&mut evidence.coefficients)?;
                evidence.coefficients.push(coefficient.clone());
            }
            end_power = end_power.mul(h, &mut budget.arithmetic)?;
            tube_power = tube_power.mul(&elapsed, &mut budget.arithmetic)?;
            budget
                .graph
                .charge(N.checked_mul(4).ok_or(ExpressionError::SizeExhausted)?)?;
            let end_term = coefficient.scale(&end_power, &mut budget.arithmetic)?;
            let tube_term = coefficient.scale(&tube_power, &mut budget.arithmetic)?;
            end = end.add(&end_term, &mut budget.arithmetic)?;
            tube = tube.add(&tube_term, &mut budget.arithmetic)?;
            // Publish the endpoint and path contributions as a pair.
            budget.reserve_record(&mut evidence.end_terms)?;
            budget.reserve_record(&mut evidence.tube_terms)?;
            evidence.end_terms.push(end_term);
            evidence.tube_terms.push(tube_term);
        }
        budget
            .graph
            .charge(N.checked_mul(2).ok_or(ExpressionError::SizeExhausted)?)?;
        end = end.intersection(
            picard.end_enclosure().expect("certified end"),
            &mut budget.arithmetic,
        )?;
        tube = tube.intersection(domain, &mut budget.arithmetic)?;
        if end.is_empty() || tube.is_empty() {
            return Err(FlowTaylorError::InconsistentEnclosure);
        }
        budget.graph.charge(0)?;
        evidence.end = Some(end);
        evidence.tube = Some(tube);
        Ok(FlowTaylorStatus::Certified)
    }
}

impl<const N: usize> FlowTaylorProgram<N> {
    /// Compute degrees zero through `degree` for each state lane on this box.
    /// Only an unavailable recurrence permits formula fallback. Propagate
    /// domain, resource and cancellation errors to the caller.
    fn recurrence(
        &self,
        time: &DyadicInterval,
        state: &BoxN<DyadicInterval, N>,
        degree: usize,
        budget: &mut EnclosureBudget,
    ) -> Result<Option<Vec<Vec<DyadicInterval>>>, FlowTaylorError> {
        let lanes = state.lanes().expect("nonempty certified state");
        let bindings = self.field.ode_bindings(budget)?;
        self.field
            .data
            .jacobian
            .source()
            .ode_taylor_coefficients(
                &bindings,
                time,
                lanes,
                degree,
                budget.policy.precision,
                &mut budget.graph,
                &mut budget.arithmetic,
            )
            .map_err(FlowTaylorError::Coefficient)
    }
}

/// Whole-horizon composition of certified trajectory Taylor endpoints.
#[cfg(feature = "taylor-evolution")]
pub mod evolution;

/// Bounded automatic order and duration selection with local remainder limits.
#[cfg(feature = "adaptive-taylor")]
pub mod adaptive;

/// Reuse prepared coefficient graphs across polynomial orders.
pub mod orders;

/// Correlated affine endpoints with separately bounded fresh trajectory residuals.
#[cfg(feature = "flow-noise")]
pub mod noise;
