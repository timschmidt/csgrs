//! Polynomial maps over existing centered polynomials and certified residuals.
use super::*;

mod terms;
/// Read-only sparse coefficients for retained and discarded monomials.
pub use terms::TaylorPolynomialTerms;

/// Map validation or an original Taylor/native resource failure.
#[derive(Clone, Debug)]
pub enum TaylorPolynomialError {
    /// The map's ordered bindings do not match the immediate input outputs.
    InputCount {
        /// Number of rows produced by the preceding stage.
        expected: usize,
        /// Number of ordered map bindings.
        actual: usize,
    },
    /// A reached node is outside constant/input/negation/add/subtract/multiply grammar.
    UnsupportedOperation {
        /// Index of the demanded expression node outside the polynomial grammar.
        node: usize,
    },
    /// Original domain, precision, resource, cancellation or scalar diagnostic.
    Taylor(
        /// Failure of the underlying Taylor enclosure used by this polynomial operation.
        TaylorError,
    ),
}
impl fmt::Display for TaylorPolynomialError {
    /// Format the polynomial-map failure and its diagnostic payload.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "Taylor polynomial map: {self:?}")
    }
}
impl std::error::Error for TaylorPolynomialError {
    /// Expose the underlying Taylor failure for construction and evaluation diagnostics.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Taylor(e) => Some(e),
            _ => None,
        }
    }
}
impl From<TryReserveError> for TaylorPolynomialError {
    /// Retain the same storage diagnostic as graph and Taylor reservations.
    fn from(error: TryReserveError) -> Self {
        ExpressionError::from(error).into()
    }
}
impl From<TaylorError> for TaylorPolynomialError {
    /// Wrap an originating Taylor-model failure.
    fn from(e: TaylorError) -> Self {
        Self::Taylor(e)
    }
}
impl From<ExpressionError> for TaylorPolynomialError {
    /// Retain the expression failure through the nested Taylor diagnostic.
    fn from(e: ExpressionError) -> Self {
        Self::Taylor(e.into())
    }
}
impl From<hyperinterval::IntervalError> for TaylorPolynomialError {
    /// Retain the interval arithmetic failure through the nested Taylor diagnostic.
    fn from(e: hyperinterval::IntervalError) -> Self {
        Self::Taylor(e.into())
    }
}

/// All contributions added when multiplying `(P+R)*(Q+S)`.
/// Bounds refer to the original full parameter domain, not a later subdomain.
#[derive(Clone, Debug)]
pub struct TaylorPolynomialProduct {
    /// Exact coefficients of monomials above the receiving order.
    discarded: TaylorPolynomialTerms,
    /// Full-domain enclosure of the discarded polynomial.
    truncation: DyadicInterval,
    /// Left retained polynomial times the right residual.
    left_cross: DyadicInterval,
    /// Right retained polynomial times the left residual.
    right_cross: DyadicInterval,
    /// Product of both residual enclosures.
    residual_product: DyadicInterval,
}
impl TaylorPolynomialProduct {
    /// Exact combined monomials above the retained total degree.
    pub fn discarded_terms(&self) -> &TaylorPolynomialTerms {
        &self.discarded
    }
    /// Enclosure of every discarded monomial, including its exact coefficient.
    pub fn truncation(&self) -> &DyadicInterval {
        &self.truncation
    }
    /// Enclosure of P*S.
    pub fn left_polynomial_times_right_remainder(&self) -> &DyadicInterval {
        &self.left_cross
    }
    /// Enclosure of Q*R.
    pub fn right_polynomial_times_left_remainder(&self) -> &DyadicInterval {
        &self.right_cross
    }
    /// Enclosure of R*S; equal bounds do not imply equal residual functions.
    pub fn remainder_product(&self) -> &DyadicInterval {
        &self.residual_product
    }
}
/// Centered row and its full-domain residual at one demanded graph node.
#[derive(Clone, Debug)]
struct Value {
    /// Exact coefficients through the receiving order.
    terms: TaylorPolynomialTerms,
    /// Enclosure of all error relative to these terms over the certified domain.
    remainder: DyadicInterval,
    /// Truncation and cross-term evidence for a multiplication node.
    product: Option<TaylorPolynomialProduct>,
}
/// Retained evaluation of one map, certified composition or independent-model join.
#[derive(Debug)]
struct Stage {
    /// Polynomial graph evaluated to construct the retained rows.
    map: ExpressionProgram,
    #[cfg(feature = "taylor-composition")]
    /// Original outer Taylor certificate for a composed stage.
    model: Option<composition::Outer>,
    #[cfg(feature = "taylor-combination")]
    /// Independent operand and parameter correspondence for a joined stage.
    join: Option<combination::Join>,
    /// Per-node shared proofs. Undemanded nodes have no value.
    values: Vec<Option<Shared<Value>>>,
    /// Output-order row handles, empty when the source domain is empty.
    outputs: Vec<Shared<Value>>,
}
impl Stage {
    /// Number of rows this stage passes to the next map.
    fn arity(&self) -> usize {
        #[cfg(feature = "taylor-combination")]
        if let Some(join) = &self.join {
            return join.arity();
        }
        self.map.definition().outputs.len()
    }
}
/// A retained polynomial/remainder representation transported through exact maps.
///
/// The original model supplies source guards, regularity, domain, center, order
/// and grid. Each map binds its variables, in order, to all immediate input
/// outputs. Raw expression maps support constants, variables, negation, addition,
/// subtraction and multiplication. Unreached nodes are not evaluated. No new
/// derivatives are constructed. All truncated monomials and residual cross terms
/// remain evidence; residual intervals never assert independence or equality.
///
/// Replay each original model with its definition, request and remainder selection.
/// Retain the sequence of raw maps, composed models and independent join operands.
/// With `taylor-composition`, `compose` also accepts certified Taylor maps. Their
/// original definitions are exposed by `maps`, their certificates by `model_map`,
/// and their generated polynomial graphs by `polynomial_map`. Retain each outer
/// definition/request when replaying those stages. The resulting coefficients
/// define an exact polynomial plus residual; they need not be the derivatives
/// of the exact composite at the original center.
///
/// These private certificates are not deserialized as proof. Shared stages retain
/// exact sources and generated objects without expanding them into expression
/// trees. A transform copies only the flat list of shared stage handles.
///
/// Structural entry/work limits cover new map traversal, coefficient keys, proof
/// nodes and stage handles; entry checks are stage limits, not total live heap
/// bounds. Scalar coefficient arithmetic/refinement, payload sizes and in-scalar
/// cancellation retain TaylorModel's exclusions. Enclosures use the supplied
/// dyadic budget. Refused term, graph, history and image storage returns
/// [`ExpressionError::StorageUnavailable`] through [`TaylorError::Expression`].
/// Failed construction publishes no model. Retain a handle to each consumed
/// operand for retry. Nested joins retain their operands recursively. Querying
/// and dropping deeply nested joins can still exhaust the native stack.
#[derive(Clone, Debug)]
pub struct TaylorPolynomialModel {
    /// Original certificate defining the common parameter system.
    source: Arc<TaylorModel>,
    /// Shared stage records in application order.
    stages: Shared<[Shared<Stage>]>,
    /// Certified final row enclosures on the full source box.
    range: Shared<[DyadicInterval]>,
}
impl TaylorPolynomialModel {
    /// Start a tentative history only after checking cancellation.
    fn start(
        source: Arc<TaylorModel>,
        graph: &mut ExpressionBudget,
    ) -> Result<Self, TaylorPolynomialError> {
        graph.charge(0)?;
        Ok(Self {
            source,
            stages: shared_row(Vec::new())?,
            range: shared_row(Vec::new())?,
        })
    }

    /// Transport an existing model through an exact polynomial map.
    pub fn new(
        source: Arc<TaylorModel>,
        map: ExpressionProgram,
        graph: &mut ExpressionBudget,
        arithmetic: &mut DyadicBudget,
    ) -> Result<Self, TaylorPolynomialError> {
        let mut model = Self::start(source, graph)?;
        model.append(map, graph, arithmetic)?;
        Ok(model)
    }
    /// Original shared source certificate, including all original outputs/guards.
    pub fn source(&self) -> &Arc<TaylorModel> {
        &self.source
    }
    /// Programs in application order. A raw map binds the preceding outputs.
    /// A composed or joined original model exposes its source program. A join
    /// with a generated polynomial model exposes the re-expansion graph and
    /// retains the operand and its history separately in `joined`.
    pub fn maps(&self) -> impl Iterator<Item = &ExpressionProgram> {
        self.stages.iter().map(|s| {
            #[cfg(feature = "taylor-composition")]
            if let Some(model) = &s.model {
                return model.certificate().source();
            }
            #[cfg(feature = "taylor-combination")]
            if let Some(combination::Join {
                operand: TaylorOperand::Model(model),
                ..
            }) = &s.join
            {
                return model.source();
            }
            &s.map
        })
    }
    /// Number of retained map stages.
    pub fn stage_count(&self) -> usize {
        self.stages.len()
    }
    /// Whether the original parameter product was empty, including zero output maps.
    pub fn is_empty(&self) -> bool {
        self.source.is_empty()
    }
    /// Certified final image on the full original parameter domain.
    pub fn range(&self) -> &[DyadicInterval] {
        &self.range
    }
    /// Borrow the final exact coefficients in original centered coordinates.
    /// An invalid output or empty parameter product has no row.
    pub fn terms(&self, output: usize) -> Option<&TaylorPolynomialTerms> {
        self.stages.last()?.outputs.get(output).map(|v| &v.terms)
    }
    /// Full-domain final residual; absent for an invalid output or empty product.
    pub fn remainder(&self, output: usize) -> Option<&DyadicInterval> {
        self.stages
            .last()?
            .outputs
            .get(output)
            .map(|v| &v.remainder)
    }
    /// Multiplication evidence at a polynomial graph node; absent for other/unreached nodes.
    /// For a composed-model stage, use `polynomial_map` to obtain those node indices.
    pub fn product(&self, stage: usize, node: usize) -> Option<&TaylorPolynomialProduct> {
        let stage = self.stages.get(stage)?;
        if !matches!(
            stage.map.definition().nodes.get(node)?,
            ExpressionNode::Binary {
                operation: BinaryOperation::Mul,
                ..
            }
        ) {
            return None;
        }
        stage.values.get(node)?.as_ref()?.product.as_ref()
    }
    /// Consume generated output as the next polynomial map's input without re-differentiation.
    pub fn transform(
        &self,
        map: ExpressionProgram,
        graph: &mut ExpressionBudget,
        arithmetic: &mut DyadicBudget,
    ) -> Result<Self, TaylorPolynomialError> {
        graph.charge(0)?;
        let mut next = self.clone();
        next.append(map, graph, arithmetic)?;
        Ok(next)
    }
    /// Validate and evaluate a new graph against the current rows, then enclose its full-domain outputs.
    fn append(
        &mut self,
        map: ExpressionProgram,
        graph: &mut ExpressionBudget,
        arithmetic: &mut DyadicBudget,
    ) -> Result<(), TaylorPolynomialError> {
        let count = self
            .stages
            .last()
            .map_or(self.source.image().len(), |s| s.arity());
        let uses = validate(&map, count, graph)?;
        let history = self
            .stages
            .len()
            .checked_add(1)
            .ok_or(ExpressionError::SizeExhausted)?;
        graph.check_entries(&[history, uses.len(), map.definition().outputs.len()])?;
        let mut context = Context {
            source: &self.source,
            shifts: Vec::new(),
            graph,
            arithmetic,
            entries: history,
        };
        context.reserve(uses.len())?;
        // The demand counts and the value cache coexist throughout construction.
        context.reserve(uses.len())?;
        context.reserve(map.definition().outputs.len())?;
        let mut values: Vec<Option<Shared<Value>>> = super::filled_row(uses.len(), None)?;
        if !self.is_empty() {
            context.shifts = super::shifts(
                &self.source.request.domain,
                &self.source.request.center,
                context.graph,
                context.arithmetic,
            )?;
            context.reserve(context.shifts.len())?;
            context.reserve(count)?;
            let rows;
            let inputs = if let Some(stage) = self.stages.last() {
                context.graph.charge(count)?;
                &stage.outputs
            } else {
                rows = context.rows(&self.source, count)?;
                &rows
            };
            context.evaluate(&map, &uses, inputs, &mut values)?;
        }
        let mut outputs = Vec::new();
        if !self.is_empty() {
            outputs = graph_row(
                map.definition()
                    .outputs
                    .len()
                    .min(context.graph.remaining_work()),
            )?;
            for &i in &map.definition().outputs {
                context.graph.charge(1)?;
                outputs.push(values[i].as_ref().expect("demanded output").clone());
            }
        }
        self.publish(
            Stage {
                map,
                #[cfg(feature = "taylor-composition")]
                model: None,
                #[cfg(feature = "taylor-combination")]
                join: None,
                values,
                outputs,
            },
            history,
            graph,
            arithmetic,
        )
    }

    /// Extend the admitted history by one shared proof, then certify the new
    /// image. Only a tentative model is modified until both steps succeed.
    fn publish(
        &mut self,
        stage: Stage,
        history: usize,
        graph: &mut ExpressionBudget,
        arithmetic: &mut DyadicBudget,
    ) -> Result<(), TaylorPolynomialError> {
        graph.charge(history)?;
        let mut stages = graph_row(history)?;
        stages.extend_from_slice(&self.stages);
        stages.push(shared(stage)?);
        self.stages = shared_row(stages)?;
        self.update_range(graph, arithmetic)
    }
    /// Enclose the entire original box and retain all rows together.
    fn update_range(
        &mut self,
        graph: &mut ExpressionBudget,
        arithmetic: &mut DyadicBudget,
    ) -> Result<(), TaylorPolynomialError> {
        self.range = shared_row(
            self.enclose_on(&self.source.request.domain, graph, arithmetic)?
                .into_bounds(),
        )?;
        graph.charge(0)?;
        Ok(())
    }
    /// Enclose a certified subdomain using retained global residuals and grids.
    /// The source domain is validated even for constant or zero-output maps.
    /// Refused query tables return [`ExpressionError::StorageUnavailable`]
    /// through [`TaylorError::Expression`]. No partial range is returned.
    /// The retained stages and their certified full image remain available.
    pub fn enclose_on(
        &self,
        domain: &[DyadicInterval],
        graph: &mut ExpressionBudget,
        arithmetic: &mut DyadicBudget,
    ) -> Result<TaylorRange, TaylorPolynomialError> {
        let mut previous = self.source.enclose_on(domain, graph, arithmetic)?;
        graph.charge(domain.len())?;
        let empty = domain.iter().any(DyadicInterval::is_empty);
        let shifts = if empty {
            Vec::new()
        } else {
            super::shifts(domain, &self.source.request.center, graph, arithmetic)?
        };
        for stage in self.stages.iter() {
            graph.charge(1)?;
            let outputs = stage.arity();
            graph.check_entries(&[shifts.len(), previous.len(), outputs, outputs])?;
            if empty {
                graph.charge(outputs)?;
                previous = super::filled_row(outputs, DyadicInterval::empty())?;
                continue;
            }
            #[cfg(feature = "taylor-combination")]
            if let Some(join) = &stage.join {
                previous =
                    self.enclose_join(join, stage, previous, domain, &shifts, graph, arithmetic)?;
                continue;
            }
            #[cfg(feature = "taylor-composition")]
            let model = stage.model.as_ref().map(composition::Outer::certificate);
            #[cfg(not(feature = "taylor-composition"))]
            let model: Option<&TaylorModel> = None;
            let independent = if let Some(model) = model {
                // The full-range inclusion was proved at composition. Intersect
                // query enclosures with that retained domain before evaluation.
                graph.check_entries(&[shifts.len(), previous.len(), outputs, previous.len()])?;
                let mut inputs = graph_row(previous.len().min(graph.remaining_work()))?;
                for (slot, (input, domain)) in
                    previous.iter().zip(&model.request.domain).enumerate()
                {
                    graph.charge(1)?;
                    let input = input.intersection(domain, arithmetic)?;
                    if input.is_empty() {
                        return Err(TaylorError::InconsistentEnclosure { output: slot }.into());
                    }
                    inputs.push(input);
                }
                model
                    .source
                    .eval_dyadic(&inputs, model.request.precision, graph, arithmetic)?
            } else {
                stage.map.eval_dyadic(
                    &previous,
                    self.source.request.precision,
                    graph,
                    arithmetic,
                )?
            };
            let mut result = graph_row(outputs.min(graph.remaining_work()))?;
            for (output, (value, natural)) in stage.outputs.iter().zip(independent).enumerate() {
                graph.charge(1)?;
                let polynomial = bound(&value.terms, &shifts, &self.source, graph, arithmetic)?;
                let enclosed = polynomial
                    .add(&value.remainder, arithmetic)?
                    .intersection(&natural, arithmetic)?;
                if enclosed.is_empty() {
                    return Err(TaylorError::InconsistentEnclosure { output }.into());
                }
                result.push(enclosed);
            }
            previous = result;
        }
        graph.charge(0)?;
        Ok(TaylorRange::new(previous, empty))
    }
}
/// Check binding arity and polynomial grammar of demanded nodes. Return indexed operand use counts.
fn validate(
    map: &ExpressionProgram,
    inputs: usize,
    graph: &mut ExpressionBudget,
) -> Result<Vec<usize>, TaylorPolynomialError> {
    graph.charge(0)?;
    let definition = map.definition();
    if definition.variables.len() != inputs {
        return Err(TaylorPolynomialError::InputCount {
            expected: inputs,
            actual: definition.variables.len(),
        });
    }
    graph.check_entries(&[
        definition.nodes.len(),
        definition.nodes.len(),
        definition.outputs.len(),
    ])?;
    let uses = map.operand_uses(graph)?;
    for (index, node) in definition.nodes.iter().enumerate() {
        graph.charge(1)?;
        if uses[index] == 0 {
            continue;
        }
        if !matches!(
            node,
            ExpressionNode::Constant(_)
                | ExpressionNode::Variable(_)
                | ExpressionNode::Unary {
                    operation: UnaryOperation::Neg,
                    ..
                }
                | ExpressionNode::Binary {
                    operation: BinaryOperation::Add | BinaryOperation::Sub | BinaryOperation::Mul,
                    ..
                }
        ) {
            return Err(TaylorPolynomialError::UnsupportedOperation { node: index });
        }
    }
    Ok(uses)
}
/// Budgets, original center shifts and charged structural entries for one polynomial stage.
struct Context<'a> {
    /// Original Taylor source defining the degree bound, grid and variable order.
    source: &'a TaylorModel,
    /// Parameter intervals relative to their original center.
    shifts: Vec<DyadicInterval>,
    /// Shared work and stage-entry budget for structural operations.
    graph: &'a mut ExpressionBudget,
    /// Shared mantissa and arithmetic work limits for dyadic bounds.
    arithmetic: &'a mut DyadicBudget,
    /// Cumulative structural entries reserved during stage construction.
    entries: usize,
}
impl Context<'_> {
    /// Exact source rows of an original model, before any map.
    fn rows(
        &mut self,
        model: &TaylorModel,
        count: usize,
    ) -> Result<Vec<Shared<Value>>, TaylorPolynomialError> {
        let mut inputs = graph_row(count.min(self.graph.remaining_work()))?;
        for _ in 0..count {
            self.graph.charge(1)?;
            self.reserve(2)?;
        }
        // Taylor construction emits all retained requests of each output
        // together. Finish one row before taking the next output's terms.
        let mut source = model.terms().iter().peekable();
        for (output, remainder) in model.remainder.iter().enumerate() {
            let mut terms = self.accumulator(if count == 1 { model.terms().len() } else { 1 })?;
            while let Some(term) = source.next_if(|t| model.requests[t.request].output == output) {
                self.graph.charge(1)?;
                self.insert(
                    &mut terms,
                    &model.requests[term.request].powers,
                    term.coefficient.clone(),
                )?;
            }
            inputs.push(shared(Value {
                terms: terms.finish()?,
                remainder: remainder.clone(),
                product: None,
            })?);
        }
        assert!(
            source.next().is_none(),
            "Taylor terms must be grouped by output"
        );
        Ok(inputs)
    }
    /// Evaluate demanded polynomial-map nodes over retained input rows.
    fn evaluate(
        &mut self,
        map: &ExpressionProgram,
        uses: &[usize],
        inputs: &[Shared<Value>],
        values: &mut [Option<Shared<Value>>],
    ) -> Result<(), TaylorPolynomialError> {
        // Child indices are strictly earlier. The demanded set preserves lazy
        // source semantics; no unused operation is invoked by this traversal.
        for (index, node) in map.definition().nodes.iter().enumerate() {
            self.graph.charge(1)?;
            if uses[index] == 0 {
                continue;
            }
            let value = match node {
                ExpressionNode::Variable(_) => {
                    inputs[map.slots()[index].expect("validated binding")].clone()
                }
                ExpressionNode::Constant(c) => {
                    let mut terms = self.accumulator(1)?;
                    self.insert(&mut terms, &[], c.clone())?;
                    self.reserve(2)?;
                    shared(Value {
                        terms: terms.finish()?,
                        remainder: zero()?,
                        product: None,
                    })?
                }
                ExpressionNode::Unary {
                    operation: UnaryOperation::Neg,
                    input,
                } => {
                    let input = values[*input].as_ref().expect("earlier demanded input");
                    shared(self.linear(input, None, true)?)?
                }
                ExpressionNode::Binary {
                    operation,
                    left,
                    right,
                } => {
                    let left = values[*left].as_ref().expect("earlier demanded left");
                    let right = values[*right].as_ref().expect("earlier demanded right");
                    shared(match operation {
                        BinaryOperation::Add => self.linear(left, Some(right), false)?,
                        BinaryOperation::Sub => self.linear(left, Some(right), true)?,
                        BinaryOperation::Mul => self.multiply(left, right)?,
                        BinaryOperation::Div => unreachable!("validated polynomial map"),
                    })?
                }
                _ => unreachable!("validated polynomial map"),
            };
            values[index] = Some(value);
        }
        Ok(())
    }
    /// Charge work and check the cumulative stage-entry limit before growing structural storage.
    fn reserve(&mut self, count: usize) -> Result<(), TaylorPolynomialError> {
        self.entries = self
            .entries
            .checked_add(count)
            .ok_or(ExpressionError::SizeExhausted)?;
        self.graph.check_entries(&[self.entries])?;
        self.graph.charge(count)?;
        Ok(())
    }
    /// Build the sum, difference or negation of retained polynomials and their interval residuals.
    fn linear(
        &mut self,
        left: &Value,
        right: Option<&Value>,
        negative: bool,
    ) -> Result<Value, TaylorPolynomialError> {
        let mut terms =
            self.accumulator(left.terms.len().max(right.map_or(0, |v| v.terms.len())))?;
        for (p, c) in left.terms.iter() {
            self.insert(
                &mut terms,
                p,
                if negative && right.is_none() {
                    -c.clone()
                } else {
                    c.clone()
                },
            )?;
        }
        let remainder = if let Some(right) = right {
            for (p, c) in right.terms.iter() {
                self.insert(&mut terms, p, if negative { -c.clone() } else { c.clone() })?;
            }
            if negative {
                left.remainder.sub(&right.remainder, self.arithmetic)?
            } else {
                left.remainder.add(&right.remainder, self.arithmetic)?
            }
        } else {
            left.remainder.neg(self.arithmetic)?
        };
        self.reserve(2)?;
        Ok(Value {
            terms: terms.finish()?,
            remainder,
            product: None,
        })
    }
    /// Convolve sparse coefficients by total degree and retain bounds for discarded monomials and all residual products.
    fn multiply(&mut self, left: &Value, right: &Value) -> Result<Value, TaylorPolynomialError> {
        // Every nonempty model row includes its constant, even when zero.
        // Multiplying by it visits all retained keys of the other factor.
        let mut terms = self.accumulator(left.terms.len().max(right.terms.len()))?;
        let mut discarded = self.accumulator(0)?;
        let mut powers = Vec::new();
        for (p, a) in left.terms.iter() {
            for (q, b) in right.terms.iter() {
                self.graph.charge(1)?;
                self.graph
                    .check_entries(&[self.entries, p.len(), q.len()])?;
                powers.clear();
                powers.try_reserve_exact((p.len() + q.len()).min(self.graph.remaining_work()))?;
                let (mut i, mut j, mut degree) = (0, 0, 0usize);
                while i < p.len() || j < q.len() {
                    self.graph.charge(1)?;
                    let term = if j == q.len() || (i < p.len() && p[i].0 < q[j].0) {
                        let v = p[i];
                        i += 1;
                        v
                    } else if i == p.len() || q[j].0 < p[i].0 {
                        let v = q[j];
                        j += 1;
                        v
                    } else {
                        let v = (
                            p[i].0,
                            p[i].1
                                .checked_add(q[j].1)
                                .ok_or(TaylorError::DegreeOverflow)?,
                        );
                        i += 1;
                        j += 1;
                        v
                    };
                    degree = degree
                        .checked_add(term.1)
                        .ok_or(TaylorError::DegreeOverflow)?;
                    powers.push(term);
                }
                let target = if degree > self.source.request.order {
                    &mut discarded
                } else {
                    &mut terms
                };
                self.insert(target, &powers, a * b)?;
            }
        }
        drop(powers);
        self.reserve(7)?;
        let discarded = discarded.finish()?;
        let truncation = bound(
            &discarded,
            &self.shifts,
            self.source,
            self.graph,
            self.arithmetic,
        )?;
        let p = bound(
            &left.terms,
            &self.shifts,
            self.source,
            self.graph,
            self.arithmetic,
        )?;
        let q = bound(
            &right.terms,
            &self.shifts,
            self.source,
            self.graph,
            self.arithmetic,
        )?;
        let left_cross = p.mul(&right.remainder, self.arithmetic)?;
        let right_cross = q.mul(&left.remainder, self.arithmetic)?;
        let residual_product = left.remainder.mul(&right.remainder, self.arithmetic)?;
        let remainder = truncation
            .add(&left_cross, self.arithmetic)?
            .add(&right_cross, self.arithmetic)?
            .add(&residual_product, self.arithmetic)?;
        Ok(Value {
            terms: terms.finish()?,
            remainder,
            product: Some(TaylorPolynomialProduct {
                discarded,
                truncation,
                left_cross,
                right_cross,
                residual_product,
            }),
        })
    }
}
/// Enclose the sparse polynomial on the supplied parameter shifts at the source grid precision.
fn bound(
    terms: &TaylorPolynomialTerms,
    shifts: &[DyadicInterval],
    source: &TaylorModel,
    graph: &mut ExpressionBudget,
    arithmetic: &mut DyadicBudget,
) -> Result<DyadicInterval, TaylorPolynomialError> {
    let mut result = zero()?;
    for (powers, coefficient) in terms.iter() {
        graph.charge(1)?;
        graph.charge(powers.len())?;
        graph.check_entries(&[powers.len(), shifts.len()])?;
        let coefficient =
            DyadicInterval::from_real(coefficient, source.request.precision, arithmetic)?;
        let (_, value) = super::contribution(
            powers,
            &coefficient,
            shifts,
            source.source.definition(),
            source.request.precision,
            graph,
            arithmetic,
        )?;
        result = result.add(&value, arithmetic)?;
    }
    Ok(result)
}

#[cfg(feature = "taylor-combination")]
mod combination;
#[cfg(feature = "taylor-composition")]
mod composition;
#[cfg(feature = "taylor-combination")]
/// Generated operands contribute their final outputs and keep their earlier stages.
///
pub use combination::TaylorOperand;
