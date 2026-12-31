//! Substitute an already certified Taylor map through the existing polynomial engine.
use super::*;

/// Keep a caller's existing owner or allocate a generated certificate fallibly.
pub(super) enum Outer {
    /// Reuse the caller's exact certificate without copying any proof tables.
    Supplied(
        /// Shared input to the composition.
        Arc<TaylorModel>,
    ),
    /// The program was expanded on the preceding image by `apply`.
    Generated(
        /// Newly certified outer model owned by the stage.
        Shared<TaylorModel>,
    ),
}
impl Outer {
    /// Inspect the original domain and remainder regardless of ownership.
    pub(super) fn certificate(&self) -> &TaylorModel {
        match self {
            Self::Supplied(model) => model,
            Self::Generated(model) => model,
        }
    }
}
impl fmt::Debug for Outer {
    /// Record the mathematical certificate independently of its owner.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        self.certificate().fmt(f)
    }
}

impl TaylorModel {
    /// Compose a certified outer model with these ordered outputs.
    ///
    /// Every input image must fit the outer model's certified domain, including
    /// unused bindings. The inner center, domain and polynomial degree remain
    /// authoritative. No derivatives of either model are regenerated. The outer
    /// polynomial uses the existing truncation/cross-remainder engine, then its
    /// complete residual is added. Both source definitions and proofs remain
    /// shared. To replay, rebuild each model from its definition, request and
    /// [remainder form](TaylorModel::remainder_form), then compose them in order.
    ///
    /// Structural graph/stage limits and native arithmetic share caller budgets;
    /// scalar payload/refinement and total live-heap exclusions are unchanged.
    pub fn compose(
        self: Arc<Self>,
        outer: Arc<TaylorModel>,
        graph: &mut ExpressionBudget,
        arithmetic: &mut DyadicBudget,
    ) -> Result<TaylorPolynomialModel, TaylorPolynomialError> {
        let mut model = TaylorPolynomialModel::start(self, graph)?;
        model.append_model(Outer::Supplied(outer), graph, arithmetic)?;
        Ok(model)
    }

    /// Compose an exact outer program through a certified model of it built over
    /// this model's certified image.
    ///
    /// The outer model's domain is the whole image, centered at its exact dyadic
    /// midpoint (zero for an empty component), at the given order and this model's
    /// grid, with a Lagrange remainder. After joining independent rows, this method
    /// can certify an outer program such as `u/v` across their combined range.
    /// Outer regularity failures, such as a reciprocal over an image containing
    /// zero, are returned as Taylor errors. `model_map` exposes the generated
    /// outer certificate. Rebuild it from `outer`, its request and remainder form.
    /// Cancellation, binding count and structural request limits are checked
    /// before midpoint arithmetic. Dyadic arithmetic shares the caller's budget
    /// with model construction and substitution.
    pub fn apply(
        self: Arc<Self>,
        outer: &ExpressionProgram,
        order: usize,
        graph: &mut ExpressionBudget,
        arithmetic: &mut DyadicBudget,
    ) -> Result<TaylorPolynomialModel, TaylorPolynomialError> {
        let model = model_over_image(
            outer,
            self.image(),
            order,
            self.request.precision,
            graph,
            arithmetic,
        )?;
        let mut result = TaylorPolynomialModel::start(self, graph)?;
        result.append_model(model, graph, arithmetic)?;
        Ok(result)
    }
}
/// Certify the supplied program on the ordered image box. Admit the center
/// and domain vectors before allocating them or computing exact midpoints.
/// Empty components carry a point center of zero for the empty-domain request.
fn model_over_image(
    outer: &ExpressionProgram,
    image: &[DyadicInterval],
    order: usize,
    precision: i32,
    graph: &mut ExpressionBudget,
    arithmetic: &mut DyadicBudget,
) -> Result<Outer, TaylorPolynomialError> {
    graph.charge(0)?;
    let definition = outer.definition();
    if image.len() != definition.variables.len() {
        return Err(ExpressionError::BindingCount {
            expected: definition.variables.len(),
            actual: image.len(),
        }
        .into());
    }
    graph.check_entries(&[image.len(), image.len(), definition.outputs.len()])?;
    // The admitted entry sum includes both vectors, so twice the arity fits.
    graph.charge(2 * image.len())?;
    let mut center = graph_row(image.len())?;
    for value in image {
        graph.charge(0)?;
        center.push(if value.is_empty() {
            DyadicInterval::point(0.into(), 0)?
        } else {
            value.midpoint(arithmetic)?
        });
    }
    graph.charge(0)?;
    let request = TaylorRequest {
        center,
        domain: crate::root_isolation::copy_row(image)?,
        order,
        precision,
    };
    Ok(Outer::Generated(shared(
        outer.taylor_model(request, graph, arithmetic)?,
    )?))
}
impl TaylorPolynomialModel {
    /// Compose an exact outer program over this model's certified range.
    /// See [`TaylorModel::apply`] for the domain, center and replay contracts.
    pub fn apply(
        &self,
        outer: &ExpressionProgram,
        order: usize,
        graph: &mut ExpressionBudget,
        arithmetic: &mut DyadicBudget,
    ) -> Result<Self, TaylorPolynomialError> {
        let model = model_over_image(
            outer,
            self.range(),
            order,
            self.source.request.precision,
            graph,
            arithmetic,
        )?;
        let mut result = self.clone();
        result.append_model(model, graph, arithmetic)?;
        Ok(result)
    }
    /// Consume this generated model in another certified Taylor map.
    /// See [`TaylorModel::compose`] for domain, remainder and replay contracts.
    /// A failed attempt leaves this model and both source certificates unchanged.
    pub fn compose(
        &self,
        outer: Arc<TaylorModel>,
        graph: &mut ExpressionBudget,
        arithmetic: &mut DyadicBudget,
    ) -> Result<Self, TaylorPolynomialError> {
        graph.charge(0)?;
        let mut model = self.clone();
        model.append_model(Outer::Supplied(outer), graph, arithmetic)?;
        Ok(model)
    }
    /// Borrow the retained outer certificate at a zero-based stage index.
    /// Composition preserves the caller's original certificate. For `apply`
    /// the stage owns the model generated over the preceding image.
    /// Raw maps, joins and out-of-range indices return `None`.
    pub fn model_map(&self, stage: usize) -> Option<&TaylorModel> {
        match &self.history.stages.get(stage)?.kind {
            StageKind::Compose(model) => Some(model.certificate()),
            _ => None,
        }
    }
    /// Generated polynomial graph whose node indices identify `product` evidence.
    /// For raw polynomial stages this is the same definition returned by `maps`.
    /// At a join it expands the appended operand. An absent stage returns `None`.
    pub fn polynomial_map(&self, stage: usize) -> Option<&ExpressionProgram> {
        self.history.stages.get(stage).map(|s| &s.map)
    }
    /// Check containment in every outer slot on a nonempty source domain,
    /// substitute its polynomial, add each certified residual and enclose the
    /// resulting stage. Callers own the tentative stage list until success.
    fn append_model(
        &mut self,
        certificate: Outer,
        graph: &mut ExpressionBudget,
        arithmetic: &mut DyadicBudget,
    ) -> Result<(), TaylorPolynomialError> {
        graph.charge(0)?;
        let outer = certificate.certificate();
        let image = self.range();
        if outer.request.domain.len() != image.len() {
            return Err(TaylorPolynomialError::InputCount {
                expected: image.len(),
                actual: outer.request.domain.len(),
            });
        }
        if !self.is_empty() {
            for (slot, (input, domain)) in image.iter().zip(&outer.request.domain).enumerate() {
                graph.charge(1)?;
                if !input.subset_of(domain, arithmetic)? {
                    return Err(TaylorError::OutsideDomain { slot }.into());
                }
            }
        }
        let outputs = outer.source.definition().outputs.len();
        let map = expansion(outer, None, outputs, graph, arithmetic)?;
        self.append(map, graph, arithmetic)?;
        let mut context = Context {
            source: &self.source,
            shifts: Vec::new(),
            graph,
            arithmetic,
            entries: self.history.stages.len(),
        };
        let stages = &mut Shared::get_mut(&mut self.history)
            .expect("append creates a new stage list")
            .stages;
        let stage = Shared::get_mut(stages.last_mut().expect("appended stage"))
            .expect("new last stage is uniquely owned");
        context.reserve(stage.outputs.len())?;
        for (output, remainder) in stage.outputs.iter_mut().zip(outer.remainder()) {
            let mut terms = context.accumulator(output.terms.len())?;
            for (powers, coefficient) in output.terms.iter() {
                context.insert(&mut terms, powers, coefficient.clone())?;
            }
            let remainder = output.remainder.add(remainder, context.arithmetic)?;
            context.reserve(2)?;
            *output = shared(Value {
                terms: terms.finish()?,
                remainder,
                product: None,
            })?;
        }
        context.reserve(1)?;
        stage.kind = StageKind::Compose(certificate);
        self.update_range(graph, arithmetic)
    }
}

/// Build the exact polynomial graph in the model's declared binding order.
/// Optional rows supply a generated operand's coefficients for a join. Otherwise
/// use the source coefficient requests. Start every output at zero and expand
/// each monomial in shifted variables by binary exponentiation. Graph admission
/// bounds emitted nodes and work. Exact center conversion uses the dyadic budget.
pub(super) fn expansion(
    model: &TaylorModel,
    rows: Option<&[Shared<Value>]>,
    outputs: usize,
    graph: &mut ExpressionBudget,
    arithmetic: &mut DyadicBudget,
) -> Result<ExpressionProgram, TaylorPolynomialError> {
    let source = model.source.definition();
    graph.check_entries(&[source.variables.len(), source.variables.len(), outputs])?;
    graph.charge(source.variables.len())?;
    let mut builder = Builder {
        definition: ExpressionDefinition {
            variables: crate::root_isolation::copy_row(&source.variables)?,
            nodes: Vec::new(),
            outputs: Vec::new(),
        },
        outputs,
        budget: graph,
    };
    let zero = builder.push(ExpressionNode::Constant(Real::zero()))?;
    builder.budget.charge(outputs)?;
    builder.definition.outputs = super::super::filled_row(outputs, zero)?;
    let mut shifts = Memo::Short(graph_row(
        source
            .variables
            .len()
            .min(32)
            .min(builder.budget.remaining_work()),
    )?);
    for (&variable, center) in source.variables.iter().zip(&model.request.center) {
        builder.budget.charge(1)?;
        let input = builder.push(ExpressionNode::Variable(crate::SymbolRef::new(
            variable, None,
        )))?;
        let rational = center.to_rational(arithmetic)?;
        let center = builder.push(ExpressionNode::Constant(Real::from(
            rational.lower().expect("point center").clone(),
        )))?;
        let shifted = builder.push(ExpressionNode::Binary {
            operation: BinaryOperation::Sub,
            left: input,
            right: center,
        })?;
        shifts.insert(variable, shifted)?;
    }
    let mut term = |output: usize,
                    powers: &[(crate::SymbolId, usize)],
                    coefficient: &Real|
     -> Result<(), ExpressionError> {
        builder.budget.charge(1)?;
        let mut value = builder.push(ExpressionNode::Constant(coefficient.clone()))?;
        for &(variable, mut exponent) in powers {
            let mut power = shifts.get(variable).expect("source binding");
            // Exact graph exponentiation; each emitted multiply spends work and
            // will be certified by the existing polynomial remainder engine.
            while exponent != 0 {
                builder.budget.charge(1)?;
                if exponent & 1 != 0 {
                    value = builder.push(ExpressionNode::Binary {
                        operation: BinaryOperation::Mul,
                        left: value,
                        right: power,
                    })?;
                }
                exponent >>= 1;
                if exponent != 0 {
                    power = builder.push(ExpressionNode::Binary {
                        operation: BinaryOperation::Mul,
                        left: power,
                        right: power,
                    })?;
                }
            }
        }
        let left = builder.definition.outputs[output];
        builder.definition.outputs[output] = builder.push(ExpressionNode::Binary {
            operation: BinaryOperation::Add,
            left,
            right: value,
        })?;
        Ok(())
    };
    match rows {
        None => {
            for t in model.terms() {
                let request = &model.requests[t.request];
                term(request.output, &request.powers, &t.coefficient)?;
            }
        }
        Some(rows) => {
            for (output, row) in rows.iter().enumerate() {
                for (powers, coefficient) in row.terms.iter() {
                    term(output, powers, coefficient)?;
                }
            }
        }
    }
    Ok(ExpressionProgram::from_definition(
        builder.definition,
        builder.budget,
    )?)
}
