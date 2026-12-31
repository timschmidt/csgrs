//! Enclose retained stages in order without recursing into joined operands.
use super::*;
use std::borrow::Cow;

/// State of one generated operand, suspended while a child computes the
/// independent enclosure needed to refine the appended rows.
struct Query<'a> {
    /// Source certificate and retained stages under evaluation.
    model: &'a TaylorPolynomialModel,
    #[cfg(feature = "taylor-combination")]
    /// Borrow the root box. A child owns the projection into its symbol order.
    domain: Cow<'a, [DyadicInterval]>,
    /// The validated parameter product can be empty even with no outputs.
    empty: bool,
    /// Query intervals relative to this model's center.
    shifts: Vec<DyadicInterval>,
    /// Certified prefix, including the receiving rows during a pending join.
    rows: Vec<DyadicInterval>,
    /// Index after the last started stage. A suspended join is at `next - 1`.
    next: usize,
}

impl<'a> Query<'a> {
    /// Validate and enclose the source before consuming even a constant map.
    fn start(
        model: &'a TaylorPolynomialModel,
        domain: Cow<'a, [DyadicInterval]>,
        graph: &mut ExpressionBudget,
        arithmetic: &mut DyadicBudget,
    ) -> Result<Self, TaylorPolynomialError> {
        let rows = model.source.enclose_on(&domain, graph, arithmetic)?;
        graph.charge(domain.len())?;
        let empty = domain.iter().any(DyadicInterval::is_empty);
        let shifts = if empty {
            Vec::new()
        } else {
            super::super::shifts(&domain, &model.source.request.center, graph, arithmetic)?
        };
        Ok(Self {
            model,
            #[cfg(feature = "taylor-combination")]
            domain,
            empty,
            shifts,
            rows,
            next: 0,
        })
    }

    /// Evaluate the original outer model or raw polynomial map independently
    /// of the centered coefficients. Composition already proved full-domain
    /// inclusion, so intersect query bounds with the outer domain first.
    fn evaluate_map(
        &self,
        stage: &Stage,
        graph: &mut ExpressionBudget,
        arithmetic: &mut DyadicBudget,
    ) -> Result<Vec<DyadicInterval>, TaylorPolynomialError> {
        #[cfg(feature = "taylor-composition")]
        if let StageKind::Compose(outer) = &stage.kind {
            let model = outer.certificate();
            graph.check_entries(&[
                self.shifts.len(),
                self.rows.len(),
                stage.map.definition().outputs.len(),
                self.rows.len(),
            ])?;
            let mut inputs = graph_row(self.rows.len().min(graph.remaining_work()))?;
            for (slot, (input, domain)) in self.rows.iter().zip(&model.request.domain).enumerate() {
                graph.charge(1)?;
                let input = input.intersection(domain, arithmetic)?;
                if input.is_empty() {
                    return Err(TaylorError::InconsistentEnclosure { output: slot }.into());
                }
                inputs.push(input);
            }
            return Ok(model.source.eval_dyadic(
                &inputs,
                model.request.precision,
                graph,
                arithmetic,
            )?);
        }
        Ok(stage.map.eval_dyadic(
            &self.rows,
            self.model.source.request.precision,
            graph,
            arithmetic,
        )?)
    }

    /// Intersect each transported polynomial plus its original full residual
    /// with the independent result. A join preserves all preceding rows.
    fn refine(
        &mut self,
        stage: &Stage,
        independent: Vec<DyadicInterval>,
        graph: &mut ExpressionBudget,
        arithmetic: &mut DyadicBudget,
    ) -> Result<(), TaylorPolynomialError> {
        self.rows
            .try_reserve_exact(independent.len().min(graph.remaining_work()))?;
        for (value, natural) in stage.outputs[self.rows.len()..].iter().zip(independent) {
            graph.charge(1)?;
            let polynomial = bound(
                &value.terms,
                &self.shifts,
                &self.model.source,
                graph,
                arithmetic,
            )?;
            let enclosed = polynomial
                .add(&value.remainder, arithmetic)?
                .intersection(&natural, arithmetic)?;
            if enclosed.is_empty() {
                return Err(TaylorError::InconsistentEnclosure {
                    output: self.rows.len(),
                }
                .into());
            }
            self.rows.push(enclosed);
        }
        Ok(())
    }
}

impl TaylorPolynomialModel {
    /// Enclose a certified subdomain using retained global residuals and grids.
    /// The source domain is validated even for constant or zero-output maps.
    /// Nested joins use one suspended query per active generated operand.
    /// The graph entry limit checks this depth separately from each stage's
    /// tables. Shared paths spend work on each visit. Neither check bounds
    /// total heap bytes across frames. Refused query storage returns
    /// [`ExpressionError::StorageUnavailable`] through [`TaylorError::Expression`].
    /// Failure leaves the complete history available for retry.
    pub fn enclose_on(
        &self,
        domain: &[DyadicInterval],
        graph: &mut ExpressionBudget,
        arithmetic: &mut DyadicBudget,
    ) -> Result<TaylorRange, TaylorPolynomialError> {
        let mut query = Query::start(self, Cow::Borrowed(domain), graph, arithmetic)?;
        #[cfg(feature = "taylor-combination")]
        let (mut root, mut parents) = (None, Vec::<Query<'_>>::new());
        loop {
            let Some(stage) = query.model.history.stages.get(query.next) else {
                graph.charge(0)?;
                #[cfg(feature = "taylor-combination")]
                if let Some(parent) = parents.pop().or_else(|| root.take()) {
                    let join = &parent.model.history.stages[parent.next - 1];
                    let rows = query.rows;
                    query = parent;
                    query.refine(join, rows, graph, arithmetic)?;
                    continue;
                }
                return Ok(TaylorRange::new(query.rows, query.empty));
            };
            graph.charge(1)?;
            query.next += 1;
            let outputs = stage.map.definition().outputs.len();
            // The sum was checked when the join was built. Even on an empty
            // box the expansion graph has one output per appended row.
            #[cfg(feature = "taylor-combination")]
            let outputs = if matches!(stage.kind, StageKind::Join { .. }) {
                query.rows.len() + outputs
            } else {
                outputs
            };
            graph.check_entries(&[query.shifts.len(), query.rows.len(), outputs, outputs])?;
            if query.empty {
                graph.charge(outputs)?;
                query.rows = super::super::filled_row(outputs, DyadicInterval::empty())?;
                continue;
            }
            #[cfg(feature = "taylor-combination")]
            if let StageKind::Join { operand, slots } = &stage.kind {
                graph.check_entries(&[slots.len(), outputs])?;
                graph.charge(slots.len())?;
                let mut projected = graph_row(slots.len())?;
                projected.extend(slots.iter().map(|&s| query.domain[s].clone()));
                let natural = match operand {
                    TaylorOperand::Model(model) => {
                        model.enclose_on(&projected, graph, arithmetic)?
                    }
                    TaylorOperand::Polynomial(model) => {
                        // Keep the first suspension inline for a single nested join.
                        if root.is_some() {
                            graph.check_entries(&[parents.len(), 2])?;
                            parents.try_reserve(1)?;
                            parents.push(query);
                        } else {
                            graph.check_entries(&[1])?;
                            root = Some(query);
                        }
                        query = Query::start(model, Cow::Owned(projected), graph, arithmetic)?;
                        continue;
                    }
                };
                drop(projected);
                query.refine(stage, natural, graph, arithmetic)?;
                continue;
            }
            let natural = query.evaluate_map(stage, graph, arithmetic)?;
            // Reuse a same-width row without retaining excess capacity when
            // a map projects a wide input down to a few outputs.
            if query.rows.capacity() > outputs {
                query.rows = Vec::new();
            } else {
                query.rows.clear();
            }
            query.refine(stage, natural, graph, arithmetic)?;
        }
    }
}
