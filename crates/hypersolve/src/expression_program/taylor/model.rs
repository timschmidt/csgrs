//! Exact centered coefficients with an explicit finite Taylor remainder.
use super::*;
use crate::expression_program::{BinaryOperation, RegularJacobianEnclosure, UnaryOperation};
use crate::expression_program::{graph_row, shared};
use hyperinterval::{DomainCoverage, DyadicBudget, DyadicInterval, SignSet};
use std::collections::HashSet;

/// Reserve an entire row before cloning the initial value. Individual
/// scalar payloads keep their own allocation behavior.
fn filled_row<T: Clone>(length: usize, value: T) -> Result<Vec<T>, ExpressionError> {
    let mut row = graph_row(length)?;
    row.resize(length, value);
    Ok(row)
}

/// Exact center, finite Cartesian domain and requested polynomial degree.
/// Reconstruct the model from this input and its original source for replay.
#[derive(Clone, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct TaylorRequest {
    /// Exact singleton dyadics in the original binding order.
    pub center: Vec<DyadicInterval>,
    /// Cartesian domain in the original binding order, containing the center.
    pub domain: Vec<DyadicInterval>,
    /// Total degree retained in the polynomial; no omitted term is assumed zero.
    pub order: usize,
    /// Outward grid for native enclosure operations, not a final-width bound.
    pub precision: i32,
}
/// How a Taylor model bounds what its polynomial omits.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum TaylorRemainder {
    /// Order n+1 coefficients bounded over the whole domain (the integral form
    /// of the remainder): one term per omitted monomial.
    #[default]
    Lagrange,
    /// Mean-value form, for order-one models only: the deviation of each
    /// regular Jacobian entry over the domain from its exact value at the
    /// center, times the shift of its variable. It reuses the regularity
    /// proof's Jacobian enclosure, so no second-order coefficients are
    /// bounded. It is also of second order in the domain width, usually with
    /// a larger constant.
    MeanValue,
    /// At order one, keep the mean-value remainder when its width for each
    /// output is at most 1/16 of the corresponding polynomial enclosure width.
    /// Otherwise bound the omitted terms too and intersect both remainders per
    /// output. This intersection lies inside the Lagrange bound. The
    /// mean-value-only path can return a wider remainder. Other orders
    /// and variable-free models use the Lagrange form.
    Adaptive,
}
/// One exact coefficient of the centered polynomial.
#[derive(Clone, Debug)]
pub struct TaylorTerm {
    /// Index of the polynomial term’s output and sparse powers.
    request: usize,
    /// Exact normalized partial at the requested center.
    coefficient: Real,
}
impl TaylorTerm {
    /// Index in the model's coefficient-program requests (output and sparse powers).
    pub fn request_index(&self) -> usize {
        self.request
    }
    /// Authoritative exact coefficient, not an enclosure midpoint.
    pub fn coefficient(&self) -> &Real {
        &self.coefficient
    }
}
/// A bounded factor times a centered monomial in one remainder estimate.
/// The term's kind determines which factor and monomial were used.
#[derive(Clone, Debug)]
pub struct TaylorRemainderTerm {
    /// Index of the output and multi-index in the model's coefficient requests.
    request: usize,
    /// Construction used for this contribution to its output's remainder.
    kind: TaylorRemainder,
    /// Normalized omitted partial or first-derivative deviation across the model domain.
    bound: DyadicInterval,
    /// Range of the corresponding product of centered powers, if needed.
    monomial: Option<DyadicInterval>,
    /// Signed product enclosure accumulated for this output and construction.
    contribution: DyadicInterval,
}
impl TaylorRemainderTerm {
    /// Which remainder form this term belongs to: `Lagrange` (an omitted
    /// order n+1 coefficient) or `MeanValue` (a first-order Jacobian entry's
    /// deviation). An adaptive model may hold both; its remainder is then the
    /// intersection of the two sums.
    pub fn kind(&self) -> TaylorRemainder {
        self.kind
    }
    /// Index in the model's coefficient-program requests.
    pub fn request_index(&self) -> usize {
        self.request
    }
    /// For Lagrange terms, enclose the normalized partial D^alpha f / alpha!
    /// throughout the domain. For mean-value terms, enclose the selected
    /// first partial's deviation from its value at the center.
    pub fn coefficient_bound(&self) -> &DyadicInterval {
        &self.bound
    }
    /// Centered monomial range; absent only when a proved zero coefficient suffices.
    pub fn monomial(&self) -> Option<&DyadicInterval> {
        self.monomial.as_ref()
    }
    /// Full signed contribution included in the remainder.
    pub fn contribution(&self) -> &DyadicInterval {
        &self.contribution
    }
}
/// Source-bound centered polynomial with exact coefficients and a certified remainder.
///
/// For each output f and every x in the retained domain, f(x) is in P(x)+R.
/// Lagrange bounds the degree-(n+1) normalized partials on the convex domain.
/// The first-order mean-value construction instead uses the regular Jacobian
/// and the center derivatives. Adaptive construction can retain both sets of
/// contributions and intersect their sums. The current Expr grammar's
/// selected-variable open regularity conditions are analytic; an exhaustive
/// primitive check binds this stronger claim to that grammar. C1 alone is not
/// assumed to imply arbitrary-order Taylor regularity.
///
/// `image` intersects the polynomial-plus-remainder range with the independently
/// certified natural source image. Exact coefficients, all remainder contributions,
/// source regularity, domain and derivative association remain inspectable. Empty
/// products have no coefficient/regularity claim. These reports are not deserialized
/// as proof. Replay the definition and request with [`Self::remainder_form`]
/// through [`ExpressionProgram::taylor_model_with`].
#[derive(Clone, Debug)]
pub struct TaylorModel {
    /// Compiled source retained for identity and coefficient-formula reconstruction.
    source: ExpressionProgram,
    /// Validated center, domain, polynomial order and enclosure grid.
    request: TaylorRequest,
    /// Remainder selection supplied at construction, including on an empty box.
    remainder_form: TaylorRemainder,
    /// Shared list of output-specific normalized partials, including omitted powers.
    requests: Shared<[CoefficientRequest]>,
    /// Full-domain Jacobian and source enclosures on a nonempty box.
    regularity: Option<RegularJacobianEnclosure>,
    /// Centered polynomial coefficients grouped by original output and degree.
    terms: Vec<TaylorTerm>,
    /// Individual signed contributions for each computed remainder form.
    remainder_terms: Vec<TaylorRemainderTerm>,
    /// Whole-domain error enclosure for each output, intersected when both forms were used.
    remainder: Vec<DyadicInterval>,
    /// Polynomial enclosure on the original domain before adding its remainder.
    polynomial_image: Vec<DyadicInterval>,
    /// Polynomial-plus-remainder enclosure intersected with the full-domain source enclosure.
    image: Vec<DyadicInterval>,
    /// True when some original Cartesian interval is empty.
    empty: bool,
}
impl TaylorModel {
    /// Original exact source, including all guards and binding order.
    pub fn source(&self) -> &ExpressionProgram {
        &self.source
    }
    /// Original center, domain, degree and grid.
    pub fn request(&self) -> &TaylorRequest {
        &self.request
    }
    /// Original remainder selection for replay through [`ExpressionProgram::taylor_model_with`].
    /// An adaptive construction retains this choice even if every term uses the same form.
    pub fn remainder_form(&self) -> TaylorRemainder {
        self.remainder_form
    }
    /// Requested normalized partials (output and sparse powers), in term order.
    pub fn coefficient_requests(&self) -> &[CoefficientRequest] {
        &self.requests
    }
    /// Generate the source-bound partial formulas of these requests.
    ///
    /// Construction uses Taylor-mode recurrences and generates these formulas
    /// only when a recurrence is unavailable, so they are not retained. This
    /// replays `ExpressionProgram::coefficients` on the original source.
    pub fn coefficient_program(
        &self,
        graph: &mut ExpressionBudget,
    ) -> Result<CoefficientProgram, TaylorError> {
        self.source.coefficients(&self.requests, graph)
    }
    /// Original regularity/derivative evidence; the exhaustive grammar check supplies analyticity.
    pub fn regularity(&self) -> Option<&RegularJacobianEnclosure> {
        self.regularity.as_ref()
    }
    /// Exact polynomial coefficients, in generation order (including proved zeros).
    pub fn terms(&self) -> &[TaylorTerm] {
        &self.terms
    }
    /// Every retained contribution to the remainder; none is silently discarded.
    pub fn remainder_terms(&self) -> &[TaylorRemainderTerm] {
        &self.remainder_terms
    }
    /// Signed remainder enclosure for each output on the whole original domain.
    pub fn remainder(&self) -> &[DyadicInterval] {
        &self.remainder
    }
    /// Polynomial-only range; this alone is not an enclosure of the source.
    pub fn polynomial_image(&self) -> &[DyadicInterval] {
        &self.polynomial_image
    }
    /// Certified source image, including the full remainder and natural intersection.
    pub fn image(&self) -> &[DyadicInterval] {
        &self.image
    }
    /// Whether the original Cartesian domain is empty; distinguishes empty/unit products.
    pub fn is_empty(&self) -> bool {
        self.empty
    }
    /// Reuse the model on a certified subdomain, retaining the original global remainder.
    /// No extrapolation or new source-regularity assumption is permitted.
    /// Failure to store the shifts or image rows preserves the model for retry.
    pub fn enclose_on(
        &self,
        domain: &[DyadicInterval],
        graph: &mut ExpressionBudget,
        arithmetic: &mut DyadicBudget,
    ) -> Result<Vec<DyadicInterval>, TaylorError> {
        Ok(self.evaluate_on(domain, graph, arithmetic)?.1)
    }
    /// Enclose the polynomial on a subbox, add its full-domain remainder, then
    /// intersect with the stored source range. Reject dimension or containment
    /// errors and disjoint certified enclosures. Empty subboxes yield empty outputs.
    fn evaluate_on(
        &self,
        domain: &[DyadicInterval],
        graph: &mut ExpressionBudget,
        arithmetic: &mut DyadicBudget,
    ) -> Result<(Vec<DyadicInterval>, Vec<DyadicInterval>), TaylorError> {
        graph.charge(0)?;
        let source = self.source.definition();
        if domain.len() != self.request.domain.len() {
            return Err(ExpressionError::BindingCount {
                expected: self.request.domain.len(),
                actual: domain.len(),
            }
            .into());
        }
        graph.check_entries(&[domain.len(), source.outputs.len(), source.outputs.len()])?;
        graph.charge(domain.len())?;
        if domain.iter().any(DyadicInterval::is_empty) {
            graph.charge(
                source
                    .outputs
                    .len()
                    .checked_mul(2)
                    .ok_or(ExpressionError::SizeExhausted)?,
            )?;
            let polynomial = filled_row(source.outputs.len(), DyadicInterval::empty())?;
            let image = filled_row(source.outputs.len(), DyadicInterval::empty())?;
            graph.charge(0)?;
            return Ok((polynomial, image));
        }
        for (slot, (value, original)) in domain.iter().zip(&self.request.domain).enumerate() {
            graph.charge(1)?;
            if !value.subset_of(original, arithmetic)? {
                return Err(TaylorError::OutsideDomain { slot });
            }
        }
        let shifts = shifts(domain, &self.request.center, graph, arithmetic)?;
        graph.charge(source.outputs.len())?;
        let mut polynomial = filled_row(source.outputs.len(), zero()?)?;
        for term in &self.terms {
            graph.charge(1)?;
            let coefficient =
                DyadicInterval::from_real(&term.coefficient, self.request.precision, arithmetic)?;
            let request = &self.requests[term.request];
            let (_, contribution) = contribution(
                &request.powers,
                &coefficient,
                &shifts,
                source,
                self.request.precision,
                graph,
                arithmetic,
            )?;
            polynomial[request.output] =
                polynomial[request.output].add(&contribution, arithmetic)?;
        }
        let regular = self
            .regularity
            .as_ref()
            .expect("nonempty subdomain of a nonempty model");
        let mut image = graph_row(source.outputs.len().min(graph.remaining_work()))?;
        for (output, (value, remainder)) in polynomial.iter().zip(&self.remainder).enumerate() {
            graph.charge(1)?;
            let enclosed = value
                .add(remainder, arithmetic)?
                .intersection(&regular.values()[output], arithmetic)?;
            if enclosed.is_empty() {
                return Err(TaylorError::InconsistentEnclosure { output });
            }
            image.push(enclosed);
        }
        graph.charge(0)?;
        Ok((polynomial, image))
    }
}
impl ExpressionProgram {
    /// Construct an exact-coefficient Taylor model with every remainder contribution.
    ///
    /// Only variables reached by an original output generate its sparse monomials.
    /// Original guards still participate in this dependency analysis and regularity
    /// proof. Each output's requests start with the constant and follow
    /// increasing total degree. Within a degree the expanded symbol lists
    /// are lexicographically ordered by ID. Orders zero through n form the
    /// polynomial and order n+1 bounds the integral remainder. A finite
    /// graph or native arithmetic limit may stop the build.
    /// The graph entry limit applies separately to all coordinate powers in a
    /// dense exponent table, all ordered monomial splits in a convolution table,
    /// and all coefficients retained for reachable source nodes. Repeated
    /// outputs share their node's series. If exact center arithmetic reports
    /// scalar exhaustion or cancellation, construction returns
    /// [`ExpressionError::Scalar`] inside [`TaylorError::Expression`], with
    /// the original source node and scalar cause. Other recurrence refusals
    /// can still use the generated coefficient formulas.
    /// Refusing storage for sparse requests, recurrence tables or result
    /// rows returns [`ExpressionError::StorageUnavailable`] inside
    /// [`TaylorError::Expression`]. It never selects a formula fallback.
    /// Scalar point arithmetic/refinement, scalar payloads and total heap bytes
    /// retain the existing accounting exclusions. There is no persistent failed cache.
    pub fn taylor_model(
        &self,
        request: TaylorRequest,
        graph: &mut ExpressionBudget,
        arithmetic: &mut DyadicBudget,
    ) -> Result<TaylorModel, TaylorError> {
        self.taylor_model_with(request, TaylorRemainder::Lagrange, graph, arithmetic)
    }

    /// [`Self::taylor_model`] with a chosen remainder form.
    ///
    /// With [`TaylorRemainder::MeanValue`] each remainder term is keyed by the
    /// first-order request whose Jacobian entry it bounds; its `bound` is that
    /// entry's deviation from the center coefficient over the domain.
    pub fn taylor_model_with(
        &self,
        request: TaylorRequest,
        remainder_form: TaylorRemainder,
        graph: &mut ExpressionBudget,
        arithmetic: &mut DyadicBudget,
    ) -> Result<TaylorModel, TaylorError> {
        graph.charge(0)?;
        let mean_value = remainder_form == TaylorRemainder::MeanValue;
        if mean_value && request.order != 1 {
            return Err(TaylorError::RemainderOrder {
                order: request.order,
            });
        }
        let source = self.definition();
        let dimensions = source.variables.len();
        let outputs = source.outputs.len();
        if request.domain.len() != dimensions {
            return Err(ExpressionError::BindingCount {
                expected: dimensions,
                actual: request.domain.len(),
            }
            .into());
        }
        if request.center.len() != dimensions {
            return Err(TaylorError::CenterCount {
                expected: dimensions,
                actual: request.center.len(),
            });
        }
        graph.check_entries(&[dimensions, dimensions, outputs])?;
        for (slot, center) in request.center.iter().enumerate() {
            graph.charge(1)?;
            if !center.is_singleton() {
                return Err(TaylorError::NonPointCenter { slot });
            }
        }
        graph.charge(dimensions)?;
        if request.domain.iter().any(DyadicInterval::is_empty) {
            graph.check_entries(&[dimensions, dimensions, outputs, outputs, outputs])?;
            graph.charge(
                outputs
                    .checked_mul(3)
                    .ok_or(ExpressionError::SizeExhausted)?,
            )?;
            let model = TaylorModel {
                source: self.clone(),
                requests: shared_requests(Vec::new())?,
                request,
                remainder_form,
                regularity: None,
                terms: Vec::new(),
                remainder_terms: Vec::new(),
                remainder: filled_row(outputs, DyadicInterval::empty())?,
                polynomial_image: filled_row(outputs, DyadicInterval::empty())?,
                image: filled_row(outputs, DyadicInterval::empty())?,
                empty: true,
            };
            graph.charge(0)?;
            return Ok(model);
        }
        for (slot, (center, domain)) in request.center.iter().zip(&request.domain).enumerate() {
            graph.charge(1)?;
            if !center.subset_of(domain, arithmetic)? {
                return Err(TaylorError::CenterOutsideDomain { slot });
            }
        }
        // Every allowed active primitive is analytic on the open domains checked
        // by enclose_regular (with full-domain guards for powers/division/logs).
        // Exhaustive matches force an explicit proof review when grammar grows.
        for node in &source.nodes {
            graph.charge(1)?;
            match node {
                ExpressionNode::Constant(_) | ExpressionNode::Variable(_) => {}
                ExpressionNode::Unary { operation, .. } => match operation {
                    UnaryOperation::Neg
                    | UnaryOperation::PowI(_)
                    | UnaryOperation::Sqrt
                    | UnaryOperation::Sin
                    | UnaryOperation::Cos
                    | UnaryOperation::Ln
                    | UnaryOperation::Log10
                    | UnaryOperation::Asin
                    | UnaryOperation::Acos
                    | UnaryOperation::Acosh
                    | UnaryOperation::Atanh => {}
                },
                ExpressionNode::Binary { operation, .. } => match operation {
                    BinaryOperation::Add
                    | BinaryOperation::Sub
                    | BinaryOperation::Mul
                    | BinaryOperation::Div => {}
                },
            }
        }
        let mut requests = Vec::new();
        let mut degrees = Vec::new();
        let mut used = HashSet::new();
        let mut powers = 0usize;
        let mut omitted_count = 0;
        for (output, &root) in source.outputs.iter().enumerate() {
            let variables = dependencies(source, root, graph)?;
            for &variable in &variables {
                graph.charge(1)?;
                used.try_reserve(1)?;
                used.insert(variable);
            }
            omitted_count += generate(
                output,
                &variables,
                request.order,
                &mut requests,
                &mut degrees,
                &mut powers,
                graph,
            )?;
        }
        graph.charge(used.len())?;
        let variables = ordered_symbols(used)?;
        let regularity = self.jacobian(&variables, graph)?.enclose_regular(
            &request.domain,
            request.precision,
            graph,
            arithmetic,
        )?;
        // The generated formulas are built only if a recurrence is unavailable.
        let mut program = None;
        let mut center = graph_row(dimensions.min(graph.remaining_work()))?;
        for value in &request.center {
            graph.charge(1)?;
            let rational = value.to_rational(arithmetic)?;
            center.push(Real::from(
                rational.lower().expect("singleton center").clone(),
            ));
        }
        // Exact Taylor-mode recurrences at the center avoid evaluating the
        // swollen generated formulas; those formulas remain the authority
        // for ordinary recurrence refusals. Scalar resource failures retain
        // their source node and terminate construction.
        let exact_degree = if variables.is_empty() {
            0
        } else {
            request.order
        };
        let (mut exact, mut formulas) =
            match recurrence::exact(self, &variables, &center, exact_degree, graph)? {
                Some(exact) => (Some(exact), Vec::new().into_iter()),
                None => {
                    let mut values = formulas_for(&mut program, self, &requests, graph)?
                        .program()
                        .eval_real(&center, graph)?;
                    // Original outputs precede the requested coefficients.
                    values.drain(..outputs);
                    (None, values.into_iter())
                }
            };
        // Without variables the order is irrelevant and may be usize::MAX.
        let last = if variables.is_empty() {
            0
        } else {
            request
                .order
                .checked_add(1)
                .ok_or(TaylorError::DegreeOverflow)?
        };
        // Interval Taylor-mode recurrences avoid the expression swell of
        // repeatedly differentiated partial formulas. Natural evaluation of
        // those formulas remains the bound when a recurrence is unavailable.
        let shifts = shifts(&request.domain, &request.center, graph, arithmetic)?;
        graph.check_entries(&[requests.len(), powers, outputs])?;
        graph.charge(outputs)?;
        let retained = degrees.len() - omitted_count;
        let mut terms = graph_row(retained.min(graph.remaining_work()))?;
        let mut omitted = graph_row(omitted_count.min(graph.remaining_work()))?;
        for (index, degree) in degrees.into_iter().enumerate() {
            graph.charge(1)?;
            let formula = formulas.next();
            if degree <= request.order {
                let coefficient = match &mut exact {
                    Some(exact) => exact.coefficient(&requests[index]).clone(),
                    None => formula.expect("one generated value per request"),
                };
                terms.push(TaylorTerm {
                    request: index,
                    coefficient,
                });
            } else {
                omitted.push(index);
            }
        }
        let mut remainder_terms = Vec::new();
        let mut remainder = filled_row(outputs, zero()?)?;
        let first_order = request.order == 1 && !variables.is_empty();
        let mut lagrange = remainder_form == TaylorRemainder::Lagrange
            || (remainder_form == TaylorRemainder::Adaptive && !first_order);
        if !lagrange {
            // f(x) - f(c) - J(c)(x - c) = (J(xi) - J(c))(x - c) for some xi
            // on the segment, and J(xi) lies in the regular Jacobian enclosure.
            for term in &terms {
                graph.charge(1)?;
                let spec = &requests[term.request];
                let [(variable, 1)] = spec.powers[..] else {
                    continue;
                };
                let column = variables
                    .iter()
                    .position(|&v| v == variable)
                    .expect("first-order request of a used variable");
                let entry = outputs
                    .checked_mul(column + 1)
                    .and_then(|v| v.checked_add(spec.output))
                    .ok_or(ExpressionError::SizeExhausted)?;
                let center =
                    DyadicInterval::from_real(&term.coefficient, request.precision, arithmetic)?;
                let bound = regularity.values()[entry].sub(&center, arithmetic)?;
                let (monomial, contribution) = contribution(
                    &spec.powers,
                    &bound,
                    &shifts,
                    source,
                    request.precision,
                    graph,
                    arithmetic,
                )?;
                remainder[spec.output] = remainder[spec.output].add(&contribution, arithmetic)?;
                remainder_terms.try_reserve(1)?;
                remainder_terms.push(TaylorRemainderTerm {
                    request: term.request,
                    kind: TaylorRemainder::MeanValue,
                    bound,
                    monomial,
                    contribution,
                });
            }
        }
        let mut model = TaylorModel {
            source: self.clone(),
            request,
            requests: shared_requests(requests)?,
            remainder_form,
            regularity: Some(regularity),
            terms,
            remainder_terms,
            remainder,
            polynomial_image: Vec::new(),
            image: Vec::new(),
            empty: false,
        };
        if !lagrange {
            (model.polynomial_image, model.image) =
                model.evaluate_on(&model.request.domain, graph, arithmetic)?;
            if remainder_form == TaylorRemainder::Adaptive {
                // Keep the mean-value form only where it is negligible next to
                // the polynomial's own range; otherwise also bound the omitted
                // terms and keep the intersection of both valid remainders.
                for (rest, range) in model.remainder.iter().zip(&model.polynomial_image) {
                    graph.charge(1)?;
                    let sixteen = DyadicInterval::point(16.into(), 0)?;
                    let scaled = rest.width(arithmetic)?.mul(&sixteen, arithmetic)?;
                    let allowed = zero()?.hull(&range.width(arithmetic)?, arithmetic)?;
                    if !scaled.subset_of(&allowed, arithmetic)? {
                        lagrange = true;
                    }
                }
            }
        }
        if lagrange {
            // Interval Taylor-mode recurrences avoid the expression swell of
            // repeatedly differentiated partial formulas. Natural evaluation of
            // those formulas remains the bound when a recurrence is unavailable.
            let mut partials = match recurrence::bounds(
                self,
                &variables,
                &model.request,
                last,
                graph,
                arithmetic,
            )? {
                Some(recurrence) => Partials::Recurrence(recurrence),
                None => Partials::Natural(
                    formulas_for(&mut program, self, &model.requests, graph)?
                        .program()
                        .eval_dyadic(
                            &model.request.domain,
                            model.request.precision,
                            graph,
                            arithmetic,
                        )?,
                ),
            };
            let mut lagrange_remainder = filled_row(outputs, zero()?)?;
            model
                .remainder_terms
                .try_reserve_exact(omitted.len().min(graph.remaining_work()))?;
            for &index in &omitted {
                graph.charge(1)?;
                let spec = &model.requests[index];
                let bound = match &mut partials {
                    Partials::Recurrence(recurrence) => recurrence.coefficient(spec).clone(),
                    Partials::Natural(bounds) => bounds[outputs + index].clone(),
                };
                let (monomial, contribution) = contribution(
                    &spec.powers,
                    &bound,
                    &shifts,
                    source,
                    model.request.precision,
                    graph,
                    arithmetic,
                )?;
                lagrange_remainder[spec.output] =
                    lagrange_remainder[spec.output].add(&contribution, arithmetic)?;
                model.remainder_terms.push(TaylorRemainderTerm {
                    request: index,
                    kind: TaylorRemainder::Lagrange,
                    bound,
                    monomial,
                    contribution,
                });
            }
            model.remainder = if model
                .remainder_terms
                .iter()
                .any(|t| t.kind == TaylorRemainder::MeanValue)
            {
                // Both forms enclose the same remainder over the whole domain.
                let mut both = graph_row(outputs.min(graph.remaining_work()))?;
                for (output, (mean, integral)) in
                    model.remainder.iter().zip(&lagrange_remainder).enumerate()
                {
                    graph.charge(1)?;
                    let meet = mean.intersection(integral, arithmetic)?;
                    if meet.is_empty() {
                        return Err(TaylorError::InconsistentEnclosure { output });
                    }
                    both.push(meet);
                }
                both
            } else {
                lagrange_remainder
            };
            (model.polynomial_image, model.image) =
                model.evaluate_on(&model.request.domain, graph, arithmetic)?;
        }
        graph.charge(0)?;
        Ok(model)
    }
}
/// How one binding slot of an ODE right-hand side is fed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OdeBinding {
    /// The independent time variable.
    Time,
    /// Feed the identified state lane into this binding slot.
    State(
        /// Zero-based index in the initial-state slice and derivative-output list.
        usize,
    ),
}
impl ExpressionProgram {
    /// Taylor-mode coefficients of solutions of `x' = f(t, x)` over boxes.
    ///
    /// Output `j` of this program is `f_j`; `bindings[i]` feeds binding slot `i`.
    /// The result `x[j][k]`, for `k` in `0..=degree`, encloses `x_j^(k)(tau)/k!`
    /// for every solution with `tau` in `start` and `x(tau)` in `initial`
    /// (`x[j][0]` is `initial[j]`). Each degree comes from the univariate
    /// Taylor-mode recurrence `x_(k+1) = [f(t, x)]_k / (k + 1)` of the same
    /// per-primitive recurrences as `taylor_model`, so no Lie-derivative formulas
    /// are generated. A degree-zero request copies the initial lanes without
    /// evaluating the field. Degree one needs the field values over the boxes,
    /// including finite values at endpoints where a primitive derivative is
    /// singular. Higher degrees require the corresponding recurrences to exist.
    /// The derivative bounds assume a solution exists there.
    ///
    /// An empty time or state interval or an unavailable recurrence yields
    /// `Ok(None)`. A system with zero state lanes on a nonempty time interval
    /// yields zero rows at every order. Shape and resource failures are errors.
    /// The graph entry limit applies to the growing result and to the
    /// per-step tables of binding coefficients, reachable-node coefficients,
    /// exponent coordinates and convolution pairs. Repeated outputs reference
    /// the same node series, while each output lane has its own result row. Step
    /// `k` stores `k(k + 1)/2` pairs. Emitting a result entry consumes work.
    /// Refused binding, recurrence or result storage propagates as
    /// [`ExpressionError::StorageUnavailable`] inside [`TaylorError::Expression`].
    /// Scalar storage and total heap bytes have separate costs. A failed
    /// request publishes no partial table.
    #[allow(clippy::too_many_arguments)]
    pub fn ode_taylor_coefficients(
        &self,
        bindings: &[OdeBinding],
        start: &DyadicInterval,
        initial: &[DyadicInterval],
        degree: usize,
        precision: i32,
        graph: &mut ExpressionBudget,
        arithmetic: &mut DyadicBudget,
    ) -> Result<Option<Vec<Vec<DyadicInterval>>>, TaylorError> {
        graph.charge(0)?;
        let source = self.definition();
        if bindings.len() != source.variables.len() {
            return Err(ExpressionError::BindingCount {
                expected: source.variables.len(),
                actual: bindings.len(),
            }
            .into());
        }
        let shape = |lane| TaylorError::OdeShape {
            outputs: source.outputs.len(),
            state: initial.len(),
            lane,
        };
        if source.outputs.len() != initial.len() {
            return Err(shape(None));
        }
        graph.check_entries(&[bindings.len(), initial.len()])?;
        let mut slots = graph_row(bindings.len().min(graph.remaining_work()))?;
        for binding in bindings {
            graph.charge(1)?;
            slots.push(match *binding {
                OdeBinding::Time => None,
                OdeBinding::State(lane) if lane < initial.len() => Some(lane),
                OdeBinding::State(lane) => return Err(shape(Some(lane))),
            });
        }
        if start.is_empty() {
            return Ok(None);
        }
        for lane in initial {
            graph.charge(1)?;
            if lane.is_empty() {
                return Ok(None);
            }
        }
        let result = recurrence::ode(
            self, &slots, start, initial, degree, precision, graph, arithmetic,
        )?;
        graph.charge(0)?;
        Ok(result)
    }
}
/// Build generated partials on first use and reuse them within this model construction.
fn formulas_for<'a>(
    program: &'a mut Option<CoefficientProgram>,
    source: &ExpressionProgram,
    requests: &[CoefficientRequest],
    graph: &mut ExpressionBudget,
) -> Result<&'a CoefficientProgram, TaylorError> {
    if program.is_none() {
        *program = Some(source.coefficients(requests, graph)?);
    }
    Ok(program.as_ref().expect("generated above"))
}
/// Storage for the chosen whole-domain estimate of the omitted normalized partials.
enum Partials {
    /// Dense series indexed by output and exponent vector.
    Recurrence(
        /// Coefficients enclosed by interval Taylor arithmetic throughout the box.
        recurrence::Bounds<DyadicInterval>,
    ),
    /// Natural evaluation of every coefficient-program output, originals first.
    Natural(
        /// Guarded source images followed by the generated partial-formula images in request order.
        Vec<DyadicInterval>,
    ),
}
/// Create the exact dyadic zero used to initialize output sums.
fn zero() -> Result<DyadicInterval, hyperinterval::IntervalError> {
    DyadicInterval::point(0.into(), 0)
}
/// Subtract the matching singleton center from each already dimension-checked domain interval.
fn shifts(
    domain: &[DyadicInterval],
    center: &[DyadicInterval],
    graph: &mut ExpressionBudget,
    arithmetic: &mut DyadicBudget,
) -> Result<Vec<DyadicInterval>, TaylorError> {
    graph.check_entries(&[domain.len()])?;
    let mut result = graph_row(domain.len().min(graph.remaining_work()))?;
    for (value, center) in domain.iter().zip(center) {
        graph.charge(1)?;
        result.push(value.sub(center, arithmetic)?);
    }
    Ok(result)
}
/// Bound a sparse centered monomial and its signed product. A proved zero factor gives exact zero without forming the monomial.
fn contribution(
    powers: &[(SymbolId, usize)],
    coefficient: &DyadicInterval,
    shifts: &[DyadicInterval],
    source: &ExpressionDefinition,
    precision: i32,
    graph: &mut ExpressionBudget,
    arithmetic: &mut DyadicBudget,
) -> Result<(Option<DyadicInterval>, DyadicInterval), TaylorError> {
    if coefficient.signs() == SignSet::Zero {
        return Ok((None, zero()?));
    }
    let mut monomial = DyadicInterval::point(1.into(), 0)?;
    for &(variable, exponent) in powers {
        graph.charge(source.variables.len())?;
        let slot = source
            .variables
            .iter()
            .position(|&v| v == variable)
            .expect("validated sparse variable");
        let power = monomial_power(&shifts[slot], exponent, precision, arithmetic)?
            .ok_or(TaylorError::MonomialDomain { variable, exponent })?;
        monomial = monomial.mul(&power, arithmetic)?;
    }
    let contribution = coefficient.mul(&monomial, arithmetic)?;
    Ok((Some(monomial), contribution))
}
/// Use the bounded exact-power shortcut when applicable, otherwise enclose via general rational power.
fn monomial_power(
    shift: &DyadicInterval,
    exponent: usize,
    precision: i32,
    arithmetic: &mut DyadicBudget,
) -> Result<Option<DyadicInterval>, TaylorError> {
    if let Ok(power @ 1..) = u32::try_from(exponent)
        && let Some(range) =
            crate::expression_program::dyadic::positive_power(shift, power, precision, arithmetic)?
    {
        return Ok(Some(range));
    }
    general_monomial_power(shift, exponent, precision, arithmetic)
}
/// Use the interval rational-power implementation and require complete domain coverage and a finite hull.
fn general_monomial_power(
    shift: &DyadicInterval,
    exponent: usize,
    precision: i32,
    arithmetic: &mut DyadicBudget,
) -> Result<Option<DyadicInterval>, TaylorError> {
    let image = shift.pow_rational(
        &BigInt::from(exponent),
        &BigInt::from(1),
        precision,
        arithmetic,
    )?;
    if image.domain != DomainCoverage::Complete {
        return Ok(None);
    }
    Ok(Some(
        image.range.hull(arithmetic)?.finite_range(arithmetic)?,
    ))
}
/// Restore canonical axis order before enumerating powers or Jacobian columns.
fn ordered_symbols(used: HashSet<SymbolId>) -> Result<Vec<SymbolId>, ExpressionError> {
    let mut symbols = graph_row(used.len())?;
    symbols.extend(used);
    symbols.sort_unstable();
    Ok(symbols)
}

/// Collect sorted distinct variable identifiers reachable from the validated output root.
fn dependencies(
    source: &ExpressionDefinition,
    root: usize,
    graph: &mut ExpressionBudget,
) -> Result<Vec<SymbolId>, ExpressionError> {
    graph.check_entries(&[source.nodes.len(), 1])?;
    graph.charge(source.nodes.len() + 1)?;
    let mut seen = filled_row(source.nodes.len(), false)?;
    let mut tasks = graph_row(1)?;
    tasks.push(root);
    let mut variables = HashSet::new();
    while let Some(index) = tasks.pop() {
        graph.charge(1)?;
        if seen[index] {
            continue;
        }
        seen[index] = true;
        let node = &source.nodes[index];
        if let ExpressionNode::Variable(reference) = node {
            graph.check_entries(&[seen.len(), tasks.len(), variables.len(), 1])?;
            graph.charge(1)?;
            variables.try_reserve(1)?;
            variables.insert(reference.id);
        }
        let inputs = node.inputs();
        let count = inputs.iter().flatten().count();
        graph.check_entries(&[seen.len(), tasks.len(), variables.len(), count])?;
        graph.charge(count)?;
        tasks.try_reserve(count)?;
        if let Some(right) = inputs[1] {
            tasks.push(right);
        }
        if let Some(left) = inputs[0] {
            tasks.push(left);
        }
    }
    graph.charge(variables.len())?;
    ordered_symbols(variables)
}
/// Append powers in total-degree order and return the number of omitted
/// terms. A constant output needs only its zero-degree request.
fn generate(
    output: usize,
    variables: &[SymbolId],
    order: usize,
    requests: &mut Vec<CoefficientRequest>,
    degrees: &mut Vec<usize>,
    powers: &mut usize,
    graph: &mut ExpressionBudget,
) -> Result<usize, TaylorError> {
    graph.check_entries(&[requests.len(), degrees.len(), *powers, 3])?;
    graph.charge(3)?;
    let mut frontier = requests.len()..requests.len() + 1;
    requests.try_reserve(1)?;
    degrees.try_reserve(1)?;
    requests.push(CoefficientRequest {
        output,
        powers: Vec::new(),
    });
    degrees.push(0);
    if variables.is_empty() {
        return Ok(0);
    }
    let last = order.checked_add(1).ok_or(TaylorError::DegreeOverflow)?;
    for degree in 1..=last {
        // Each degree occupies one contiguous range. Account for its
        // logical frontier even though no separate index vector is needed.
        let next = requests.len();
        for parent in frontier.clone() {
            let lower = requests[parent].powers.last().map(|&(v, _)| v);
            for &variable in variables {
                graph.charge(1)?;
                if lower.is_some_and(|lower| variable < lower) {
                    continue;
                }
                let grow = usize::from(lower != Some(variable));
                let length = requests[parent]
                    .powers
                    .len()
                    .checked_add(grow)
                    .ok_or(ExpressionError::SizeExhausted)?;
                let total = powers
                    .checked_add(length)
                    .ok_or(ExpressionError::SizeExhausted)?;
                graph.check_entries(&[
                    requests.len(),
                    degrees.len(),
                    total,
                    frontier.len(),
                    requests.len() - next,
                    3,
                ])?;
                graph.charge(
                    length
                        .checked_add(3)
                        .ok_or(ExpressionError::SizeExhausted)?,
                )?;
                let mut monomial = graph_row(length)?;
                monomial.extend_from_slice(&requests[parent].powers);
                if grow == 0 {
                    monomial.last_mut().expect("last variable").1 += 1;
                } else {
                    monomial.push((variable, 1));
                }
                requests.try_reserve(1)?;
                degrees.try_reserve(1)?;
                requests.push(CoefficientRequest {
                    output,
                    powers: monomial,
                });
                degrees.push(degree);
                *powers = total;
            }
        }
        frontier = next..requests.len();
    }
    Ok(frontier.len())
}

mod recurrence;

#[cfg(feature = "taylor-affine")]
mod affine;
#[cfg(feature = "taylor-affine")]
/// Budget and domain errors remain available through the underlying Taylor diagnostic.
///
pub use affine::TaylorAffineError;
#[cfg(feature = "taylor-affine")]
/// The declared input count is meaningful even for a map with no rows.
///
pub use affine::TaylorAffineMap;
#[cfg(feature = "taylor-affine")]
/// Shared residual weights preserve exact cancellation under subsequent maps.
///
pub use affine::TaylorAffineModel;
#[cfg(feature = "taylor-affine")]
/// The empty flag describes the input product even when no rows are requested.
///
pub use affine::TaylorAffineRange;
#[cfg(feature = "taylor-affine")]
/// Coefficients and offset are data to validate when applying the map.
///
pub use affine::TaylorAffineRow;
#[cfg(feature = "taylor-affine")]
/// The monomial's powers identify the term across all outputs.
///
pub use affine::TaylorAffineTerm;

#[cfg(feature = "taylor-polynomial")]
mod polynomial;
#[cfg(feature = "taylor-polynomial")]
/// The polynomial and affine paths use a single representation of empty products.
///
pub use affine::TaylorAffineRange as TaylorRange;
#[cfg(feature = "taylor-polynomial")]
/// A failed transformation leaves the original model available for retry.
///
pub use polynomial::TaylorPolynomialError;
#[cfg(feature = "taylor-polynomial")]
/// The domain and expansion center come from the retained source certificate.
///
pub use polynomial::TaylorPolynomialModel;
#[cfg(feature = "taylor-polynomial")]
/// The exact discarded coefficients remain available alongside the interval estimate.
///
pub use polynomial::TaylorPolynomialProduct;
#[cfg(feature = "taylor-polynomial")]
/// A stored coefficient can vanish without removing its key.
///
pub use polynomial::TaylorPolynomialTerms;

#[cfg(feature = "taylor-noise")]
/// Variation bounds rank monomials for retention across all rows.
///
pub use affine::TaylorNoiseColumn;
#[cfg(feature = "taylor-noise")]
/// Independent ranging is confined to enclosure evaluation.
///
pub use affine::TaylorNoiseModel;
#[cfg(feature = "taylor-combination")]
/// Parameter matching uses symbol identity across the two source graphs.
///
pub use polynomial::TaylorOperand;

#[cfg(test)]
/// Differential checks for the budgeted centered-monomial power shortcut.
mod tests {
    use super::*;

    #[test]
    /// Check equality of both power routes for 26,600 signed-interval, exponent and grid combinations.
    fn integer_monomial_power_equals_the_general_rational_power_image() {
        let mut budget = DyadicBudget::new(16_384, 1_000_000_000);
        let mut checked = 0;
        for scale in [-12, -3, 0, 2] {
            for lower in -9_i64..=9 {
                for upper in lower..=9 {
                    let shift = DyadicInterval::new(lower.into(), upper.into(), scale).unwrap();
                    for exponent in 1..=7 {
                        for precision in [-64, -8, -2, 0, 3] {
                            let fast =
                                monomial_power(&shift, exponent, precision, &mut budget).unwrap();
                            let general =
                                general_monomial_power(&shift, exponent, precision, &mut budget)
                                    .unwrap();
                            assert_eq!(fast, general, "{shift:?}^{exponent} on 2^{precision}");
                            checked += 1;
                        }
                    }
                }
            }
        }
        assert_eq!(checked, 4 * 190 * 7 * 5);
    }

    /// A positive power can need a finer exponent than its final enclosure.
    /// The declined exact shortcut leaves the full arithmetic budget for directed rounding.
    #[test]
    fn subgrid_monomial_uses_the_general_power_budget_once() {
        let shift = DyadicInterval::new((-3).into(), 1.into(), i32::MIN).unwrap();
        let mut fast = DyadicBudget::new(256, 1_000_000);
        let mut general = fast.clone();
        let expected = DyadicInterval::new((-1).into(), 1.into(), i32::MIN).unwrap();
        assert_eq!(
            monomial_power(&shift, 3, i32::MIN, &mut fast)
                .unwrap()
                .unwrap(),
            expected
        );
        assert_eq!(
            general_monomial_power(&shift, 3, i32::MIN, &mut general)
                .unwrap()
                .unwrap(),
            expected
        );
        assert_eq!(fast.remaining_work(), general.remaining_work());
    }

    #[test]
    /// Verify that an over-budget exact-power shortcut yields to the general route with the same remaining work.
    fn oversized_exact_powers_keep_the_general_path() {
        // 2^40 + 1 needs 41 bits; its seventh power needs 287 > 256.
        let shift = DyadicInterval::new(1.into(), ((1_i64 << 40) + 1).into(), 0).unwrap();
        let mut budget = DyadicBudget::new(256, 1_000_000_000);
        assert_eq!(
            crate::expression_program::dyadic::positive_power(&shift, 7, -8, &mut budget).unwrap(),
            None
        );
        let mut fast = DyadicBudget::new(256, 1_000_000_000);
        let mut general = DyadicBudget::new(256, 1_000_000_000);
        assert_eq!(
            monomial_power(&shift, 7, -8, &mut fast).map_err(|e| format!("{e:?}")),
            general_monomial_power(&shift, 7, -8, &mut general).map_err(|e| format!("{e:?}"))
        );
        assert_eq!(fast.remaining_work(), general.remaining_work());
    }
}
