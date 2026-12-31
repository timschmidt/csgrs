//! Taylor-mode recurrences for centered coefficients and remainder bounds.
//!
//! Every node becomes a dense truncated series whose coefficients are the
//! normalized partials D^alpha g(xi) / alpha! of that node. Variables are
//! X_i + h_i. The same exact Taylor-arithmetic recurrence of each analytic
//! primitive runs over two arithmetics:
//!
//! - outward dyadic intervals over the domain box, where degree zero is the
//!   primitive's certified interval image of the operand's degree-zero
//!   enclosure, so inclusion monotonicity keeps every coefficient sound for
//!   each xi in the box separately;
//! - exact Hyperreal values at the center, where every coefficient is the
//!   exact normalized partial itself.
//!
//! The recurrences only reuse lower degrees, so repeated symbolic
//! differentiation and its expression swell do not occur. An operand outside
//! a primitive's certified domain, a divisor or square-root enclosure meeting
//! zero, or an unresolved scalar domain can make a recurrence unavailable.
//! The caller can then use generated partial formulas. Scalar exhaustion and
//! cancellation stop exact evaluation at the source node that observed them.
use super::*;
use crate::expression_program::dyadic::unary_image;
use crate::{integer_interpolation::array_row, root_isolation::copy_row};
use hyperinterval::IntervalError;
use hyperreal::Problem;
use std::ops::Range;

/// Every normalized partial up to one total degree, per output.
pub(super) struct Bounds<V> {
    /// Layout shared by all output series.
    indices: Indices,
    /// One dense series handle per requested output. Repeated roots share the same series.
    outputs: Vec<Shared<Vec<V>>>,
    /// Order of differentiation axes used by the dense exponent vectors.
    variables: Vec<SymbolId>,
    /// Reusable dense key for converting one canonical sparse request.
    key: Vec<usize>,
}
impl<V> Bounds<V> {
    /// The requested normalized partial (an enclosure on the whole domain box,
    /// or the exact value at the center). The request must name an existing
    /// output and variables and degree present in this table.
    pub(super) fn coefficient(&mut self, request: &CoefficientRequest) -> &V {
        self.key.fill(0);
        for &(variable, power) in &request.powers {
            let slot = self
                .variables
                .iter()
                .position(|&v| v == variable)
                .expect("used variable");
            self.key[slot] = power;
        }
        &self.outputs[request.output][self.indices.slot(&self.key)]
    }
}

/// Dense multi-indices of total degree at most the bound degree, by degree.
struct Indices {
    /// Coordinate powers for each coefficient, ordered by total degree with the constant first.
    exponents: Vec<Vec<usize>>,
    /// Within each total degree, powers are in descending lexicographic order.
    degrees: Vec<Range<usize>>,
    /// For each exponent vector α, store the positions of every pair β and α − β with β ≤ α.
    pairs: Vec<Vec<(usize, usize)>>,
}
impl Indices {
    /// Enumerate monomials through the requested degree and precompute their convolution pairs.
    /// Each dense coordinate power counts toward the exponent table limit.
    /// Ordered pairs have a separate table limit. Both share the work budget.
    fn new(dimensions: usize, degree: usize, graph: &mut ExpressionBudget) -> Result<Self, Stop> {
        graph.check_entries(&[dimensions])?;
        let mut stored_powers = dimensions;
        let mut exponents = array_row([filled_row(dimensions, 0usize)?])?;
        let mut degrees = graph_row(1)?;
        degrees.push(0..1);
        for _ in 0..degree {
            if dimensions == 0 {
                break;
            }
            let start = exponents.len();
            // Append axes in increasing order, never below the parent's last
            // axis. Every child has a unique parent (remove its last axis).
            // This orders axis lists lexicographically, hence power vectors
            // in reverse lexicographic order within each fixed degree.
            for parent in degrees.last().expect("constant degree").clone() {
                let lowest = exponents[parent].iter().rposition(|&e| e > 0).unwrap_or(0);
                for slot in lowest..dimensions {
                    graph.check_entries(&[stored_powers, dimensions])?;
                    graph.charge(dimensions)?;
                    stored_powers += dimensions;
                    let mut child = copy_row(&exponents[parent])?;
                    child[slot] += 1;
                    exponents.try_reserve(1)?;
                    exponents.push(child);
                }
            }
            degrees.try_reserve(1)?;
            degrees.push(start..exponents.len());
        }
        // Keep one indexing charge per monomial before enumerating pairs.
        for _ in &exponents {
            graph.charge(1)?;
        }
        let mut table = Self {
            pairs: graph_row(exponents.len())?,
            exponents,
            degrees,
        };
        let mut retained_pairs = 0;
        let mut beta = filled_row(dimensions, 0usize)?;
        let mut gamma = filled_row(dimensions, 0usize)?;
        for alpha in &table.exponents {
            let mut list = Vec::new();
            beta.fill(0);
            loop {
                graph.check_entries(&[list.len(), dimensions])?;
                graph.check_entries(&[retained_pairs, 1])?;
                graph.charge(dimensions.max(1))?;
                for ((g, a), b) in gamma.iter_mut().zip(alpha).zip(&beta) {
                    *g = a - b;
                }
                list.try_reserve(1)?;
                list.push((table.slot(&beta), table.slot(&gamma)));
                retained_pairs += 1;
                let Some(slot) = (0..dimensions).find(|&slot| beta[slot] < alpha[slot]) else {
                    break;
                };
                beta[slot] += 1;
                beta[..slot].fill(0);
            }
            table.pairs.push(list);
        }
        Ok(table)
    }
    /// Locate an admitted multi-index without copying its powers into a second map.
    fn slot(&self, powers: &[usize]) -> usize {
        let degree: usize = powers.iter().sum();
        let band = self.degrees[degree].clone();
        band.start
            + self.exponents[band]
                .binary_search_by(|row| powers.cmp(row))
                .expect("all powers through the requested degree")
    }
    /// Number of coefficients in one series, including the constant.
    fn len(&self) -> usize {
        self.exponents.len()
    }
    /// First positive exponent coordinate of a nonconstant multi-index.
    fn axis(&self, alpha: usize) -> usize {
        self.exponents[alpha]
            .iter()
            .position(|&e| e > 0)
            .expect("nonconstant index")
    }
}

/// Internal exit from coefficient evaluation. Callers may have an alternative formula path.
enum Stop {
    /// A domain, divisor or scalar operation prevents using this recurrence.
    Unavailable,
    /// Propagate the original diagnostic to the public operation.
    Error(
        /// Expression or interval diagnostic, including an attributed scalar interruption.
        TaylorError,
    ),
}
impl From<IntervalError> for Stop {
    /// Treat a domain or branch obstruction as unavailable and preserve other interval failures.
    fn from(error: IntervalError) -> Self {
        match error {
            IntervalError::ContainsZero
            | IntervalError::EmptyDomain
            | IntervalError::Pole
            | IntervalError::UnsupportedBranch => Self::Unavailable,
            error => Self::Error(error.into()),
        }
    }
}
impl From<TryReserveError> for Stop {
    /// Refused table storage must stop construction even if a formula exists.
    fn from(error: TryReserveError) -> Self {
        ExpressionError::from(error).into()
    }
}
impl From<ExpressionError> for Stop {
    /// Keep the graph failure, including exhaustion and cancellation.
    fn from(error: ExpressionError) -> Self {
        Self::Error(error.into())
    }
}

/// Dense coefficient vector in the chosen scalar arithmetic.
type Series<F> = Vec<<F as Field>::Value>;
/// Fallible binary coefficient operation applied lane by lane to equally shaped series.
type Operation<F> =
    fn(&mut F, &<F as Field>::Value, &<F as Field>::Value) -> Result<<F as Field>::Value, Stop>;

/// Coefficient arithmetic of one recurrence instance.
trait Field {
    /// One normalized coefficient, exact at the center or outwardly enclosed on a box.
    type Value: Clone;
    /// Borrow the shared structural work and stage-size budget.
    fn graph(&mut self) -> &mut ExpressionBudget;
    /// Identify the reachable source node before its coefficient operations.
    /// The exact backend uses this index when a scalar operation stops.
    fn enter_node(&mut self, _index: usize) {}
    /// Lift an arbitrary integer, including a generalized binomial coefficient.
    fn integer(&mut self, value: BigInt) -> Result<Self::Value, Stop>;
    /// Lift a source scalar into the arithmetic at the configured precision.
    fn real(&mut self, value: &Real) -> Result<Self::Value, Stop>;
    /// Return true only for a proved zero whose convolution products can be skipped.
    fn is_zero(value: &Self::Value) -> bool;
    /// Accumulate two coefficient values.
    fn add(&mut self, left: &Self::Value, right: &Self::Value) -> Result<Self::Value, Stop>;
    /// Subtract the second coefficient from the first.
    fn sub(&mut self, left: &Self::Value, right: &Self::Value) -> Result<Self::Value, Stop>;
    /// Form the product entering a convolution.
    fn mul(&mut self, left: &Self::Value, right: &Self::Value) -> Result<Self::Value, Stop>;
    /// Divide by a coefficient when its domain permits.
    fn div(&mut self, left: &Self::Value, right: &Self::Value) -> Result<Self::Value, Stop>;
    /// Reverse a coefficient’s sign.
    fn neg(&mut self, value: &Self::Value) -> Result<Self::Value, Stop>;
    /// Rounding after an accumulated sum; exact arithmetic keeps the value.
    fn tidy(&mut self, value: Self::Value) -> Result<Self::Value, Stop>;
    /// The primitive's own image, which also enforces its domain guard.
    fn image(
        &mut self,
        operation: UnaryOperation,
        value: &Self::Value,
    ) -> Result<Self::Value, Stop>;
    /// Obtain the positive denominator used in base-ten logarithmic derivatives.
    fn ln10(&mut self) -> Result<Self::Value, Stop>;
}

/// Coefficient arithmetic enclosing all base points of the requested box.
struct Interval<'a> {
    /// Binary exponent used for enclosure and regridding.
    precision: i32,
    /// Cumulative structural budget shared with the caller.
    graph: &'a mut ExpressionBudget,
    /// Dyadic bit and work budget shared by scalar operations.
    arithmetic: &'a mut DyadicBudget,
}
impl Field for Interval<'_> {
    /// Scalar representation for one coefficient in this backend.
    type Value = DyadicInterval;
    /// Reuse the enclosing operation’s structural budget.
    fn graph(&mut self) -> &mut ExpressionBudget {
        self.graph
    }
    /// Make an exact singleton dyadic at scale zero.
    fn integer(&mut self, value: BigInt) -> Result<DyadicInterval, Stop> {
        Ok(DyadicInterval::point(value, 0)?)
    }
    /// Enclose the source real on the configured grid.
    fn real(&mut self, value: &Real) -> Result<DyadicInterval, Stop> {
        Ok(DyadicInterval::from_real(
            value,
            self.precision,
            self.arithmetic,
        )?)
    }
    /// Test whether the interval’s only sign is zero.
    fn is_zero(value: &DyadicInterval) -> bool {
        value.signs() == SignSet::Zero
    }
    /// Add the two dyadic enclosures under the shared budget.
    fn add(
        &mut self,
        left: &DyadicInterval,
        right: &DyadicInterval,
    ) -> Result<DyadicInterval, Stop> {
        Ok(left.add(right, self.arithmetic)?)
    }
    /// Enclose all left-minus-right differences.
    fn sub(
        &mut self,
        left: &DyadicInterval,
        right: &DyadicInterval,
    ) -> Result<DyadicInterval, Stop> {
        Ok(left.sub(right, self.arithmetic)?)
    }
    /// Enclose all products of the operand intervals.
    fn mul(
        &mut self,
        left: &DyadicInterval,
        right: &DyadicInterval,
    ) -> Result<DyadicInterval, Stop> {
        Ok(left.mul(right, self.arithmetic)?)
    }
    /// Divide on the requested grid, requiring a denominator separated from zero.
    fn div(
        &mut self,
        left: &DyadicInterval,
        right: &DyadicInterval,
    ) -> Result<DyadicInterval, Stop> {
        Ok(left.div(right, self.precision, self.arithmetic)?)
    }
    /// Negate and reverse interval endpoints.
    fn neg(&mut self, value: &DyadicInterval) -> Result<DyadicInterval, Stop> {
        Ok(value.neg(self.arithmetic)?)
    }
    /// Regrid the accumulated enclosure outward.
    fn tidy(&mut self, value: DyadicInterval) -> Result<DyadicInterval, Stop> {
        Ok(value.regrid(self.precision, self.arithmetic)?)
    }
    /// Require a certified interval image for the whole operand.
    fn image(
        &mut self,
        operation: UnaryOperation,
        value: &DyadicInterval,
    ) -> Result<DyadicInterval, Stop> {
        unary_image(operation, value.clone(), self.precision, self.arithmetic)?
            .ok_or(Stop::Unavailable)
    }
    /// Enclose ln(10) at grid exponent at most zero to preserve its positive lower bound.
    fn ln10(&mut self) -> Result<DyadicInterval, Stop> {
        let ten = DyadicInterval::point(10.into(), 0)?;
        unary_image(
            UnaryOperation::Ln,
            ten,
            self.precision.min(0),
            self.arithmetic,
        )?
        .ok_or(Stop::Unavailable)
    }
}

/// Exact center-coefficient arithmetic over Hyperreal values.
struct Exact<'a> {
    /// Structural budget used for series operations. Exact scalar evaluation has its own costs.
    graph: &'a mut ExpressionBudget,
    /// Source index set before evaluating any of a reachable node's coefficients.
    node: usize,
}

impl Exact<'_> {
    /// Keep resource failures attached to the original source node. An ordinary
    /// scalar refusal leaves the generated partial formulas available.
    fn scalar_failure(&self, source: Problem) -> Stop {
        match source {
            Problem::Cancelled | Problem::Exhausted => ExpressionError::Scalar {
                node: self.node,
                source,
            }
            .into(),
            _ => Stop::Unavailable,
        }
    }
}

impl Field for Exact<'_> {
    /// Scalar representation for one coefficient in this backend.
    type Value = Real;
    /// Reuse the model builder’s structural budget.
    fn graph(&mut self) -> &mut ExpressionBudget {
        self.graph
    }
    /// Attribute every exact coefficient of this node to the original expression.
    fn enter_node(&mut self, index: usize) {
        self.node = index;
    }
    /// Construct an exact rational integer.
    fn integer(&mut self, value: BigInt) -> Result<Real, Stop> {
        // Unit perturbations need no new rational owner.
        Ok(Real::new(if num::One::is_one(&value) {
            Rational::one()
        } else {
            Rational::from_bigint(value)
        }))
    }
    /// Retain the source real as an exact coefficient.
    fn real(&mut self, value: &Real) -> Result<Real, Stop> {
        Ok(value.clone())
    }
    /// Use Hyperreal’s definite-zero evidence to skip exact products.
    fn is_zero(value: &Real) -> bool {
        value.definitely_zero()
    }
    /// Build the exact sum of the two coefficients.
    fn add(&mut self, left: &Real, right: &Real) -> Result<Real, Stop> {
        Ok(left.clone() + right.clone())
    }
    /// Build the exact signed difference.
    fn sub(&mut self, left: &Real, right: &Real) -> Result<Real, Stop> {
        Ok(left.clone() - right.clone())
    }
    /// Build the exact product.
    fn mul(&mut self, left: &Real, right: &Real) -> Result<Real, Stop> {
        Ok(left.clone() * right.clone())
    }
    /// Divide with the scalar kernel, retaining any interruption at this node.
    fn div(&mut self, left: &Real, right: &Real) -> Result<Real, Stop> {
        (left.clone() / right.clone()).map_err(|error| self.scalar_failure(error))
    }
    /// Negate the exact coefficient.
    fn neg(&mut self, value: &Real) -> Result<Real, Stop> {
        Ok(-value.clone())
    }
    /// Return the accumulated exact value directly.
    fn tidy(&mut self, value: Real) -> Result<Real, Stop> {
        Ok(value)
    }
    /// Evaluate the primitive with its original domain and scalar resource checks.
    fn image(&mut self, operation: UnaryOperation, value: &Real) -> Result<Real, Stop> {
        operation
            .eval(value.clone())
            .map_err(|error| self.scalar_failure(error))
    }
    /// Evaluate the exact natural logarithm of ten.
    fn ln10(&mut self) -> Result<Real, Stop> {
        Real::from(10)
            .ln()
            .map_err(|error| self.scalar_failure(error))
    }
}

/// Enclose all normalized partials of total degree at most `degree` over the
/// request domain, or `None` when some primitive's recurrence is unavailable.
pub(super) fn bounds(
    program: &ExpressionProgram,
    variables: &[SymbolId],
    request: &TaylorRequest,
    degree: usize,
    graph: &mut ExpressionBudget,
    arithmetic: &mut DyadicBudget,
) -> Result<Option<Bounds<DyadicInterval>>, TaylorError> {
    let field = Interval {
        precision: request.precision,
        graph,
        arithmetic,
    };
    solve(field, program, variables, &request.domain, degree)
}

/// Exact normalized partials of total degree at most `degree` at the center,
/// or `None` when another formula may establish a refused coefficient.
/// Scalar exhaustion and cancellation return the original node and diagnostic.
pub(super) fn exact(
    program: &ExpressionProgram,
    variables: &[SymbolId],
    center: &[Real],
    degree: usize,
    graph: &mut ExpressionBudget,
) -> Result<Option<Bounds<Real>>, TaylorError> {
    solve(Exact { graph, node: 0 }, program, variables, center, degree)
}

/// Build the index table and evaluate all reachable outputs once for these centered inputs.
fn solve<F: Field>(
    mut field: F,
    program: &ExpressionProgram,
    variables: &[SymbolId],
    points: &[F::Value],
    degree: usize,
) -> Result<Option<Bounds<F::Value>>, TaylorError> {
    let indices = match Indices::new(variables.len(), degree, field.graph()) {
        Ok(indices) => indices,
        Err(Stop::Unavailable) => return Ok(None),
        Err(Stop::Error(error)) => return Err(error),
    };
    let mut recurrence = Recurrence {
        indices: &indices,
        field,
    };
    let outputs = match recurrence.run(program, Inputs::Centered { variables, points }) {
        Ok(outputs) => outputs,
        Err(Stop::Unavailable) => return Ok(None),
        Err(Stop::Error(error)) => return Err(error),
    };
    Ok(Some(Bounds {
        indices,
        outputs,
        variables: copy_row(variables)?,
        key: filled_row(variables.len(), 0)?,
    }))
}

/// Variable series: centered coordinates X + h, or caller-supplied series.
#[derive(Clone, Copy)]
enum Inputs<'a, V> {
    /// Use a point or box per binding and add a formal unit perturbation on each used axis.
    Centered {
        /// Ordered differentiation axes for the reachable source variables.
        variables: &'a [SymbolId],
        /// Base coefficient values indexed by the source binding slot.
        points: &'a [V],
    },
    /// One complete, equally long input series per binding slot.
    Series(
        /// Binding-slot rows indexed by the univariate series degree.
        &'a [Vec<V>],
    ),
}

/// Taylor-mode ODE coefficients x_0, ..., x_degree of x' = f(t, x) over boxes.
///
/// `slots[i]` names binding slot i as time (`None`) or state lane `Some(j)`.
/// Output j of the program is f_j. With t = start + s and x(s) = sum x_k s^k,
/// x_(k+1) = [f(t, x)]_k / (k + 1), where [.]_k is the univariate Taylor-mode
/// coefficient. Each enclosure contains x^(k)(tau)/k! for every solution with
/// x(tau) in `initial` and tau in `start`. `None` when a recurrence is unavailable.
#[allow(clippy::too_many_arguments)]
pub(crate) fn ode(
    program: &ExpressionProgram,
    slots: &[Option<usize>],
    start: &DyadicInterval,
    initial: &[DyadicInterval],
    degree: usize,
    precision: i32,
    graph: &mut ExpressionBudget,
    arithmetic: &mut DyadicBudget,
) -> Result<Option<Vec<Vec<DyadicInterval>>>, TaylorError> {
    let mut field = Interval {
        precision,
        graph,
        arithmetic,
    };
    let lanes = initial.len();
    field.graph().charge(lanes)?;
    let mut x = graph_row(lanes)?;
    for value in initial {
        x.push(array_row([value.clone()])?);
    }
    if lanes == 0 {
        return Ok(Some(x));
    }
    for k in 1..=degree {
        // The k preceding columns and the next column all belong to the result.
        let retained = lanes.checked_mul(k).ok_or(ExpressionError::SizeExhausted)?;
        field.graph().check_entries(&[retained, lanes])?;
        // Series of degree k - 1 determine the degree-(k - 1) coefficient of f.
        let indices = match Indices::new(1, k - 1, field.graph()) {
            Ok(indices) => indices,
            Err(Stop::Unavailable) => return Ok(None),
            Err(Stop::Error(error)) => return Err(error),
        };
        let step = (|| -> Result<Vec<DyadicInterval>, Stop> {
            field.graph().check_entries(&[slots.len(), k, lanes])?;
            let slot_entries = slots
                .len()
                .checked_mul(k)
                .ok_or(ExpressionError::SizeExhausted)?;
            field.graph().check_entries(&[slot_entries])?;
            let mut series = graph_row(slots.len().min(field.graph().remaining_work() / k))?;
            for slot in slots {
                field.graph().charge(k)?;
                series.push(match slot {
                    None => {
                        let mut time = filled_row(k, field.integer(0.into())?)?;
                        time[0] = start.clone();
                        if k > 1 {
                            time[1] = field.integer(1.into())?;
                        }
                        time
                    }
                    Some(lane) => copy_row(&x[*lane])?,
                });
            }
            let mut recurrence = Recurrence {
                indices: &indices,
                field: Interval {
                    precision: field.precision,
                    graph: &mut *field.graph,
                    arithmetic: &mut *field.arithmetic,
                },
            };
            let outputs = recurrence.run(program, Inputs::Series(&series))?;
            let order = recurrence.field.integer(k.into())?;
            let mut next = graph_row(lanes)?;
            for output in &outputs {
                recurrence.charge(1)?;
                next.push(recurrence.field.div(&output[k - 1], &order)?);
            }
            Ok(next)
        })();
        match step {
            Ok(next) => {
                for (lane, value) in next.into_iter().enumerate() {
                    x[lane].try_reserve(1)?;
                    x[lane].push(value);
                }
            }
            Err(Stop::Unavailable) => return Ok(None),
            Err(Stop::Error(error)) => return Err(error),
        }
    }
    Ok(Some(x))
}

/// Evaluate a validated expression graph on normalized series with a common truncation order.
struct Recurrence<'a, F> {
    /// Shared indexing and convolution partitions for every series.
    indices: &'a Indices,
    /// Scalar operations and resource budgets used by this evaluation.
    field: F,
}

impl<F: Field> Recurrence<'_, F> {
    /// Poll cancellation and debit structural work before a series operation.
    fn charge(&mut self, work: usize) -> Result<(), Stop> {
        Ok(self.field.graph().charge(work)?)
    }
    /// Lift the exact integer one into the scalar arithmetic.
    fn one(&mut self) -> Result<F::Value, Stop> {
        self.field.integer(1.into())
    }
    /// Lift zero as the initial coefficient or accumulator.
    fn zero(&mut self) -> Result<F::Value, Stop> {
        self.field.integer(0.into())
    }
    /// Mark nodes reachable from outputs, then evaluate their series in dependency order.
    /// Admit all coefficient slots of reachable nodes before allocating their series.
    /// Repeated outputs clone handles. Slot and dependency indices rely on source validation.
    fn run(
        &mut self,
        program: &ExpressionProgram,
        inputs: Inputs<'_, F::Value>,
    ) -> Result<Vec<Shared<Vec<F::Value>>>, Stop> {
        let source = program.definition();
        let count = source.nodes.len();
        self.field
            .graph()
            .check_entries(&[count, self.indices.len()])?;
        self.charge(count)?;
        let mut reached = filled_row(count, false)?;
        for &root in &source.outputs {
            reached[root] = true;
        }
        let mut reachable_nodes = 0usize;
        for index in (0..count).rev() {
            self.charge(1)?;
            if reached[index] {
                reachable_nodes += 1;
                for input in source.nodes[index].inputs().into_iter().flatten() {
                    reached[input] = true;
                }
            }
        }
        let coefficient_slots = reachable_nodes
            .checked_mul(self.indices.len())
            .ok_or(ExpressionError::SizeExhausted)?;
        self.field.graph().check_entries(&[coefficient_slots])?;
        let mut series: Vec<Option<Shared<Vec<F::Value>>>> = filled_row(count, None)?;
        for index in 0..count {
            self.charge(1)?;
            if !reached[index] {
                continue;
            }
            self.field.enter_node(index);
            let value = match &source.nodes[index] {
                ExpressionNode::Constant(value) => {
                    let value = self.field.real(value)?;
                    self.constant(value)?
                }
                ExpressionNode::Variable(reference) => {
                    let slot = program.slots()[index].expect("validated binding");
                    match inputs {
                        Inputs::Centered { variables, points } => {
                            let mut value = self.constant(points[slot].clone())?;
                            let dimension = variables
                                .iter()
                                .position(|&v| v == reference.id)
                                .expect("reached variable is used");
                            // Degree one lists unit vectors in axis order.
                            if self.indices.len() > 1 {
                                value[1 + dimension] = self.one()?;
                            }
                            value
                        }
                        Inputs::Series(series) => {
                            self.charge(self.indices.len())?;
                            copy_row(&series[slot])?
                        }
                    }
                }
                ExpressionNode::Unary { operation, input } => {
                    let input = series[*input].as_ref().expect("dependency order");
                    self.unary(*operation, input)?
                }
                ExpressionNode::Binary {
                    operation,
                    left,
                    right,
                } => {
                    let left = series[*left].as_ref().expect("dependency order");
                    let right = series[*right].as_ref().expect("dependency order");
                    match operation {
                        BinaryOperation::Add => self.zip(left, right, F::add)?,
                        BinaryOperation::Sub => self.zip(left, right, F::sub)?,
                        BinaryOperation::Mul => self.mul(left, right)?,
                        BinaryOperation::Div => self.div(left, right)?,
                    }
                }
            };
            series[index] = Some(shared(value)?);
        }
        let mut outputs = graph_row(source.outputs.len())?;
        for &root in &source.outputs {
            outputs.push(series[root].clone().expect("reached output"));
        }
        Ok(outputs)
    }
    /// Evaluate the primitive on the base coefficient first. A one-entry series
    /// needs only that image, even at an endpoint where the derivative is singular.
    fn unary(&mut self, operation: UnaryOperation, u: &[F::Value]) -> Result<Vec<F::Value>, Stop> {
        let base = self.field.image(operation, &u[0])?;
        if self.indices.len() == 1 {
            self.charge(1)?;
            return Ok(array_row([base])?);
        }
        // Every branch keeps the primitive's own image, which also enforces
        // its domain guard, as the degree-zero coefficient.
        let w = match operation {
            UnaryOperation::Neg => {
                let mut w = graph_row(u.len())?;
                for value in u {
                    self.charge(1)?;
                    w.push(self.field.neg(value)?);
                }
                w
            }
            UnaryOperation::PowI(0) => {
                let one = self.one()?;
                self.constant(one)?
            }
            UnaryOperation::PowI(exponent) => self.compose_power(u, exponent)?,
            UnaryOperation::Sqrt => self.sqrt(u, base)?,
            UnaryOperation::Sin | UnaryOperation::Cos => {
                let cos = self.field.image(UnaryOperation::Cos, &u[0])?;
                let sin = self.field.image(UnaryOperation::Sin, &u[0])?;
                let (sin, cos) = self.sine_cosine(u, sin, cos)?;
                if operation == UnaryOperation::Sin {
                    sin
                } else {
                    cos
                }
            }
            UnaryOperation::Ln | UnaryOperation::Log10 => {
                let one = self.one()?;
                let one = self.constant(one)?;
                let mut h = self.div(&one, u)?;
                if operation == UnaryOperation::Log10 {
                    let ln10 = self.field.ln10()?;
                    let mut scaled = graph_row(h.len())?;
                    for value in &h {
                        self.charge(1)?;
                        scaled.push(self.field.div(value, &ln10)?);
                    }
                    h = scaled;
                }
                self.integrate(u, &h, base)?
            }
            UnaryOperation::Asin | UnaryOperation::Acos | UnaryOperation::Acosh => {
                // d/du = +-1/sqrt(+-(1 - u^2)).
                let square = self.mul(u, u)?;
                let one = self.one()?;
                let one = self.constant(one)?;
                let radicand = if operation == UnaryOperation::Acosh {
                    self.zip(&square, &one, F::sub)?
                } else {
                    self.zip(&one, &square, F::sub)?
                };
                let root = self.field.image(UnaryOperation::Sqrt, &radicand[0])?;
                let root = self.sqrt(&radicand, root)?;
                let mut h = self.div(&one, &root)?;
                if operation == UnaryOperation::Acos {
                    for value in &mut h {
                        self.charge(1)?;
                        *value = self.field.neg(value)?;
                    }
                }
                self.integrate(u, &h, base)?
            }
            UnaryOperation::Atanh => {
                // d/du = 1/(1 - u^2).
                let square = self.mul(u, u)?;
                let one = self.one()?;
                let one = self.constant(one)?;
                let denominator = self.zip(&one, &square, F::sub)?;
                let h = self.div(&one, &denominator)?;
                self.integrate(u, &h, base)?
            }
        };
        Ok(w)
    }
    /// Allocate a full series with the supplied base value and zero higher coefficients.
    fn constant(&mut self, value: F::Value) -> Result<Vec<F::Value>, Stop> {
        let count = self.indices.len();
        self.charge(count)?;
        let mut series = filled_row(count, self.zero()?)?;
        series[0] = value;
        Ok(series)
    }
    /// Apply a binary operation to corresponding coefficients of two full-length series.
    fn zip(
        &mut self,
        left: &[F::Value],
        right: &[F::Value],
        operation: Operation<F>,
    ) -> Result<Vec<F::Value>, Stop> {
        let mut series = graph_row(self.indices.len())?;
        for (left, right) in left.iter().zip(right) {
            self.charge(1)?;
            series.push(operation(&mut self.field, left, right)?);
        }
        Ok(series)
    }
    /// Sum of left_beta * right_gamma over the pairs of alpha selected by `keep`.
    fn convolve(
        &mut self,
        alpha: usize,
        left: &[F::Value],
        right: &[F::Value],
        keep: impl Fn(usize, usize) -> bool,
    ) -> Result<F::Value, Stop> {
        let mut sum = self.zero()?;
        let mut exact = true;
        let indices = self.indices;
        for &(beta, gamma) in &indices.pairs[alpha] {
            self.charge(1)?;
            // Polynomial-like series are mostly exact zeros; skip them.
            if keep(beta, gamma) && !F::is_zero(&left[beta]) && !F::is_zero(&right[gamma]) {
                let product = self.field.mul(&left[beta], &right[gamma])?;
                sum = self.field.add(&sum, &product)?;
                exact = false;
            }
        }
        if exact { Ok(sum) } else { self.field.tidy(sum) }
    }
    /// Compute each product coefficient by convolution of all partitions of its exponent.
    fn mul(&mut self, left: &[F::Value], right: &[F::Value]) -> Result<Vec<F::Value>, Stop> {
        let mut series = graph_row(self.indices.len())?;
        for alpha in 0..self.indices.len() {
            series.push(self.convolve(alpha, left, right, |_, _| true)?);
        }
        Ok(series)
    }
    /// u^k = sum_m binom(k, m) u_0^(k-m) (u - u_0)^m. Over intervals each
    /// u_0^(k-m) is the certified power image of the whole degree-zero
    /// enclosure. Dividing by a wide u_0 repeatedly, as a quotient recurrence
    /// would, compounds the dependency between numerator and denominator.
    fn compose_power(&mut self, u: &[F::Value], exponent: i64) -> Result<Vec<F::Value>, Stop> {
        let count = self.indices.len();
        let mut shifted = copy_row(u)?;
        shifted[0] = self.zero()?;
        let base = self.field.image(UnaryOperation::PowI(exponent), &u[0])?;
        let mut sum = self.constant(base)?;
        let degree: usize = self.indices.exponents[count - 1].iter().sum();
        let mut term = copy_row(&shifted)?;
        let mut binomial = BigInt::from(1);
        for m in 1..=degree {
            let m = i64::try_from(m).map_err(|_| Stop::Error(TaylorError::DegreeOverflow))?;
            self.charge(1)?;
            let remaining = i128::from(exponent) - i128::from(m);
            binomial = binomial * (remaining + 1) / m;
            if binomial == BigInt::from(0) {
                break;
            }
            let base = if exponent == m {
                self.one()?
            } else if let Ok(power) = i64::try_from(remaining) {
                self.field.image(UnaryOperation::PowI(power), &u[0])?
            } else {
                // The negative source exponent already requires a nonzero base.
                // u₀^(p-m) = u₀^p u₀^(-m), using two representable exponents.
                let factor = self.field.image(UnaryOperation::PowI(-m), &u[0])?;
                self.field.mul(&sum[0], &factor)?
            };
            let scale = self.field.integer(binomial.clone())?;
            let coefficient = self.field.mul(&base, &scale)?;
            for alpha in 1..count {
                self.charge(1)?;
                if F::is_zero(&term[alpha]) {
                    continue;
                }
                let product = self.field.mul(&term[alpha], &coefficient)?;
                let total = self.field.add(&sum[alpha], &product)?;
                sum[alpha] = self.field.tidy(total)?;
            }
            term = self.mul(&term, &shifted)?;
        }
        Ok(sum)
    }
    /// w = u / v: v_0 w_alpha = u_alpha - sum_{beta != 0} v_beta w_{alpha-beta}.
    fn div(&mut self, u: &[F::Value], v: &[F::Value]) -> Result<Vec<F::Value>, Stop> {
        let mut w = graph_row(u.len())?;
        for (alpha, value) in u.iter().enumerate() {
            let tail = self.convolve(alpha, v, &w, |beta, _| beta != 0)?;
            let numerator = self.field.sub(value, &tail)?;
            w.push(self.field.div(&numerator, &v[0])?);
        }
        Ok(w)
    }
    /// w = sqrt(u): 2 w_0 w_alpha = u_alpha - sum_{beta, gamma != 0} w_beta w_gamma.
    fn sqrt(&mut self, u: &[F::Value], base: F::Value) -> Result<Vec<F::Value>, Stop> {
        let two = self.field.add(&base, &base)?;
        let mut w = graph_row(self.indices.len())?;
        w.push(base);
        for (alpha, value) in u.iter().enumerate().skip(1) {
            let inner = self.convolve(alpha, &w, &w, |beta, gamma| beta != 0 && gamma != 0)?;
            let numerator = self.field.sub(value, &inner)?;
            w.push(self.field.div(&numerator, &two)?);
        }
        Ok(w)
    }
    /// dw = h du along the first differentiated axis i:
    /// alpha_i w_alpha = sum_{beta_i >= 1} beta_i u_beta h_{alpha-beta}.
    fn derivative_sum(
        &mut self,
        alpha: usize,
        axis: usize,
        u: &[F::Value],
        h: &[F::Value],
    ) -> Result<F::Value, Stop> {
        let mut sum = self.zero()?;
        let indices = self.indices;
        for &(beta, gamma) in &indices.pairs[alpha] {
            self.charge(1)?;
            let weight = indices.exponents[beta][axis];
            if weight > 0 && !F::is_zero(&u[beta]) {
                let mut product = self.field.mul(&u[beta], &h[gamma])?;
                if weight > 1 {
                    let weight = self.field.integer(weight.into())?;
                    product = self.field.mul(&product, &weight)?;
                }
                sum = self.field.add(&sum, &product)?;
            }
        }
        let order = self.field.integer(indices.exponents[alpha][axis].into())?;
        self.field.div(&sum, &order)
    }
    /// Recover the series with the given base value from the differential relation dw = h du.
    fn integrate(
        &mut self,
        u: &[F::Value],
        h: &[F::Value],
        base: F::Value,
    ) -> Result<Vec<F::Value>, Stop> {
        let mut w = graph_row(self.indices.len())?;
        w.push(base);
        for alpha in 1..self.indices.len() {
            let axis = self.indices.axis(alpha);
            w.push(self.derivative_sum(alpha, axis, u, h)?);
        }
        Ok(w)
    }
    /// Advance sin(u) and cos(u) together using each other’s lower-degree coefficients.
    fn sine_cosine(
        &mut self,
        u: &[F::Value],
        sin: F::Value,
        cos: F::Value,
    ) -> Result<(Series<F>, Series<F>), Stop> {
        let mut s = graph_row(self.indices.len())?;
        s.push(sin);
        let mut c = graph_row(self.indices.len())?;
        c.push(cos);
        for alpha in 1..self.indices.len() {
            let axis = self.indices.axis(alpha);
            let next = self.derivative_sum(alpha, axis, u, &c)?;
            let other = self.derivative_sum(alpha, axis, u, &s)?;
            let other = self.field.neg(&other)?;
            s.push(next);
            c.push(other);
        }
        Ok((s, c))
    }
}

#[cfg(test)]
/// Check exponent table admission and the exact backend's scalar failure classification.
mod tests {
    use super::*;

    /// A scalar interruption keeps the active source index and its own cause.
    /// A zero divisor or undecided denominator leaves the formula fallback available.
    #[test]
    fn exact_scalar_refusals_preserve_their_scope() {
        let mut graph = ExpressionBudget::new(8, 8);
        let mut field = Exact {
            graph: &mut graph,
            node: 0,
        };
        field.enter_node(7);
        for cause in [Problem::Cancelled, Problem::Exhausted] {
            assert!(matches!(
                field.scalar_failure(cause),
                Stop::Error(TaylorError::Expression(ExpressionError::Scalar { node: 7, source }))
                    if source == cause
            ));
        }
        assert!(matches!(
            field.div(&Real::one(), &Real::zero()),
            Err(Stop::Unavailable)
        ));
        assert!(matches!(
            field.scalar_failure(Problem::UnknownZero),
            Stop::Unavailable
        ));
    }

    /// Enumerate a full Cartesian grid independently, filter by total
    /// degree and check every ordered split, including the empty product.
    /// Axis zero must advance first to preserve the order of scalar sums.
    #[test]
    fn mixed_power_indices_and_ordered_splits() {
        for dimensions in 0..=4 {
            let table = Indices::new(dimensions, 4, &mut ExpressionBudget::new(10_000, 100_000))
                .unwrap_or_else(|_| panic!("degree four fits"));
            let mut grid: Vec<Vec<usize>> = (0..5usize.pow(dimensions as u32))
                .map(|n| {
                    (0..dimensions)
                        .map(|i| n / 5usize.pow(i as u32) % 5)
                        .collect()
                })
                .filter(|row: &Vec<usize>| row.iter().sum::<usize>() <= 4)
                .collect();
            grid.sort_unstable_by_key(|row| {
                (row.iter().sum::<usize>(), std::cmp::Reverse(row.clone()))
            });
            assert_eq!(table.exponents, grid);
            for (i, alpha) in grid.iter().enumerate() {
                assert_eq!(table.slot(alpha), i);
                let mut expected = Vec::new();
                for (j, beta) in grid.iter().enumerate() {
                    for (k, gamma) in grid.iter().enumerate() {
                        if (0..dimensions).all(|axis| beta[axis] + gamma[axis] == alpha[axis]) {
                            expected.push((j, k));
                        }
                    }
                }
                expected.sort_unstable_by(|(a, _), (b, _)| {
                    grid[*a].iter().rev().cmp(grid[*b].iter().rev())
                });
                assert_eq!(table.pairs[i], expected);
            }
        }
    }

    /// The constant and eight degree-one monomials store eight powers each.
    /// Degree zero alone still needs one full exponent vector.
    #[test]
    fn dense_exponents_respect_the_entry_limit_before_evaluation() {
        assert!(matches!(
            Indices::new(8, 0, &mut ExpressionBudget::new(7, 0)),
            Err(Stop::Error(TaylorError::Expression(
                ExpressionError::SizeExhausted
            )))
        ));
        for (degree, entries) in [(0, 8), (1, 72)] {
            let build = |limit| Indices::new(8, degree, &mut ExpressionBudget::new(limit, 10_000));
            assert!(matches!(
                build(entries - 1),
                Err(Stop::Error(TaylorError::Expression(
                    ExpressionError::SizeExhausted
                )))
            ));
            let indices = build(entries).unwrap_or_else(|_| panic!("the exact table size fits"));
            assert_eq!(
                indices.exponents.iter().map(Vec::len).sum::<usize>(),
                entries
            );
            for (index, powers) in indices.exponents.iter().enumerate() {
                assert_eq!(indices.slot(powers), index);
            }
        }
    }
}
