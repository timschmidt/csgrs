//! Native curve sources with shared dyadic range and regularity evidence.
use std::{borrow::Cow, fmt};

use hyperinterval::{DyadicBudget, DyadicInterval, IntervalError};
use hyperreal::Real;
use hypersolve::{
    SymbolId, SymbolRef,
    expression_program::{
        BinaryOperation, ExpressionBudget, ExpressionDefinition, ExpressionError, ExpressionNode,
        ExpressionProgram, JacobianProgram, RegularJacobianEnclosure,
    },
};

use crate::storage::{require_slots, singleton, workspace};
use crate::{Aabb2, CurveError, Point2, RationalBezier2};

/// Native source conversion, invalid local domain, or original resource diagnostic.
#[derive(Debug)]
pub enum CurveRangeError {
    /// The native adapter failed to convert controls or store the graph definition.
    Source(
        /// Original native projection or storage error.
        CurveError,
    ),
    /// A nonempty query extends outside this source's local unit chart.
    OutsideUnitDomain,
    /// Original graph, differentiation, domain or resource diagnostic.
    Expression(
        /// Original expression graph diagnostic.
        ExpressionError,
    ),
    /// Original interval validation, arithmetic or resource diagnostic.
    Interval(
        /// Original dyadic arithmetic diagnostic.
        IntervalError,
    ),
}
impl fmt::Display for CurveRangeError {
    /// Print the range context and underlying diagnostic.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "rational curve range: {self:?}")
    }
}
impl std::error::Error for CurveRangeError {
    /// Expose the underlying error when a lower layer supplied the diagnostic.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Source(error) => Some(error),
            Self::Expression(error) => Some(error),
            Self::Interval(error) => Some(error),
            Self::OutsideUnitDomain => None,
        }
    }
}
impl From<ExpressionError> for CurveRangeError {
    /// Retain the ExpressionError diagnostic and its source chain.
    fn from(error: ExpressionError) -> Self {
        Self::Expression(error)
    }
}
impl From<IntervalError> for CurveRangeError {
    /// Retain the IntervalError diagnostic and its source chain.
    fn from(error: IntervalError) -> Self {
        Self::Interval(error)
    }
}

/// Exact native source and a reusable coordinate/derivative expression program.
///
/// This is preparation, not a curve-range certificate. The original homogeneous
/// controls and lineage remain shared through the native immutable carrier.
/// The graph represents X(t)/W(t), Y(t)/W(t), retaining denominator guards.
#[derive(Clone, Debug)]
pub struct PreparedRationalBezierRanges {
    /// Native homogeneous controls and the lineage of this local parameter chart.
    source: RationalBezier2,
    /// The two guarded quotient outputs and their partials with respect to t.
    jacobian: JacobianProgram,
}

/// Whole-domain coordinate and tangent enclosures with their native source.
///
/// Coordinates enclose every point of the source at the retained parameters;
/// tangents enclose derivatives with respect to that source's local parameter.
/// This establishes neither an exact range hull nor topology or source fidelity
/// beyond the supplied native curve. Empty domains yield empty numerical ranges.
/// C1 smoothness does not assert nonzero tangents, immersion or injectivity.
/// No serialized certificate or cached flag is accepted as replay authority.
#[derive(Clone, Debug)]
pub struct RationalBezierRangeEnclosure {
    /// Source whose local coordinate functions were enclosed.
    source: RationalBezier2,
    /// Regularity, values and partials bound to the actual queried parameter set.
    evidence: RegularJacobianEnclosure,
}

/// A native broad-phase box borrowing the range evidence that justifies it.
///
/// Empty parameter sets have no box. A disjoint query box excludes the curve
/// only over the parameter set returned by [`RationalBezierRangeEnclosure::parameters`].
/// The same source can enter the query box on another parameter interval.
/// An overlapping box leaves a candidate for geometric intersection checks.
#[derive(Debug)]
pub struct CurveRangeBox<'a> {
    /// Query result that owns the parameter interval and its proof.
    evidence: &'a RationalBezierRangeEnclosure,
    /// Coordinate-wise outer box, absent for an empty parameter set.
    bounds: Option<Aabb2>,
}
impl CurveRangeBox<'_> {
    /// Original native curve, selected parameter domain and regularity evidence.
    pub fn evidence(&self) -> &RationalBezierRangeEnclosure {
        self.evidence
    }
    /// Axis-aligned coordinate bounds, or `None` for an empty parameter set.
    pub fn bounds(&self) -> Option<&Aabb2> {
        self.bounds.as_ref()
    }
}

/// Prepare repeated range queries for an existing exact native rational span.
///
/// Arbitrary finite degree, algebraic controls and generated native spans retain
/// their exact definitions. Existing native Bernstein conversion is reused;
/// the adapter builds no independent geometry or arithmetic kernel. An existing
/// native basis may be borrowed, but this operation never populates that cache:
/// doing so would change later high-degree native point-evaluation dispatch.
/// The graph budget reserves `6*n*n + 6*n` structural conversion units, where n
/// is the number of homogeneous controls, even if the native basis is cached.
/// It also charges emitted nodes, validation and differentiation. The initial
/// `15*n + 3` entry check bounds the stage size. It reserves no storage.
/// The native adapter reserves each uncached column and each definition
/// vector fallibly. A refused column retains the projection reason and a
/// refused definition returns [`CurveError::StorageUnavailable`], both via
/// [`CurveRangeError::Source`]. The solver reports a refused flat graph
/// table or shared owner as [`ExpressionError::StorageUnavailable`] inside
/// [`CurveRangeError::Expression`]. Scalar payloads and local boxed
/// differentiation templates retain their own allocation behavior.
/// The budget does not bound coefficient growth or total heap bytes.
/// Cancellation cannot interrupt native scalar work or basis conversion; it is
/// checked before and after conversion and before publishing the prepared result.
/// Scalar caches retain their existing semantics; failures never become cached
/// proof of undecidability. The native geometry basis cache remains unchanged.
pub fn prepare_rational_bezier_ranges(
    source: &RationalBezier2,
    graph: &mut ExpressionBudget,
) -> Result<PreparedRationalBezierRanges, CurveRangeError> {
    graph.charge(0)?;
    let n = source.homogeneous_controls().len();
    let nodes = n.checked_mul(9).ok_or(ExpressionError::SizeExhausted)?;
    let conversion_entries = n.checked_mul(6).ok_or(ExpressionError::SizeExhausted)?;
    graph.check_entries(&[1, nodes, 2, conversion_entries])?;
    let conversion_work = n
        .checked_mul(n)
        .and_then(|v| v.checked_mul(6))
        .and_then(|v| v.checked_add(conversion_entries))
        .ok_or(ExpressionError::SizeExhausted)?;
    graph.charge(conversion_work)?;
    let basis = match source.cached_homogeneous_power_basis() {
        Some(basis) => Cow::Borrowed(basis),
        None => Cow::Owned(
            source
                .compute_homogeneous_power_basis()
                .map_err(CurveRangeError::Source)?,
        ),
    };
    graph.charge(1)?;
    let parameter = SymbolId(0);
    // Each of three n-term Horner chains uses 3n - 2 nodes. Add one
    // parameter and two divisions. Every native span has at least two controls.
    let mut definition = ExpressionDefinition {
        variables: require_slots(singleton(parameter)).map_err(CurveRangeError::Source)?,
        nodes: require_slots(workspace(nodes - 3)).map_err(CurveRangeError::Source)?,
        outputs: require_slots(workspace(2)).map_err(CurveRangeError::Source)?,
    };
    definition
        .nodes
        .push(ExpressionNode::Variable(SymbolRef::new(parameter, None)));
    let x = append_polynomial(&basis.x_numerator, &mut definition.nodes, graph)?;
    let y = append_polynomial(&basis.y_numerator, &mut definition.nodes, graph)?;
    let weight = append_polynomial(&basis.weight, &mut definition.nodes, graph)?;
    for numerator in [x, y] {
        graph.charge(2)?;
        definition.outputs.push(definition.nodes.len());
        definition.nodes.push(ExpressionNode::Binary {
            operation: BinaryOperation::Div,
            left: numerator,
            right: weight,
        });
    }
    let program = ExpressionProgram::from_definition(definition, graph)?;
    let jacobian = program.jacobian(&[parameter], graph)?;
    graph.charge(1)?;
    let prepared = PreparedRationalBezierRanges {
        source: source.clone(),
        jacobian,
    };
    graph.charge(0)?;
    Ok(prepared)
}

/// Append a Horner chain for nonempty ascending power coefficients, using
/// node zero as the parameter. Return the final node index or the graph work
/// error. The caller reserves all three chains in the definition vector.
fn append_polynomial(
    coefficients: &[Real],
    nodes: &mut Vec<ExpressionNode>,
    graph: &mut ExpressionBudget,
) -> Result<usize, ExpressionError> {
    let (leading, rest) = coefficients
        .split_last()
        .expect("native homogeneous power basis is nonempty");
    graph.charge(1)?;
    let mut value = nodes.len();
    nodes.push(ExpressionNode::Constant(leading.clone()));
    for coefficient in rest.iter().rev() {
        graph.charge(3)?;
        let product = nodes.len();
        nodes.push(ExpressionNode::Binary {
            operation: BinaryOperation::Mul,
            left: value,
            right: 0,
        });
        let constant = nodes.len();
        nodes.push(ExpressionNode::Constant(coefficient.clone()));
        value = nodes.len();
        nodes.push(ExpressionNode::Binary {
            operation: BinaryOperation::Add,
            left: product,
            right: constant,
        });
    }
    Ok(value)
}

impl PreparedRationalBezierRanges {
    /// Native exact source, including retained subdivision lineage.
    pub fn source(&self) -> &RationalBezier2 {
        &self.source
    }
    /// Original coordinate graph and generated derivative association.
    pub fn program(&self) -> &JacobianProgram {
        &self.jacobian
    }
    /// Enclose coordinates and local tangents on a dyadic subset of `[0,1]`.
    ///
    /// Precision selects an enclosure grid, not a final-width guarantee. All
    /// nested graph/native work shares these budgets. Exact scalar refinement
    /// retains the expression evaluator's accounting exclusions. A denominator
    /// enclosure containing zero refuses certification even if the actual curve
    /// is regular. At an actual zero of the original weight the guard also
    /// applies when both numerators share its factor. Subdivision or a larger arithmetic
    /// budget can be retried without mutating this prepared object. Source and
    /// full-domain regularity evidence survive as part of every successful result.
    pub fn enclose(
        &self,
        parameters: &DyadicInterval,
        precision: i32,
        graph: &mut ExpressionBudget,
        arithmetic: &mut DyadicBudget,
    ) -> Result<RationalBezierRangeEnclosure, CurveRangeError> {
        graph.charge(0)?;
        let unit = DyadicInterval::new(0.into(), 1.into(), 0)?;
        if !parameters.subset_of(&unit, arithmetic)? {
            return Err(CurveRangeError::OutsideUnitDomain);
        }
        let evidence = self.jacobian.enclose_regular(
            std::slice::from_ref(parameters),
            precision,
            graph,
            arithmetic,
        )?;
        graph.charge(1)?;
        let result = RationalBezierRangeEnclosure {
            source: self.source.clone(),
            evidence,
        };
        graph.charge(0)?;
        Ok(result)
    }
}
impl RationalBezierRangeEnclosure {
    /// Project into the existing native broad phase, retaining borrowed evidence.
    ///
    /// Dyadic bounds convert exactly to rational Real endpoints. Ordered interval
    /// invariants justify native box ordering without a new predicate kernel.
    /// Copies/conversions share the supplied budgets; Real payload construction
    /// retains the scalar accounting exclusions. Cancellation and resource failure
    /// publish no partial box and do not mutate this report. No approximate point
    /// or fitted curve is constructed from these enclosure endpoints.
    /// An empty domain requires one graph work unit and no endpoint entries or
    /// dyadic arithmetic. A nonempty box requires 4 endpoint entries and 7 graph
    /// work units in addition to dyadic conversion work.
    pub fn native_bounds(
        &self,
        graph: &mut ExpressionBudget,
        arithmetic: &mut DyadicBudget,
    ) -> Result<CurveRangeBox<'_>, CurveRangeError> {
        graph.charge(0)?;
        let empty = self.parameters().is_empty();
        if !empty {
            graph.check_entries(&[4])?;
        }
        graph.charge(1)?;
        let bounds = if empty {
            None
        } else {
            graph.charge(2)?;
            let [x, y] = self.coordinates();
            let [(x_min, x_max), (y_min, y_max)] =
                [x.to_rational(arithmetic)?, y.to_rational(arithmetic)?].map(|coordinate| {
                    coordinate
                        .into_bounds()
                        .expect("nonempty regular coordinate enclosure")
                });
            graph.charge(4)?;
            Some(Aabb2::new_unchecked(
                Point2::new(Real::new(x_min), Real::new(y_min)),
                Point2::new(Real::new(x_max), Real::new(y_max)),
            ))
        };
        graph.charge(0)?;
        Ok(CurveRangeBox {
            evidence: self,
            bounds,
        })
    }

    /// Original native source; numerical enclosures never replace it.
    pub fn source(&self) -> &RationalBezier2 {
        &self.source
    }
    /// Exact dyadic local parameter set certified by this report.
    pub fn parameters(&self) -> &DyadicInterval {
        &self.evidence.arguments()[0]
    }
    /// Coordinate enclosures in x,y order.
    pub fn coordinates(&self) -> [&DyadicInterval; 2] {
        [&self.evidence.values()[0], &self.evidence.values()[1]]
    }
    /// Local parameter derivative enclosures in x,y order.
    pub fn tangents(&self) -> [&DyadicInterval; 2] {
        std::array::from_fn(|row| {
            &self.evidence.values()[self
                .evidence
                .program()
                .partial_output(row, 0)
                .expect("prepared two-output one-parameter Jacobian")]
        })
    }
    /// Original source-domain continuity and C1 certificate, including precision.
    pub fn evidence(&self) -> &RegularJacobianEnclosure {
        &self.evidence
    }
}

#[cfg(test)]
mod tests;
