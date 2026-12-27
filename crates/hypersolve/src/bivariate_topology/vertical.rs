//! Complete axis components, separated from the residual finite-fiber graph.
use super::*;
use crate::bivariate_arithmetic::polynomial_derivative;
use crate::curve_resultant::{
    BivariatePolynomialAxisFactorStatus, extract_bivariate_polynomial_system_axis_factors,
};

/// One whole closed second-coordinate interval at a selected event parameter.
///
/// Its exact first coordinate is `topology.events()[event_index].parameter()`;
/// its second-coordinate domain is `topology.domain().second`. The event roots
/// retain every residual contact; neighboring slabs retain its half-branches.
#[derive(Clone, Debug, PartialEq)]
pub struct BivariateVerticalComponent {
    /// Position of the selected first coordinate in the topology's ordered event array.
    event_index: usize,
    /// Order of this root in the original first-coordinate content.
    exponent: usize,
}

impl BivariateVerticalComponent {
    /// Event selecting this component's first coordinate and residual contacts.
    pub const fn event_index(&self) -> usize {
        self.event_index
    }

    /// Root multiplicity in the original first-coordinate content.
    /// This is neither winding nor the local order at a residual intersection.
    pub const fn defining_exponent(&self) -> usize {
        self.exponent
    }
}

/// Checked identity `original(x,y) = factor(x) * residual_equation(x,y)`.
///
/// Content retains all vertical powers, and the exact quotient retains the
/// remaining scalar and factors. Geometric support uses one copy of each
/// vertical root. No source factor is silently discarded.
/// This live evidence is reconstructed from the original equation on replay.
#[derive(Clone, Debug, PartialEq)]
pub struct BivariateVerticalContent {
    /// Common first-coordinate polynomial with its original powers.
    factor: Vec<Real>,
    /// Exact quotient of the original equation by its first-coordinate content.
    residual: BivariatePolynomial,
    /// Product of the square-free vertical content and the residual graph support.
    geometric: BivariatePolynomial,
    /// Distinct content roots inside the rectangle in event order.
    components: Vec<BivariateVerticalComponent>,
}

impl BivariateVerticalContent {
    /// Exact first-coordinate content, in ascending powers.
    pub fn factor(&self) -> &[Real] {
        &self.factor
    }
    /// Original nonvertical quotient, before any repeated-factor reduction.
    pub fn residual_equation(&self) -> &BivariatePolynomial {
        &self.residual
    }
    /// Reduced full supporting equation, including vertical components.
    pub fn geometric_equation(&self) -> &BivariatePolynomial {
        &self.geometric
    }
    /// All distinct vertical components in the closed rectangle.
    pub fn components(&self) -> &[BivariateVerticalComponent] {
        &self.components
    }
}

/// Lift an ascending univariate coefficient row into a bivariate polynomial independent of the ordinate.
/// Reserve the grid and each constant row before passing them to a fiber proof.
fn axis_polynomial(coefficients: &[Real]) -> Result<BivariatePolynomial, BivariateTopologyError> {
    let mut rows = topology_row(coefficients.len())?;
    for coefficient in coefficients {
        let mut row = topology_row(1)?;
        row.push(coefficient.clone());
        rows.push(row);
    }
    Ok(BivariatePolynomial::new(rows))
}

/// Extract first-coordinate content by exact division and insert its distinct roots
/// into the residual projection. Successive derivatives certify the defining
/// power at each live event. Borrow the original factor for order zero.
/// A refused derivative or event row stops before publishing any components.
pub(super) fn decompose(
    equation: &BivariatePolynomial,
    domain: &BivariateCurveDomain,
    config: BivariateTopologyConfig,
) -> Result<BivariateCurveTopology, BivariateTopologyError> {
    let equation = rational_equation(equation)?;
    let report = extract_bivariate_polynomial_system_axis_factors(&equation, &equation);
    match report.status {
        BivariatePolynomialAxisFactorStatus::Reduced => {}
        BivariatePolynomialAxisFactorStatus::StorageUnavailable => {
            return Err(BivariateTopologyError::StorageUnavailable);
        }
        BivariatePolynomialAxisFactorStatus::BudgetExhausted => {
            return Err(BivariateTopologyError::BudgetExhausted);
        }
        _ => return Err(BivariateTopologyError::Undecided),
    }
    let factor = report.first_parameter_factor;
    if factor.len() <= 1 {
        return Err(BivariateTopologyError::Undecided);
    }
    let residual = checked_quotient(&equation, &axis_polynomial(&factor)?)?
        .ok_or(BivariateTopologyError::Undecided)?;
    // The exact division authority checks the full reconstruction, including
    // original content powers. Its second-axis extraction is not used here.
    let support = square_free_events(
        crate::root_isolation::copy_row(&factor)
            .map_err(|_| BivariateTopologyError::StorageUnavailable)?,
    )?;
    // Every vertical root is a projection event even if it is a regular point
    // of the residual curve. Residual arcs are split there before adjacency.
    let mut topology = decompose_finite(&residual, domain, config, Some(&support))?;
    let mut components = Vec::new();
    for (event_index, event) in topology.events.iter().enumerate() {
        let mut derivative = std::borrow::Cow::Borrowed(factor.as_slice());
        let mut exponent = 0;
        while fiber_sign(
            &axis_polynomial(&derivative)?,
            &event.parameter,
            &Real::zero(),
        )? == Ordering::Equal
        {
            if derivative.len() <= 1 {
                return Err(BivariateTopologyError::Undecided);
            }
            derivative = std::borrow::Cow::Owned(
                polynomial_derivative(&derivative)
                    .map_err(|_| BivariateTopologyError::StorageUnavailable)?,
            );
            exponent += 1;
        }
        if exponent > 0 {
            components
                .try_reserve(1)
                .map_err(|_| BivariateTopologyError::StorageUnavailable)?;
            components.push(BivariateVerticalComponent {
                event_index,
                exponent,
            });
        }
    }
    if components.is_empty() {
        return Err(BivariateTopologyError::Undecided);
    }
    let geometric = axis_polynomial(&support)?
        .product(topology.graph_equation())
        .map_err(|_| BivariateTopologyError::StorageUnavailable)?;
    let mut owner = topology_row(1)?;
    topology.equation = equation;
    owner.push(BivariateVerticalContent {
        factor,
        residual,
        geometric,
        components,
    });
    topology.vertical = Some(
        owner
            .into_boxed_slice()
            .try_into()
            .expect("one vertical content record"),
    );
    Ok(topology)
}
