//! Topology of the real zero set of a rational-coefficient polynomial in a closed rectangle.
//!
//! Projection includes the discriminant, leading coefficient and both
//! horizontal boundaries. Between consecutive events the simple real roots
//! are ordered continuous graphs; none can enter or leave the rectangle.
//! Every event fiber is isolated independently, including isolated points.
//! Adjacency is proved by horizontal separators whose interval evaluations
//! exclude zero on the whole connection strip. A numerical trace, a boundary
//! seed, or proximity between samples is never a completeness certificate.
//!
//! This is a set-topology package, not a planar geometry carrier or an
//! intersection multiplicity classifier. The exact defining polynomial is
//! retained for those consumers. Repeated factors retain a checked exact
//! factorization while topology uses their reduced support. Horizontal boundary
//! components remain in the closed fibers. Vertical components retain their
//! complete closed intervals separately from the residual point fibers.
//! Degree and refinement controls, and the shared work budget, do not bound
//! every scalar operation, coefficient bit size, allocation or elapsed time.

use std::cmp::Ordering;

use hyperlimit::{Certainty, PredicatePolicy};
use hyperreal::Real;

use crate::algebraic::{AlgebraicRootRepresentation, validate_algebraic_root_representation};
use crate::algebraic_fiber::{
    AlgebraicFiberRootCountReport, AlgebraicFiberRootCountStatus,
    AlgebraicFiberRootIsolationConfig, AlgebraicFiberRootIsolationStatus,
    AlgebraicFiberRootRefiner, AlgebraicField,
    count_bivariate_fiber_roots_at_algebraic_parameter_closed,
    isolate_bivariate_fiber_roots_at_algebraic_parameter,
};
use crate::bivariate_arithmetic::{
    bivariate_second_parameter_coefficient, bivariate_specialize_second, power_product,
    trim_structural_leading_zeros,
};
use crate::curve_resultant::{
    BivariatePolynomial, CurveIntersectionResultantConfig, CurveIntersectionResultantStatus,
    CurveResultantParameter, resultant_bivariate_polynomial_system,
};
use crate::real_interval::{RealInterval, strict_compare_reals};
use crate::root_isolation::{
    IsolatedRootInterval, IsolatedRootRefinementStatus, RootIsolationConfig,
    refine_isolated_univariate_polynomial_interval, square_free_part,
};
use crate::work_budget::{self, WorkKind};

mod multiplicity;
/// Groups factors by exponent in the defining equation, independently of local contact order.
///
pub use multiplicity::BivariateMultiplicityFactor;
/// Retains the original scale and powers alongside the reduced support.
///
pub use multiplicity::BivariateRepeatedFactorization;
mod vertical;
/// Associates a complete vertical slice of the query box with an event parameter.
///
pub use vertical::BivariateVerticalComponent;
/// Separates the factor depending only on the first coordinate from the residual equation.
///
pub use vertical::BivariateVerticalContent;

/// Require exact decisions for projection, isolation and strip incidence.
const STRICT: PredicatePolicy = PredicatePolicy::STRICT;
/// Fix the first coordinate and solve for the second on each fiber.
const FIRST: CurveResultantParameter = CurveResultantParameter::First;

/// Closed rational parameter rectangle supplied to the topology constructor.
#[derive(Clone, Debug, PartialEq)]
pub struct BivariateCurveDomain {
    /// Lower and upper first-parameter bounds.
    pub first: [Real; 2],
    /// Lower and upper second-parameter bounds.
    pub second: [Real; 2],
}

/// Finite construction limits, distinct from the enclosing shared work budget.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct BivariateTopologyConfig {
    /// Maximum stored power on each input axis, including padded zero entries.
    pub max_axis_degree: usize,
    /// Maximum resultant bound and combined event-polynomial degree.
    pub max_projection_degree: usize,
    /// Maximum refinement rounds per separation or strip search. Each search
    /// may test its initial candidate and the result of the last allowed refinement.
    pub max_refinement_rounds: usize,
    /// Controls for complete isolation in each requested closed fiber interval.
    pub fiber: AlgebraicFiberRootIsolationConfig,
}

impl Default for BivariateTopologyConfig {
    /// Admit stored axis powers through eight and projection degree through 128,
    /// with 128 separation rounds and the fiber isolator's default controls.
    fn default() -> Self {
        Self {
            max_axis_degree: 8,
            max_projection_degree: 128,
            max_refinement_rounds: 128,
            fiber: AlgebraicFiberRootIsolationConfig::default(),
        }
    }
}

/// Monic greatest common divisor over the exact rational coefficient field.
///
/// Reuses the checked factor authority used by curve multiplicity reduction.
/// Zero inputs are admitted, including `gcd(0, 0) = 0`. Coefficients without
/// a rational normal form or an unestablished factorization return `Undecided`.
/// The projection degree limit and shared work budget apply; they do not bound
/// total coefficient arithmetic or memory. A work stop, including during
/// normalization of a zero or constant case, returns
/// [`BivariateTopologyError::BudgetExhausted`] without a partial divisor.
/// Failure to reserve a checked content, support, quotient, product or determinant row returns
/// [`BivariateTopologyError::StorageUnavailable`].
pub fn bivariate_polynomial_gcd(
    first: &BivariatePolynomial,
    second: &BivariatePolynomial,
    config: BivariateTopologyConfig,
) -> Result<BivariatePolynomial, BivariateTopologyError> {
    multiplicity::gcd(first, second, config)
}

/// A failed topology construction, fiber query or polynomial proof.
///
/// A degree or refinement limit applies to the attempted calculation.
/// A shared budget failure can also reflect cancellation. No variant
/// establishes that the zero set or a requested fiber is empty. The
/// diagnostic is a leaf in the error chain. It records the reason, without
/// the failed allocation or the enclosing budget receipt.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BivariateTopologyError {
    /// A required polynomial, fiber or incidence workspace could not be reserved.
    StorageUnavailable,
    /// At least one axis has equal or reversed endpoints. Each axis must have positive width.
    InvalidDomain,
    /// A requested slice lies outside the retained closed first-parameter domain.
    ParameterOutsideDomain,
    /// A coefficient, domain bound or requested slice parameter could
    /// not be converted to an exact rational normal form.
    UnsupportedCoefficient,
    /// The zero set is the whole rectangle, not a curve.
    ZeroPolynomial,
    /// A finite point-fiber query meets a whole vertical interval. Consult the
    /// topology's vertical components instead of treating this as no roots.
    VerticalComponent,
    /// Source or projection dimensions exceed the declared limit.
    DegreeLimit,
    /// Isolation, separation, or connection reached its refinement limit.
    RefinementLimit,
    /// The enclosing shared work budget declined further work.
    BudgetExhausted,
    /// Exact arithmetic or required evidence could not be established.
    Undecided,
}

impl std::fmt::Display for BivariateTopologyError {
    /// Identify the failed requirement without claiming a geometric result.
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.write_str(match self {
            Self::StorageUnavailable => "could not reserve polynomial workspace",
            Self::InvalidDomain => "both coordinate intervals must have positive width",
            Self::ParameterOutsideDomain => "slice parameter lies outside the closed domain",
            Self::UnsupportedCoefficient => "could not establish a required rational normal form",
            Self::ZeroPolynomial => "the zero polynomial vanishes on the entire domain",
            Self::VerticalComponent => "the selected fiber contains a whole vertical interval",
            Self::DegreeLimit => "polynomial degree exceeds the configured limit",
            Self::RefinementLimit => "polynomial isolation or refinement reached its limit",
            Self::BudgetExhausted => "the shared budget stopped polynomial work",
            Self::Undecided => "could not certify the polynomial proof",
        })
    }
}

impl std::error::Error for BivariateTopologyError {}

impl From<std::collections::TryReserveError> for BivariateTopologyError {
    /// A refused coefficient or incidence row cannot establish that
    /// a fiber is empty or that an event is absent.
    fn from(_: std::collections::TryReserveError) -> Self {
        Self::StorageUnavailable
    }
}

/// Nonvertical point fiber, with its exact selected first parameter.
#[derive(Clone, Debug, PartialEq)]
pub struct BivariateCurveFiber {
    /// Selected first coordinate of this event or subsequent slice.
    parameter: AlgebraicRootRepresentation,
    /// Distinct second coordinates in closed-domain order, excluding whole vertical intervals.
    roots: Vec<IsolatedRootInterval>,
    /// Indices of the multiplicity groups containing each root, when reduction was needed.
    factor_indices: Option<Vec<Vec<usize>>>,
}

impl BivariateCurveFiber {
    /// Selected first coordinate shared by all roots, from projection or a requested rational slice.
    pub fn parameter(&self) -> &AlgebraicRootRepresentation {
        &self.parameter
    }

    /// Ordered roots of the nonvertical part in the closed second domain.
    ///
    /// At a vertical event these are attachment/singular points on the whole
    /// interval, not the entire fiber. Consult
    /// [`BivariateCurveTopology::vertical_components`] for those intervals.
    pub fn roots(&self) -> &[IsolatedRootInterval] {
        &self.roots
    }

    /// Multiplicity-factor indices for each selected root, in root order.
    ///
    /// Present exactly when the topology retained a repeated factorization.
    /// Several factors may meet at an event, including an isolated point.
    /// These are defining-factor memberships, not local intersection orders.
    pub fn repeated_factor_indices(&self) -> Option<&[Vec<usize>]> {
        self.factor_indices.as_deref()
    }
}

/// One ordered branch over an open interval between consecutive events.
#[derive(Clone, Debug, PartialEq)]
pub struct BivariateCurveArc {
    /// Ordinal of the limiting root on the left event fiber.
    left_root: usize,
    /// Ordinal of the limiting root on the right event fiber.
    right_root: usize,
    /// Multiplicity group containing this open branch when generic fibers were reduced.
    factor_index: Option<usize>,
}

impl BivariateCurveArc {
    /// Root ordinal in the slab's left event fiber.
    pub fn left_root(&self) -> usize {
        self.left_root
    }

    /// Root ordinal in the slab's right event fiber.
    pub fn right_root(&self) -> usize {
        self.right_root
    }

    /// Index of this open branch's factor in the topology's repeated
    /// factorization, when one was required. A checked slab cannot cross a
    /// different factor before its event boundary.
    pub const fn repeated_factor_index(&self) -> Option<usize> {
        self.factor_index
    }
}

/// Complete ordered root graphs on one open projection cell.
#[derive(Clone, Debug, PartialEq)]
pub struct BivariateCurveSlab {
    /// Rational first coordinate strictly between the event isolators.
    sample: Real,
    /// Isolating intervals at the sample in increasing second-coordinate order.
    roots: Vec<IsolatedRootInterval>,
    /// Incidence for each sampled root in the same order.
    arcs: Vec<BivariateCurveArc>,
    /// Strip evidence at the left and right events, absent for a slab with no arcs.
    connections: [Option<BivariateConnectionStrip>; 2],
}

impl BivariateCurveSlab {
    /// Exact rational sample strictly between this slab's event parameters.
    pub fn sample(&self) -> &Real {
        &self.sample
    }

    /// Complete ordered roots on the sample fiber.
    pub fn roots(&self) -> &[IsolatedRootInterval] {
        &self.roots
    }

    /// Connections in root order. Slab `i` connects events `i` and `i + 1`.
    pub fn arcs(&self) -> &[BivariateCurveArc] {
        &self.arcs
    }

    /// Left and right event-connection evidence; absent only for an empty slab.
    pub fn connections(&self) -> &[Option<BivariateConnectionStrip>; 2] {
        &self.connections
    }
}

/// A whole-strip exclusion proof connecting ordered roots to an event fiber.
#[derive(Clone, Debug, PartialEq)]
pub struct BivariateConnectionStrip {
    /// Closed interval spanning the side sample and the event's isolating interval.
    first_interval: RealInterval,
    /// Rational side slice used for the closed root counts.
    sample: Real,
    /// Increasing horizontal levels with nonzero equation throughout the strip.
    separators: Vec<Real>,
    /// Number of side roots in each separator band after clipping to the domain.
    root_counts: Vec<usize>,
}

impl BivariateConnectionStrip {
    /// Interval containing the event parameter and this strip's rational slice.
    pub fn first_interval(&self) -> &RealInterval {
        &self.first_interval
    }

    /// Rational side slice on which the branch counts were certified.
    pub fn sample(&self) -> &Real {
        &self.sample
    }

    /// Horizontal levels proved root-free on the entire first-parameter interval.
    pub fn separators(&self) -> &[Real] {
        &self.separators
    }

    /// Branch count for each event root's separator band, clipped to the domain.
    pub fn root_counts(&self) -> &[usize] {
        &self.root_counts
    }

    /// Repeat each event root ordinal once per incident branch in ordinate order.
    fn root_indices(&self) -> impl Iterator<Item = usize> + '_ {
        self.root_counts
            .iter()
            .enumerate()
            .flat_map(|(index, &count)| std::iter::repeat_n(index, count))
    }
}

/// Source-bound complete graph of the zero set inside a rational rectangle.
///
/// Only the checked decomposition constructor creates this value. An event
/// root with no incident arc is an isolated contact unless it lies on a
/// retained vertical component. Both kinds remain in the graph.
/// Root order selects branches without replacing their defining relation by
/// polyline geometry. Persist the equation and domain and replay construction;
/// the private connectivity fields are not untrusted proof flags.
#[derive(Clone, Debug, PartialEq)]
pub struct BivariateCurveTopology {
    /// Original defining polynomial with exact rational coefficients and all multiplicities.
    equation: BivariatePolynomial,
    /// Checked multiplicities for the finite-fiber part when its generic roots repeat.
    repeated: Option<BivariateRepeatedFactorization>,
    /// First-coordinate content and whole vertical intervals discovered during decomposition.
    /// A single reserved slot keeps the optional owner fallible.
    vertical: Option<Box<[BivariateVerticalContent; 1]>>,
    /// Closed rectangle on which the graph is complete.
    domain: BivariateCurveDomain,
    /// Limits of the successful construction retained for source replay.
    config: BivariateTopologyConfig,
    /// Ascending coefficients of the square-free first-coordinate event polynomial.
    projection: Vec<Real>,
    /// Selected projection roots in domain order, each with its nonvertical point fiber.
    events: Vec<BivariateCurveFiber>,
    /// Ordered open cells between adjacent events, including cells with no branches.
    slabs: Vec<BivariateCurveSlab>,
}

impl BivariateCurveTopology {
    /// Construction controls retained for checked source replay.
    ///
    /// These limits describe the successful decomposition, not a certificate
    /// that an untrusted graph can bypass reconstruction or resource admission.
    pub const fn config(&self) -> BivariateTopologyConfig {
        self.config
    }

    /// Original equation with coefficients normalized exactly to rationals.
    pub fn equation(&self) -> &BivariatePolynomial {
        &self.equation
    }

    /// Equation used for geometric topology and differential queries.
    ///
    /// With [`Self::vertical_content`], multiply its square-free support
    /// by [`Self::graph_equation`], even when the residual graph has no
    /// repeated factors. Otherwise the graph equation alone suffices.
    /// For example, `x²y` on a box containing the origin has geometric
    /// equation `xy` and graph equation `y`. [`Self::equation`] retains
    /// all defining powers. Reduction makes no global square-free claim
    /// about factors outside the domain.
    pub fn geometric_equation(&self) -> &BivariatePolynomial {
        if let Some(vertical) = self.vertical_content() {
            return vertical.geometric_equation();
        }
        self.graph_equation()
    }

    /// Reduced equation for the nonvertical graph arcs and point fibers.
    /// Vertical intervals are additional components, never missing point roots.
    pub fn graph_equation(&self) -> &BivariatePolynomial {
        self.repeated.as_ref().map_or_else(
            || {
                self.vertical_content()
                    .map_or(&self.equation, |v| v.residual_equation())
            },
            |f| f.support(),
        )
    }

    /// Checked multiplicity evidence when repeated generic fibers were reduced.
    ///
    /// With vertical content this factors its residual equation; the exact
    /// original reconstruction also includes [`Self::vertical_content`].
    /// `None` means the graph equation already admitted finite-fiber topology
    /// without this reduction; it is not a claim of global square-freeness.
    pub fn repeated_factorization(&self) -> Option<&BivariateRepeatedFactorization> {
        self.repeated.as_ref()
    }

    /// Checked first-coordinate content and exact residual reconstruction.
    pub fn vertical_content(&self) -> Option<&BivariateVerticalContent> {
        self.vertical.as_ref().map(|owner| &owner[0])
    }

    /// Complete closed vertical components, ordered by their event parameters.
    pub fn vertical_components(&self) -> &[BivariateVerticalComponent] {
        self.vertical_content().map_or(&[], |v| v.components())
    }

    /// Complete queried domain.
    pub fn domain(&self) -> &BivariateCurveDomain {
        &self.domain
    }

    /// Square-free polynomial covering all projection events and vertical bounds.
    pub fn projection(&self) -> &[Real] {
        &self.projection
    }

    /// Ordered event parameters and nonvertical point fibers, including bounds.
    /// Retained vertical components name their event by index and cover the
    /// whole closed second interval in addition to these points.
    pub fn events(&self) -> &[BivariateCurveFiber] {
        &self.events
    }

    /// Slab `i` lies between events `i` and `i + 1`.
    pub fn slabs(&self) -> &[BivariateCurveSlab] {
        &self.slabs
    }

    /// Whether the whole queried zero set has no points or branches.
    pub fn is_empty(&self) -> bool {
        self.vertical_components().is_empty()
            && self.events.iter().all(|event| event.roots.is_empty())
            && self.slabs.iter().all(|slab| slab.arcs.is_empty())
    }

    /// Isolates a subsequent rational slice against the same retained equation.
    ///
    /// On an open slab the ordered roots select exactly the stored arc ordinals.
    /// An event slice includes all distinct contacts, including isolated ones.
    /// The returned intervals remain selected roots of this source fiber;
    /// their midpoints must not be used as authoritative coordinates.
    /// At a vertical component this finite query returns `VerticalComponent`;
    /// its whole interval is retained in [`Self::vertical_components`].
    /// A refused multiplicity table or root count prevents publication
    /// of the entire fiber, including roots already matched.
    pub fn rational_fiber(
        &self,
        parameter: &Real,
        config: AlgebraicFiberRootIsolationConfig,
    ) -> Result<BivariateCurveFiber, BivariateTopologyError> {
        let result = (|| {
            let parameter = Real::new(
                parameter
                    .exact_rational_normal_form()
                    .ok_or(BivariateTopologyError::UnsupportedCoefficient)?,
            );
            if order(&parameter, &self.domain.first[0])? == Ordering::Less
                || order(&parameter, &self.domain.first[1])? == Ordering::Greater
            {
                return Err(BivariateTopologyError::ParameterOutsideDomain);
            }
            let parameter = AlgebraicRootRepresentation::from_exact_value(&parameter)?;
            let roots = isolate(&self.equation, &parameter, &self.domain.second, config)?;
            let factor_indices = self
                .repeated
                .as_ref()
                .map(|f| multiplicity::root_factors(f, &parameter, &roots))
                .transpose()?;
            Ok(BivariateCurveFiber {
                roots,
                parameter,
                factor_indices,
            })
        })();
        if work_budget::exhaustion().is_some() {
            Err(BivariateTopologyError::BudgetExhausted)
        } else {
            result
        }
    }
}

/// Decomposes the real zero set of a rational-coefficient polynomial into finite-fiber
/// graphs and whole vertical intervals in a closed rational rectangle, retaining their
/// defining multiplicities. Event coordinates and fiber roots may be irrational.
///
/// All predicates and fiber computations are strict. Failure publishes no
/// partial graph. A zero resultant triggers a repeated-factor proof.
/// Projection rows preserve both horizontal boundaries, including when
/// a whole boundary is part of the zero set. A refused specialization,
/// separator or incidence table returns [`BivariateTopologyError::StorageUnavailable`].
/// A depth limit leaves the corresponding root proof incomplete.
pub fn decompose_bivariate_curve(
    equation: &BivariatePolynomial,
    domain: &BivariateCurveDomain,
    config: BivariateTopologyConfig,
) -> Result<BivariateCurveTopology, BivariateTopologyError> {
    let result = decompose(equation, domain, config);
    if work_budget::exhaustion().is_some() {
        Err(BivariateTopologyError::BudgetExhausted)
    } else {
        result
    }
}

/// Try finite fibers first. A whole vertical fiber triggers exact first-coordinate content extraction.
fn decompose(
    equation: &BivariatePolynomial,
    domain: &BivariateCurveDomain,
    config: BivariateTopologyConfig,
) -> Result<BivariateCurveTopology, BivariateTopologyError> {
    match decompose_finite(equation, domain, config, None) {
        Err(BivariateTopologyError::VerticalComponent) => {
            vertical::decompose(equation, domain, config)
        }
        result => result,
    }
}

/// Recover an exact rational coefficient or reject the input before projection.
fn rational(value: &Real) -> Result<Real, BivariateTopologyError> {
    value
        .exact_rational_normal_form()
        .map(Real::new)
        .ok_or(BivariateTopologyError::UnsupportedCoefficient)
}

/// Reserve all slots of a coefficient row or incidence table before
/// filling it. Scalar payloads and shared owners allocate separately.
fn topology_row<T>(length: usize) -> Result<Vec<T>, BivariateTopologyError> {
    crate::integer_interpolation::reserved_row(length)
        .map_err(|_| BivariateTopologyError::StorageUnavailable)
}

/// Normalize each stored coefficient over the rational field while preserving
/// its power indices. Discard the grid on a refused row or nonrational value.
fn rational_equation(
    equation: &BivariatePolynomial,
) -> Result<BivariatePolynomial, BivariateTopologyError> {
    let mut rows = topology_row(equation.coefficients.len())?;
    for source in &equation.coefficients {
        let mut row = topology_row(source.len())?;
        for value in source {
            row.push(rational(value)?);
        }
        rows.push(row);
    }
    Ok(BivariatePolynomial::new(rows))
}

/// A missing quotient can reject one proposed divisor. An unavailable
/// quotient row must instead stop the entire factor search.
fn checked_quotient(
    first: &BivariatePolynomial,
    second: &BivariatePolynomial,
) -> Result<Option<BivariatePolynomial>, BivariateTopologyError> {
    crate::curve_resultant::divide_bivariate_for_proof(first, second)
        .map_err(|_| BivariateTopologyError::StorageUnavailable)
}

/// Remove repeated event powers without discarding a refused proof row.
fn square_free_events(row: Vec<Real>) -> Result<Vec<Real>, BivariateTopologyError> {
    square_free_part(row, STRICT).map_err(|error| match error {
        crate::root_isolation::SturmError::StorageUnavailable => {
            BivariateTopologyError::StorageUnavailable
        }
        _ => BivariateTopologyError::Undecided,
    })
}

/// Require a completed resultant before testing for a repeated or
/// common component. Storage refusal and work exhaustion remain
/// retryable even when the projected coefficients are absent.
fn require_projection(
    status: CurveIntersectionResultantStatus,
) -> Result<(), BivariateTopologyError> {
    match status {
        CurveIntersectionResultantStatus::Constructed => Ok(()),
        CurveIntersectionResultantStatus::StorageUnavailable => {
            Err(BivariateTopologyError::StorageUnavailable)
        }
        CurveIntersectionResultantStatus::BudgetExhausted => {
            Err(BivariateTopologyError::BudgetExhausted)
        }
        CurveIntersectionResultantStatus::DegreeBoundExceeded => {
            Err(BivariateTopologyError::DegreeLimit)
        }
        _ => Err(BivariateTopologyError::Undecided),
    }
}

/// Project the residual equation, isolate closed fibers and join their ordered branches.
/// Reserve the event, slab and arc tables from completed counts.
/// Extra first-coordinate roots split the slabs at vertical attachments. A zero
/// resultant with the ordinate derivative triggers checked multiplicity reduction before lifting.
fn decompose_finite(
    equation: &BivariatePolynomial,
    domain: &BivariateCurveDomain,
    config: BivariateTopologyConfig,
    extra_projection: Option<&[Real]>,
) -> Result<BivariateCurveTopology, BivariateTopologyError> {
    work_budget::consume(WorkKind::AlgebraicPromotion, 1)
        .map_err(|_| BivariateTopologyError::BudgetExhausted)?;
    if equation.coefficients.len().saturating_sub(1) > config.max_axis_degree
        || equation
            .coefficients
            .iter()
            .any(|row| row.len().saturating_sub(1) > config.max_axis_degree)
    {
        return Err(BivariateTopologyError::DegreeLimit);
    }
    let equation = rational_equation(equation)?;
    let domain = BivariateCurveDomain {
        first: [rational(&domain.first[0])?, rational(&domain.first[1])?],
        second: [rational(&domain.second[0])?, rational(&domain.second[1])?],
    };
    if order(&domain.first[0], &domain.first[1])? != Ordering::Less
        || order(&domain.second[0], &domain.second[1])? != Ordering::Less
    {
        return Err(BivariateTopologyError::InvalidDomain);
    }
    let degree = equation
        .coefficients
        .iter()
        .map(|row| trim_structural_leading_zeros(row).len())
        .max()
        .unwrap_or(0);
    if degree == 0 || equation.coefficients.iter().all(|row| is_zero(row)) {
        return Err(BivariateTopologyError::ZeroPolynomial);
    }
    if config.max_projection_degree < 2 {
        return Err(BivariateTopologyError::DegreeLimit);
    }
    let mut projection = power_product(
        &[-domain.first[0].clone(), Real::one()],
        &[-domain.first[1].clone(), Real::one()],
    )?;
    if let Some(factor) = extra_projection {
        add_projection(&mut projection, factor, config)?;
    }
    // First-coordinate-only equations also need the closed projection census.
    // A live root yields an identically zero fiber below; no roots means empty.
    if degree > 1 {
        let derivative = equation
            .partial_derivative(CurveResultantParameter::Second)
            .map_err(|_| BivariateTopologyError::StorageUnavailable)?;
        let resultant = resultant_bivariate_polynomial_system(
            &equation,
            &derivative,
            FIRST,
            CurveIntersectionResultantConfig {
                max_resultant_degree: config.max_projection_degree,
                ..CurveIntersectionResultantConfig::default()
            },
        );
        require_projection(resultant.status)?;
        if is_zero(&resultant.resultant_coefficients) {
            let repeated = multiplicity::factor(&equation, config)?;
            let mut topology =
                decompose_finite(repeated.support(), &domain, config, extra_projection)?;
            if topology.repeated.is_some() {
                return Err(BivariateTopologyError::Undecided);
            }
            multiplicity::assign(&mut topology, &repeated)?;
            topology.equation = equation;
            topology.repeated = Some(repeated);
            return Ok(topology);
        }
        add_projection(&mut projection, &resultant.resultant_coefficients, config)?;
        let leading = bivariate_second_parameter_coefficient(&equation, degree - 1)?;
        add_projection(&mut projection, &leading, config)?;
    }
    for boundary in &domain.second {
        let polynomial = bivariate_specialize_second(&equation, boundary)?;
        if is_zero(&polynomial) {
            // A horizontal component persists in every closed fiber. It has
            // no discrete boundary-entry events; contacts with other branches
            // are already zeros of resultant(F, F_y). Keep F unchanged, and
            // let the closed root counts and separator proofs retain the arc.
            continue;
        }
        add_projection(&mut projection, &polynomial, config)?;
    }
    // Isolate in the second variable of a one-row grid. Recover the
    // original projection buffer before copying it into each selector.
    let mut rows = topology_row(1)?;
    rows.push(projection);
    let mut projection_equation = BivariatePolynomial::new(rows);
    let zero = AlgebraicRootRepresentation::from_exact_value(&Real::zero())?;
    let intervals = isolate(&projection_equation, &zero, &domain.first, config.fiber)?;
    let projection = projection_equation
        .coefficients
        .pop()
        .expect("one projection row");
    let mut parameters = topology_row(intervals.len())?;
    for (index, interval) in intervals.into_iter().enumerate() {
        let mut root = AlgebraicRootRepresentation {
            interval_index: index,
            polynomial_coefficients: crate::root_isolation::copy_row(&projection)?,
            interval,
            validation: crate::algebraic::AlgebraicRootValidationReport::valid(),
            ..zero
        };
        root.validation = validate_algebraic_root_representation(&root, STRICT);
        if !root.is_valid() {
            return Err(BivariateTopologyError::Undecided);
        }
        parameters.push(root);
    }
    for i in 1..parameters.len() {
        for round in 0..=config.max_refinement_rounds {
            if order(
                &parameters[i - 1].interval.upper,
                &parameters[i].interval.lower,
            )? == Ordering::Less
            {
                break;
            }
            if round == config.max_refinement_rounds {
                return Err(BivariateTopologyError::RefinementLimit);
            }
            refine_parameter(&mut parameters[i - 1])?;
            refine_parameter(&mut parameters[i])?;
        }
    }
    let mut events = topology_row(parameters.len())?;
    for parameter in parameters {
        events.push(BivariateCurveFiber {
            roots: isolate(&equation, &parameter, &domain.second, config.fiber)?,
            parameter,
            factor_indices: None,
        });
    }
    let mut slabs = topology_row(events.len().saturating_sub(1))?;
    for index in 0..events.len().saturating_sub(1) {
        let sample = midpoint(
            &events[index].parameter.interval.upper,
            &events[index + 1].parameter.interval.lower,
        )?;
        let roots = isolate(
            &equation,
            &AlgebraicRootRepresentation::from_exact_value(&sample)?,
            &domain.second,
            config.fiber,
        )?;
        let left = connect(
            &equation,
            &domain,
            &mut events[index],
            &sample,
            roots.len(),
            config,
        )?;
        let right = connect(
            &equation,
            &domain,
            &mut events[index + 1],
            &sample,
            roots.len(),
            config,
        )?;
        // Both connections certify exactly the slab root count.
        let mut arcs = topology_row(roots.len())?;
        arcs.extend(
            left.iter()
                .flat_map(BivariateConnectionStrip::root_indices)
                .zip(
                    right
                        .iter()
                        .flat_map(BivariateConnectionStrip::root_indices),
                )
                .map(|(left_root, right_root)| BivariateCurveArc {
                    left_root,
                    right_root,
                    factor_index: None,
                }),
        );
        slabs.push(BivariateCurveSlab {
            sample,
            roots,
            arcs,
            connections: [left, right],
        });
    }
    Ok(BivariateCurveTopology {
        equation,
        repeated: None,
        vertical: None,
        domain,
        config,
        projection,
        events,
        slabs,
    })
}

/// Compare exact coordinates under the strict policy and propagate an undecided order.
fn order(first: &Real, second: &Real) -> Result<Ordering, BivariateTopologyError> {
    strict_compare_reals(first, second).ok_or(BivariateTopologyError::Undecided)
}

/// Bisect a pair of rational bounds for a new interior sample or isolation candidate.
fn midpoint(first: &Real, second: &Real) -> Result<Real, BivariateTopologyError> {
    ((first + second) / Real::from(2)).map_err(|_| BivariateTopologyError::Undecided)
}

/// Test whether every coefficient is structurally zero, including the empty polynomial.
fn is_zero(polynomial: &[Real]) -> bool {
    polynomial.iter().all(Real::definitely_zero)
}

/// Admit the unreduced product degree, multiply by a nonconstant event factor and remove repeated powers.
fn add_projection(
    projection: &mut Vec<Real>,
    factor: &[Real],
    config: BivariateTopologyConfig,
) -> Result<(), BivariateTopologyError> {
    let factor = trim_structural_leading_zeros(factor);
    if factor.len() <= 1 {
        return Ok(());
    }
    // Admit the unreduced product before allocating it. Square-free reduction
    // then keeps repeated boundary/critical factors out of subsequent lifts.
    if projection
        .len()
        .saturating_add(factor.len())
        .saturating_sub(2)
        > config.max_projection_degree
    {
        return Err(BivariateTopologyError::DegreeLimit);
    }
    *projection = square_free_events(power_product(projection, factor)?)?;
    Ok(())
}

/// Preserve retryable failures before inspecting a fiber's certainty
/// or interval payload. A depth limit is local to the isolator.
/// Other statuses establish no incidence when a refinement failed.
fn fiber_failure(status: AlgebraicFiberRootIsolationStatus) -> BivariateTopologyError {
    match status {
        AlgebraicFiberRootIsolationStatus::DepthLimit => BivariateTopologyError::RefinementLimit,
        AlgebraicFiberRootIsolationStatus::StorageUnavailable => {
            BivariateTopologyError::StorageUnavailable
        }
        AlgebraicFiberRootIsolationStatus::BudgetExhausted => {
            BivariateTopologyError::BudgetExhausted
        }
        _ => BivariateTopologyError::Undecided,
    }
}

/// Isolate the distinct ordinate roots on a closed fiber and translate isolation status to topology errors.
fn isolate(
    equation: &BivariatePolynomial,
    parameter: &AlgebraicRootRepresentation,
    interval: &[Real; 2],
    config: AlgebraicFiberRootIsolationConfig,
) -> Result<Vec<IsolatedRootInterval>, BivariateTopologyError> {
    let report = isolate_bivariate_fiber_roots_at_algebraic_parameter(
        equation,
        FIRST,
        parameter,
        &interval[0],
        &interval[1],
        config,
        STRICT,
    );
    match report.status {
        AlgebraicFiberRootIsolationStatus::Isolated
        | AlgebraicFiberRootIsolationStatus::NoRoots
            if report.certainty == Certainty::Exact =>
        {
            Ok(report.intervals)
        }
        AlgebraicFiberRootIsolationStatus::IdenticallyZeroFiber
            if report.certainty == Certainty::Exact =>
        {
            Err(BivariateTopologyError::VerticalComponent)
        }
        status => Err(fiber_failure(status)),
    }
}

/// Refine the selected projection root once and revalidate its updated isolating interval.
fn refine_parameter(root: &mut AlgebraicRootRepresentation) -> Result<(), BivariateTopologyError> {
    let report = refine_isolated_univariate_polynomial_interval(
        &root.polynomial_coefficients,
        &root.interval,
        RootIsolationConfig {
            policy: STRICT,
            max_interval_width: None,
            max_refinement_steps: 1,
        },
    );
    if report.status == IsolatedRootRefinementStatus::BudgetExhausted {
        return Err(BivariateTopologyError::BudgetExhausted);
    }
    if report.status == IsolatedRootRefinementStatus::StorageUnavailable {
        return Err(BivariateTopologyError::StorageUnavailable);
    }
    if !matches!(
        report.status,
        IsolatedRootRefinementStatus::Refined | IsolatedRootRefinementStatus::ExactRoot
    ) {
        return Err(BivariateTopologyError::Undecided);
    }
    root.interval = report
        .refined_interval
        .ok_or(BivariateTopologyError::Undecided)?;
    root.validation = validate_algebraic_root_representation(root, STRICT);
    if root.is_valid() {
        Ok(())
    } else {
        Err(BivariateTopologyError::Undecided)
    }
}

/// Determine the sign at an exact ordinate using the selected event's
/// algebraic field. A refused specialization or field operation supplies
/// no evidence of incidence. Preserve work and storage failures separately.
fn fiber_sign(
    equation: &BivariatePolynomial,
    parameter: &AlgebraicRootRepresentation,
    value: &Real,
) -> Result<Ordering, BivariateTopologyError> {
    use crate::algebraic_fiber::AlgebraicFieldError;
    let failure = |error| match error {
        AlgebraicFieldError::StorageUnavailable => BivariateTopologyError::StorageUnavailable,
        AlgebraicFieldError::BudgetExhausted => BivariateTopologyError::BudgetExhausted,
        AlgebraicFieldError::DivisionByZero
        | AlgebraicFieldError::InvalidEvidence
        | AlgebraicFieldError::Undecided => BivariateTopologyError::Undecided,
    };
    let mut field = AlgebraicField::new(parameter).map_err(failure)?;
    let numerator = bivariate_specialize_second(equation, value)?;
    let mut denominator = topology_row(1)?;
    denominator.push(Real::one());
    let value = field
        .rational_function(parameter, numerator, denominator)
        .map_err(failure)?;
    field.sign(&value).map_err(failure)
}

/// Require an exact distinct-root count before attributing an incidence
/// or choosing a separator. Neither a provisional count nor a non-counted
/// status proves emptiness. Preserve the two retryable resource failures.
fn require_fiber_count(
    report: &AlgebraicFiberRootCountReport,
) -> Result<usize, BivariateTopologyError> {
    match report.status {
        AlgebraicFiberRootCountStatus::StorageUnavailable => {
            Err(BivariateTopologyError::StorageUnavailable)
        }
        AlgebraicFiberRootCountStatus::BudgetExhausted => {
            Err(BivariateTopologyError::BudgetExhausted)
        }
        AlgebraicFiberRootCountStatus::Counted if report.certainty == Certainty::Exact => report
            .distinct_root_count
            .ok_or(BivariateTopologyError::Undecided),
        _ => Err(BivariateTopologyError::Undecided),
    }
}

/// Use a root-free domain edge directly. At a boundary root, search for an exterior
/// level with only that root in the intervening closed interval, starting one unit away.
fn outer_separator(
    equation: &BivariatePolynomial,
    parameter: &AlgebraicRootRepresentation,
    boundary: &Real,
    lower: bool,
    config: BivariateTopologyConfig,
) -> Result<Real, BivariateTopologyError> {
    if fiber_sign(equation, parameter, boundary)? != Ordering::Equal {
        return Ok(boundary.clone());
    }
    let mut distance = Real::one();
    for round in 0..=config.max_refinement_rounds {
        let candidate = if lower {
            boundary - &distance
        } else {
            boundary + &distance
        };
        let (lo, hi) = if lower {
            (&candidate, boundary)
        } else {
            (boundary, &candidate)
        };
        let report = count_bivariate_fiber_roots_at_algebraic_parameter_closed(
            equation, FIRST, parameter, lo, hi, STRICT,
        );
        if require_fiber_count(&report)? == 1
            && fiber_sign(equation, parameter, &candidate)? != Ordering::Equal
        {
            return Ok(candidate);
        }
        if round == config.max_refinement_rounds {
            break;
        }
        work_budget::consume(WorkKind::RootRefinement, 1)
            .map_err(|_| BivariateTopologyError::BudgetExhausted)?;
        distance = midpoint(&Real::zero(), &distance)?;
    }
    Err(BivariateTopologyError::RefinementLimit)
}

/// Bracket every event root by horizontal levels on which the event equation is nonzero.
/// Refine adjacent isolators when their middle level cannot yet separate them.
/// Reserve the two outer levels and one level per adjacent pair before
/// testing the first boundary. Preserve refiner storage and work failures.
fn separators(
    equation: &BivariatePolynomial,
    domain: &BivariateCurveDomain,
    event: &mut BivariateCurveFiber,
    config: BivariateTopologyConfig,
) -> Result<Vec<Real>, BivariateTopologyError> {
    let mut values = topology_row(event.roots.len().saturating_add(1))?;
    values.push(outer_separator(
        equation,
        &event.parameter,
        &domain.second[0],
        true,
        config,
    )?);
    let mut refiner = AlgebraicFiberRootRefiner::try_new(equation, FIRST, &event.parameter, STRICT)
        .map_err(|report| fiber_failure(report.status))?;
    for index in 1..event.roots.len() {
        for round in 0..=config.max_refinement_rounds {
            let first = &event.roots[index - 1].upper;
            let second = &event.roots[index].lower;
            let candidate = midpoint(first, second)?;
            if order(first, second)? != Ordering::Greater
                && fiber_sign(equation, &event.parameter, &candidate)? != Ordering::Equal
            {
                values.push(candidate);
                break;
            }
            if round == config.max_refinement_rounds {
                return Err(BivariateTopologyError::RefinementLimit);
            }
            for root in &mut event.roots[index - 1..=index] {
                let mut report = refiner.refine(root, 1);
                if report.status != AlgebraicFiberRootIsolationStatus::Isolated
                    || report.certainty != Certainty::Exact
                {
                    return Err(fiber_failure(report.status));
                }
                *root = report
                    .intervals
                    .pop()
                    .ok_or(BivariateTopologyError::Undecided)?;
            }
        }
    }
    values.push(outer_separator(
        equation,
        &event.parameter,
        &domain.second[1],
        false,
        config,
    )?);
    Ok(values)
}

/// Narrow a strip toward the event until all separators exclude zero throughout it.
/// Count each clipped band on the rational side and require the total slab root count.
/// A refused separator specialization drops the strip before counting any band.
fn connect(
    equation: &BivariatePolynomial,
    domain: &BivariateCurveDomain,
    event: &mut BivariateCurveFiber,
    sample: &Real,
    count: usize,
    config: BivariateTopologyConfig,
) -> Result<Option<BivariateConnectionStrip>, BivariateTopologyError> {
    if count == 0 {
        return Ok(None);
    }
    if event.roots.is_empty() {
        // A bounded continuous root graph must limit to a zero on the event.
        return Err(BivariateTopologyError::Undecided);
    }
    let separators = separators(equation, domain, event, config)?;
    let mut polynomials = topology_row(separators.len())?;
    for y in &separators {
        polynomials.push(bivariate_specialize_second(equation, y)?);
    }
    let from_right = order(sample, &event.parameter.interval.upper)? == Ordering::Greater;
    let mut candidate = sample.clone();
    for round in 0..=config.max_refinement_rounds {
        let strip = RealInterval {
            lower: if from_right {
                event.parameter.interval.lower.clone()
            } else {
                candidate.clone()
            },
            upper: if from_right {
                candidate.clone()
            } else {
                event.parameter.interval.upper.clone()
            },
        };
        let separated = polynomials.iter().all(|polynomial| {
            RealInterval::evaluate_power_basis(polynomial, &strip)
                .and_then(|bound| bound.strict_nonzero_sign())
                .is_some()
        });
        if separated {
            // No branch can cross a separator anywhere in this strip. Root
            // counts on the rational side therefore give exact event incidence.
            let parameter = AlgebraicRootRepresentation::from_exact_value(&candidate)?;
            let mut root_counts = topology_row(separators.len().saturating_sub(1))?;
            for pair in separators.windows(2) {
                let lower = if order(&pair[0], &domain.second[0])? == Ordering::Less {
                    &domain.second[0]
                } else {
                    &pair[0]
                };
                let upper = if order(&pair[1], &domain.second[1])? == Ordering::Greater {
                    &domain.second[1]
                } else {
                    &pair[1]
                };
                let report = count_bivariate_fiber_roots_at_algebraic_parameter_closed(
                    equation, FIRST, &parameter, lower, upper, STRICT,
                );
                root_counts.push(require_fiber_count(&report)?);
            }
            if root_counts
                .iter()
                .try_fold(0usize, |sum, &n| sum.checked_add(n))
                != Some(count)
            {
                return Err(BivariateTopologyError::Undecided);
            }
            return Ok(Some(BivariateConnectionStrip {
                first_interval: strip,
                sample: candidate,
                separators,
                root_counts,
            }));
        }
        if round == config.max_refinement_rounds {
            return Err(BivariateTopologyError::RefinementLimit);
        }
        work_budget::consume(WorkKind::RootRefinement, 1)
            .map_err(|_| BivariateTopologyError::BudgetExhausted)?;
        if let Some(exact) = event.parameter.exact_point_witness() {
            candidate = midpoint(exact, &candidate)?;
        } else {
            refine_parameter(&mut event.parameter)?;
            // Move toward the selected root, staying on the proved same side.
            let bound = if from_right {
                &event.parameter.interval.upper
            } else {
                &event.parameter.interval.lower
            };
            candidate = midpoint(bound, &candidate)?;
        }
    }
    Err(BivariateTopologyError::RefinementLimit)
}

/// A separator may consume zero only from a completed exact count.
/// Preserve the failure status even if an inconsistent report carries
/// a numeric payload. The retry counts the two roots of y²−1.
#[test]
fn fiber_count_requires_exact_completion() {
    use AlgebraicFiberRootCountStatus as Status;
    use BivariateTopologyError as Error;
    let equation = BivariatePolynomial::new(vec![vec![Real::from(-1), Real::zero(), Real::one()]]);
    let parameter = AlgebraicRootRepresentation::from_exact_value(&Real::zero()).unwrap();
    let count = || {
        count_bivariate_fiber_roots_at_algebraic_parameter_closed(
            &equation,
            FIRST,
            &parameter,
            &Real::from(-1),
            &Real::one(),
            STRICT,
        )
    };
    let mut report = count();
    assert_eq!(require_fiber_count(&report), Ok(2));
    for (status, expected) in [
        (Status::StorageUnavailable, Error::StorageUnavailable),
        (Status::BudgetExhausted, Error::BudgetExhausted),
        (Status::Undecided, Error::Undecided),
        (Status::IdenticallyZeroFiber, Error::Undecided),
    ] {
        report.status = status;
        assert_eq!(require_fiber_count(&report), Err(expected));
    }
    report.status = Status::Counted;
    report.certainty = Certainty::Approximate;
    assert_eq!(require_fiber_count(&report), Err(Error::Undecided));
    report.certainty = Certainty::Exact;
    report.distinct_root_count = None;
    assert_eq!(require_fiber_count(&report), Err(Error::Undecided));
    assert_eq!(require_fiber_count(&count()), Ok(2));
}

/// Initial isolation and separator refinement use the same three retry
/// outcomes. An unproved fiber remains undecided even with no intervals.
#[test]
fn specialization_refiner_failures() {
    use AlgebraicFiberRootIsolationStatus as Status;
    use BivariateTopologyError as Error;
    for (status, expected) in [
        (Status::DepthLimit, Error::RefinementLimit),
        (Status::StorageUnavailable, Error::StorageUnavailable),
        (Status::BudgetExhausted, Error::BudgetExhausted),
        (Status::Undecided, Error::Undecided),
    ] {
        assert_eq!(fiber_failure(status), expected);
    }
}
