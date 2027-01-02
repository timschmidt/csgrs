//! Native graph branches of a certified bivariate zero set.

use super::*;
use crate::bezier_algebraic_image::parameter_representation;
use crate::bezier_offset::BezierSimilarityPoint2;
use crate::policy::optional_predicate;
use crate::polynomial_point::PolynomialPoint2;
use crate::{CurveLocation2, CurvePointLocations2, CurveSpanRange2};
use crate::{UncertaintyReason, storage};
use hyperlimit::Certainty;
use hypersolve::bivariate_topology::{
    BivariateCurveDomain, BivariateCurveTopology, BivariateTopologyError, decompose_bivariate_curve,
};
use hypersolve::{
    AlgebraicFiberRootIsolationConfig, AlgebraicFiberRootIsolationStatus,
    AlgebraicRootRepresentation, CurveResultantParameter,
    isolate_bivariate_fiber_roots_at_algebraic_parameter,
};
use std::cmp::Ordering;

#[path = "polynomial_curve_projection.rs"]
mod projection;

#[path = "polynomial_curve_differential.rs"]
mod differential;

#[path = "polynomial_curve_abscissa.rs"]
mod abscissa;

#[path = "polynomial_curve_selected_circle.rs"]
mod selected_circle;

#[path = "polynomial_curve_selected_chord.rs"]
mod selected_chord;

#[path = "polynomial_curve_mapped_chord.rs"]
mod mapped_chord;

#[path = "polynomial_curve_mapped_components.rs"]
mod mapped_components;

/// The complete zero set of one admitted polynomial in a closed rectangle.
///
/// This is a curve collection, not a filled region. Every solver graph arc is
/// retained as a native [`Curve2`]; event roots without an incident arc are
/// retained separately. Singular contacts can join several branch endpoints.
/// Whole vertical components use an exchanged graph chart and an exact
/// reflection. The original chart's branches precede exchanged components;
/// their parameters and slab/root indices belong to their own source charts.
/// Solver degree/refinement limits apply to both decompositions. Their counters
/// do not bound total work, coefficient size, memory or cancellation latency.
#[derive(Clone, Debug)]
pub struct PolynomialCurveSet2 {
    /// Original projection chart, including vertical content and the solver's incidence records.
    source: Shared<PolynomialCurveSource2>,
    /// Original graph arcs in slab/root order, followed by selected arcs from the exchanged chart.
    curves: Vec<Curve2>,
    /// Event fibers in the original chart with no incident arc or whole vertical component.
    isolated_points: Vec<CurvePoint2>,
}

/// Equation, topology and evaluation limits shared by branches of one projection chart.
#[derive(Debug, PartialEq)]
pub(crate) struct PolynomialCurveSource2 {
    /// Decomposition in this chart's coordinates, including its full input equation.
    topology: BivariateCurveTopology,
    /// Isolation limits used for subsequent fiber evaluation and recorded for replay.
    fiber_config: AlgebraicFiberRootIsolationConfig,
}

impl PolynomialCurveSource2 {
    /// Remove the vertical content for point-fiber queries. The residual retains
    /// the defining powers and remains meaningful on a whole vertical component.
    fn fiber_equation(&self) -> &hypersolve::BivariatePolynomial {
        self.topology.vertical_content().map_or_else(
            || self.topology.equation(),
            |content| content.residual_equation(),
        )
    }
}

/// One selected graph branch, its source chart, and its composed image map.
///
/// The parameter is the first coordinate of the source polynomial, including
/// after reversal and similarity transforms. Endpoints retain the selected
/// event fiber; interior points retain the branch's ordered fiber root.
/// Repeated defining factors retain their original equation and checked
/// multiplicity groups in the shared topology. [`Self::defining_exponent`]
/// identifies this open branch's factor power. Geometric differentials and
/// incidence use its reduced support; winding and endpoint contact orders
/// remain separate. Native replay reconstructs the factors from the source.
/// Interior abscissas can also retain a rational source expression over one
/// selected algebraic parameter. Fiber pullback preserves that base, the
/// original denominator guard and the branch's ordered root; subsequent
/// abscissa queries can reuse the same source without coordinate elimination.
/// Source-bound rational queries over retained selected fields also supply
/// abscissas. Their fibers use the shared ordered-field Sturm solver and retain
/// the original query, polynomial, singleton and branch ordinal. Native rational
/// base charts keep their existing pullback path; no global coordinate projection
/// is required. Geometric point-ordered charts without a scalar recipe remain blocked.
/// [`Curve2::point_locations`] consumes native and retained points in the
/// original graph chart and its invertible similarities, preserving closed
/// selected boundaries. Incidence validates the selected branch, so another
/// root of the same equation is not an incident point. Rational image queries
/// report every finite visit and proved whole constant images. Constant-image
/// queries also retain complete punctured domains when exact guard factoring
/// and root isolation complete. Other continuous sections and unresolved shared
/// components remain explicit blockers.
/// Regular derivatives and smooth-event tangent directions retain that joint
/// source. At a smooth source point with stationary image,
/// [`Self::tangent_direction_at`] uses the first nonzero image derivative
/// when it determines a consistent traversal direction.
/// Source branches and their retained rational or algebraic similarities
/// intersect authored native lines, including exact algebraic coordinates and selected
/// restrictions, through [`Curve2::intersect_curve`] and
/// [`Curve2::intersection_topology`]. Scalar and selected-field decisions must
/// succeed exactly; unresolved predicates retain their typed blockers.
/// Native-line sections also consume rational map definitions proved to be
/// rational-coefficient similarities. These query views keep the original
/// maps and their denominator guards. Other retained rational map chains and
/// final similarities section native lines through exact pullbacks, including
/// isolated pullback points, when the pullback decomposition and selected-fiber
/// predicates complete. Common components remain typed. Equal image chains
/// share source incidence only after a joint-domain injectivity proof;
/// distinct affine charts validate resultant candidates on both branches.
/// Selected-point inverse queries reuse exact construction paths under the
/// same injectivity requirement, or isolate and validate scalar-point sections.
/// Generated chords keep point-based parameters when a retained native support
/// or represented constant abscissa certifies the line in either chart.
/// Equations independent of the source abscissa also certify constant selected
/// components without materializing their ordinates. Other finite generated
/// chords use exact coefficient-field substitution, original branch selection
/// and point-based chord parameters. A global component identity and a checked
/// slab sample establish overlap. A selected chord can also overlap an injective
/// rational image when the pulled-back line contains the entire selected branch.
/// Its finite interval is clipped on the chord and each required inverse is
/// checked on the original branch. Retracing images need their own monotone
/// pieces. Singular tangent signs may remain unknown.
/// A common line component keeps its overlap correspondence; other selected
/// branches keep their finite contacts with that component. Selected
/// polynomial pairs also intersect in a shared rational similarity chart,
/// retaining common-component correspondences and isolated contacts on the
/// original source domains. Contact incidence can be complete while a singular
/// tangent sign remains unclassified. Rational-span sections use homogeneous
/// substitution and original fiber selection, including rational similarities.
/// Common components retain monotone abscissa correspondences in the original
/// local span charts. Poles, selected parameters and strict predicates retain
/// their existing guards and limits. General constant-abscissa/collapsed traces,
/// other image maps, unresolved singular limits and rational Bézier promotion
/// of the polynomial branch retain typed blockers.
/// Closed graph boundaries also enter [`crate::CurveRegion2`]'s shared
/// arrangement, retaining these same supports through classification,
/// Booleans, reconstruction and supported similarities. Those operations
/// still require complete pair incidence and exact selected-field decisions;
/// this carrier does not establish general implicit-region closure. Trim-only
/// Euclidean chord setbacks retain selected circle cuts and generated chord
/// evidence. Multiple finite candidates keep the existing explicit selection
/// contract. Finite display projection bounds whole selected subarcs and retains
/// the exact source; SVG graphs reconstruct the defining topology and trims.
/// Projection limits do not bound total arithmetic or memory. Nonzero offsets,
/// circular fillets and branch extension retain their capability blockers.
#[derive(Clone, Debug, PartialEq)]
pub struct PolynomialCurveBranch2 {
    /// Native chart whose ordered fibers select this branch, shared with its restrictions.
    source: Shared<PolynomialCurveSource2>,
    /// Open projection slab between adjacent event parameters in the source chart.
    slab: usize,
    /// Ordinal of the branch among this slab's ordered graph arcs.
    root: usize,
    /// Closed restriction in increasing source abscissa, independent of traversal.
    pub(super) range: CurveParameterRange2,
    /// Current image points at the lower and upper ends of the source restriction.
    endpoints: [CurvePoint2; 2],
    /// Optional final similarity applied after every retained rational map.
    transform: Option<Similarity2>,
    /// Immutable guarded maps in application order. A plain graph needs
    /// no map allocation. Trims, reversals and outer similarities share
    /// the entire list, including earlier similarities folded into it.
    maps: Option<Shared<[crate::RationalMap2]>>,
    /// Traverse from the upper to the lower endpoint while keeping the source parameterization.
    pub(super) reversed: bool,
}

/// One point of a graph branch on a line in its current image plane.
#[derive(Debug)]
pub(crate) struct PolynomialLineSection2 {
    /// The source abscissa, or the retained boundary parameter it equals.
    pub(crate) parameter: CurveParameter2,
    /// The branch's correlated fiber point.
    pub(crate) point: CurvePoint2,
    /// Sign of `t x d` for the branch tangent `t` toward increasing source
    /// abscissa and the line's direction `d`. `Zero` is a certified tangency;
    /// `None` leaves the contact unclassified.
    pub(crate) cross: Option<RealSign>,
}

/// A finite section, or a certified common supporting line. The latter still
/// needs both active domains clipped before publishing an overlap or contact.
pub(crate) enum PolynomialLineSections2 {
    /// Discrete intersections in the current chart, possibly empty. A point can have an
    /// unresolved tangent orientation.
    Isolated(
        /// Selected abscissas paired with their correlated point images and available
        /// crossing signs.
        Vec<PolynomialLineSection2>,
    ),
    /// Source abscissas at the authored line's parameters zero and one.
    SharedLine(
        /// Images of line coordinates zero and one in the branch chart, preserving the
        /// line's orientation.
        [Real; 2],
    ),
}

/// A rational coordinate in the original chart, with its unsimplified denominator.
type CoordinateForm = (
    hypersolve::BivariatePolynomial,
    hypersolve::BivariatePolynomial,
);

/// Exact sign queries of a branch point against one line.
struct LineSectionForms {
    /// Constant denominator used to query polynomial signs through the rational form
    /// evaluator.
    one: hypersolve::BivariatePolynomial,
    /// Partial derivative of the graph equation in the fiber direction, used to orient
    /// transverse crossings toward increasing abscissa.
    fy: hypersolve::BivariatePolynomial,
    /// For a non-vertical line, `dy*x - dx*y + (dx*y0 - dy*x0)`, which
    /// vanishes exactly on the line, and `dy*F_y + dx*F_x`.
    sloped: Option<[hypersolve::BivariatePolynomial; 2]>,
}

/// Distinguish an optional tangent classification from a refused proof.
fn optional_cross_sign(sign: Classification<RealSign>) -> ExactCurveResult<Option<RealSign>> {
    decided(crate::policy::optional_predicate(sign))
}

/// Reverse the orientation of a signed contact while retaining zero for tangency.
fn negate(sign: RealSign) -> RealSign {
    match sign {
        RealSign::Positive => RealSign::Negative,
        RealSign::Negative => RealSign::Positive,
        RealSign::Zero => RealSign::Zero,
    }
}

/// Attribute an undecided graph query to implicit polynomial evaluation, preserving the
/// predicate or resource reason.
fn blocked(reason: UncertaintyReason) -> ExactCurveError {
    ExactCurveError::blocked(
        CurveOperation2::Evaluation,
        CurveFamily2::ImplicitPolynomial,
        reason,
    )
}

/// A checked polynomial grid could not be reserved during a graph query.
fn row_failure(_: std::collections::TryReserveError) -> ExactCurveError {
    blocked(UncertaintyReason::StorageUnavailable)
}

/// Report invalid branch data or construction under implicit polynomial evaluation with
/// the original cause.
fn invalid(cause: CurveError) -> ExactCurveError {
    ExactCurveError::invalid(
        CurveOperation2::Evaluation,
        CurveFamily2::ImplicitPolynomial,
        cause,
    )
}

/// Require a decided value before consuming a branch predicate. Preserve uncertainty as
/// an evaluation blocker.
fn decided<T>(value: Classification<T>) -> ExactCurveResult<T> {
    match value {
        Classification::Decided(value) => Ok(value),
        Classification::Uncertain(reason) => Err(blocked(reason)),
    }
}

/// A section owns its coefficient rows and unpublished contacts. A refused
/// reservation blocks the polynomial evaluation. Poll for cancellation after
/// allocation, including when the caller could otherwise return immediately.
fn section_storage<T>(value: Classification<T>) -> ExactCurveResult<T> {
    decided(crate::policy::classification_after_work(value))
}

/// A substituted constant can vanish through an algebraic relation that is
/// not a structural zero. Certify a nonzero coefficient or every zero before
/// distinguishing a finite section from a common supporting component.
pub(crate) fn polynomial_is_zero(
    coefficients: &[Real],
    policy: &CurveContext,
) -> ExactCurveResult<bool> {
    let zero = CurveParameter2::from(Real::zero());
    for coefficient in coefficients.iter().rev() {
        let order = decided(
            CurveParameter2::from(coefficient.clone())
                .cmp_by_refinement(&zero, &policy.strict_counterpart())
                .map_err(invalid)?,
        )?;
        if order != Ordering::Equal {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Import a selected solver root in the source coordinate system under strict
/// predicates, allowing abscissas outside the unit interval.
fn parameter(root: &AlgebraicRootRepresentation) -> ExactCurveResult<BezierParameter2> {
    decided(
        BezierParameter2::from_algebraic_root_representation_unbounded(root, &CurveContext::STRICT)
            .map_err(invalid)?,
    )
}

impl PolynomialCurveSet2 {
    /// Consumes a solver-certified complete graph, replaying its point selectors.
    ///
    /// Vertical content is assembled from the original nonvertical graph and
    /// selected components in the exchanged chart. Each chart retains the full
    /// defining equation (up to the exact coordinate exchange), source domain,
    /// selected fibers and factor powers. Replay reconstructs that authority.
    ///
    /// `fiber_config` controls subsequent point evaluation. Its subdivision and
    /// refinement limits do not bound total work, coefficient size, heap bytes,
    /// or cancellation latency. Failure publishes no partial curve collection.
    /// Refusing an event, incidence, branch or isolated-point row, either
    /// chart owner, a branch owner or a curve owner blocks construction with
    /// [`UncertaintyReason::StorageUnavailable`]. The exchanged equation also checks its
    /// table and coefficient rows. Scalar payloads can allocate separately.
    pub fn from_topology(
        topology: BivariateCurveTopology,
        fiber_config: AlgebraicFiberRootIsolationConfig,
    ) -> ExactCurveResult<Self> {
        Self::import_topology(topology, fiber_config)
            .map_err(|error| error.with_operation(CurveOperation2::Construction))
    }

    /// Admit the original graph arcs and, for whole columns, select the missing
    /// factors in the exchanged chart and reflect their branches into the input plane.
    fn import_topology(
        topology: BivariateCurveTopology,
        fiber_config: AlgebraicFiberRootIsolationConfig,
    ) -> ExactCurveResult<Self> {
        if topology.vertical_components().is_empty() {
            return Self::import_graphs(topology, fiber_config);
        }
        // F(x,y) = p(x) R(x,y). The ordinary chart covers R; the
        // exchanged chart F(v,u) covers the missing p(v) components. Both
        // charts retain their full defining equation and checked multiplicity
        // evidence. The exact reflection transports points and traversal.
        let exchanged =
            hypersolve::bivariate_arithmetic::bivariate_swap_parameters(topology.equation())
                .map_err(row_failure)?;
        let domain = BivariateCurveDomain {
            first: topology.domain().second.clone(),
            second: topology.domain().first.clone(),
        };
        let exchanged =
            decompose_bivariate_curve(&exchanged, &domain, topology.config()).map_err(|error| {
                blocked(match error {
                    BivariateTopologyError::StorageUnavailable => {
                        UncertaintyReason::StorageUnavailable
                    }
                    BivariateTopologyError::DegreeLimit
                    | BivariateTopologyError::RefinementLimit
                    | BivariateTopologyError::BudgetExhausted => UncertaintyReason::BudgetExhausted,
                    BivariateTopologyError::UnsupportedCoefficient
                    | BivariateTopologyError::VerticalComponent => UncertaintyReason::Unsupported,
                    _ => UncertaintyReason::Predicate,
                })
            })?;
        let factor = topology
            .vertical_content()
            .expect("vertical components retain their content")
            .factor();
        let component = hypersolve::BivariatePolynomial::new(decided(storage::singleton(
            decided(storage::copy(factor))?,
        ))?);
        let mut set = Self::import_graphs(topology, fiber_config)?;
        let exchanged = Self::import_graphs(exchanged, fiber_config)?;
        let reflection = Similarity2::try_from_real_affine(
            Real::zero(),
            Real::one(),
            Real::one(),
            Real::zero(),
            Real::zero(),
            Real::zero(),
        )
        .map_err(invalid)?;
        for curve in exchanged.curves {
            let branch = curve
                .polynomial_branch()
                .expect("graph imports retain native branches");
            if branch.selects_component(&component, &CurveContext::STRICT)? {
                decided(storage::push(
                    &mut set.curves,
                    curve.transform_similarity(&reflection)?,
                ))?;
            }
        }
        Ok(set)
    }

    /// Replay event fibers and connect their selected roots across each slab.
    /// Mark roots on whole columns as incident here; the caller supplies those
    /// columns' curve pieces from the exchanged chart.
    fn import_graphs(
        topology: BivariateCurveTopology,
        fiber_config: AlgebraicFiberRootIsolationConfig,
    ) -> ExactCurveResult<Self> {
        let source = crate::policy::curve_result_with_work(|| {
            storage::share(PolynomialCurveSource2 {
                topology,
                fiber_config,
            })
        })
        .map_err(invalid)?;
        let mut events = decided(storage::workspace(source.topology.events().len()))?;
        for event in source.topology.events() {
            let base = parameter(event.parameter())?;
            let points = PolynomialPoint2::from_fiber(
                decided(storage::copy_bivariate(source.fiber_equation()))?,
                base.clone(),
                event.roots(),
            )?;
            events.push((CurveParameter2::from(base), points));
        }
        let mut incident = decided(storage::workspace(events.len()))?;
        for (_, points) in &events {
            let mut row = decided(storage::workspace(points.len()))?;
            row.resize(points.len(), false);
            incident.push(row);
        }
        // Residual event points on whole columns are incident to those columns,
        // even when R alone has an isolated point there.
        for component in source.topology.vertical_components() {
            incident[component.event_index()].fill(true);
        }
        let count = source
            .topology
            .slabs()
            .iter()
            .try_fold(0usize, |count, slab| count.checked_add(slab.arcs().len()))
            .ok_or_else(|| blocked(UncertaintyReason::StorageUnavailable))?;
        let mut curves = decided(storage::workspace(count))?;
        for (slab, cell) in source.topology.slabs().iter().enumerate() {
            for (root, arc) in cell.arcs().iter().enumerate() {
                incident[slab][arc.left_root()] = true;
                incident[slab + 1][arc.right_root()] = true;
                curves.push(Curve2::from_polynomial_branch(
                    PolynomialCurveBranch2 {
                        source: Shared::clone(&source),
                        slab,
                        root,
                        range: CurveParameterRange2::new_validated(
                            events[slab].0.clone(),
                            events[slab + 1].0.clone(),
                        ),
                        endpoints: [
                            events[slab].1[arc.left_root()].clone(),
                            events[slab + 1].1[arc.right_root()].clone(),
                        ],
                        transform: None,
                        maps: None,
                        reversed: false,
                    },
                    CurveOperation2::Construction,
                )?);
            }
        }
        let mut isolated_points = Vec::new();
        for ((_, points), row) in events.into_iter().zip(incident) {
            for (point, used) in points.into_iter().zip(row) {
                if !used {
                    decided(storage::push(&mut isolated_points, point))?;
                }
            }
        }
        Ok(Self {
            source,
            curves,
            isolated_points,
        })
    }

    /// Borrows the complete source graph and its defining equation.
    pub fn topology(&self) -> &BivariateCurveTopology {
        &self.source.topology
    }
    /// Borrows a branch in the source's original projection chart.
    ///
    /// Slab/root indices from a retained branch refer to its own source chart,
    /// not to the complete collection, which can also contain exchanged charts.
    /// Returns `None` for either index outside its original-chart range.
    pub fn graph_branch(&self, slab: usize, root: usize) -> Option<&Curve2> {
        let cell = self.topology().slabs().get(slab)?;
        cell.arcs().get(root)?;
        let offset: usize = self.topology().slabs()[..slab]
            .iter()
            .map(|cell| cell.arcs().len())
            .sum();
        self.curves.get(offset + root)
    }

    /// Borrows original graph branches followed by exchanged-chart components.
    pub fn curves(&self) -> &[Curve2] {
        &self.curves
    }
    /// Borrows event points with no incident branch.
    pub fn isolated_points(&self) -> &[CurvePoint2] {
        &self.isolated_points
    }
    /// Whether the complete zero set is empty.
    pub fn is_empty(&self) -> bool {
        self.curves.is_empty() && self.isolated_points.is_empty()
    }
}

impl PolynomialCurveBranch2 {
    #[cfg(feature = "svg")]
    /// Keep the chart and its evaluation limits alive while the native
    /// writer uses the topology address. Trims and image maps belong
    /// to individual branches and need no copy in the source table.
    pub(crate) fn replay_source(&self) -> Shared<PolynomialCurveSource2> {
        Shared::clone(&self.source)
    }

    /// Equation used to select an ordinate over this branch's source abscissa.
    pub(crate) fn fiber_equation(&self) -> &hypersolve::BivariatePolynomial {
        self.source.fiber_equation()
    }

    /// Controls for subsequent selected-fiber evaluation, retained on replay.
    pub fn evaluation_config(&self) -> AlgebraicFiberRootIsolationConfig {
        self.source.fiber_config
    }

    /// Whether traversal runs from the upper to the lower source parameter.
    pub const fn is_reversed(&self) -> bool {
        self.reversed
    }

    /// Increasing closed interval in the source chart, including for reversed and mapped curves.
    pub(crate) fn parameter_range(&self) -> &CurveParameterRange2 {
        &self.range
    }

    /// Complete source graph, shared by all restrictions and images.
    pub fn topology(&self) -> &BivariateCurveTopology {
        &self.source.topology
    }
    /// Exponent of this open branch's factor in the original equation.
    ///
    /// This defining multiplicity is preserved through restriction, reversal,
    /// image maps and replay. It is not a local singularity or contact order at
    /// an endpoint, nor a winding multiplicity for a filled region.
    pub fn defining_exponent(&self) -> usize {
        let arc = &self.topology().slabs()[self.slab].arcs()[self.root];
        match arc.repeated_factor_index() {
            Some(index) => self
                .topology()
                .repeated_factorization()
                .expect("a checked repeated branch retains its factors")
                .factors()[index]
                .exponent(),
            None => 1,
        }
    }

    /// Index of the source projection slab.
    pub fn slab_index(&self) -> usize {
        self.slab
    }
    /// Ordered root index inside that open slab.
    pub fn root_index(&self) -> usize {
        self.root
    }
    /// Final similarity applied after [`Self::rational_maps`]. Successive
    /// similarities compose here. A later [`Curve2::rational_image`] moves
    /// this similarity into the rational map sequence, so a mapped branch
    /// can return `None`.
    pub fn image_transform(&self) -> Option<&Similarity2> {
        self.transform.as_ref()
    }
    /// Rational coordinate maps in application order from the branch's source
    /// chart, including their denominator guards and any earlier similarities.
    /// Apply [`Self::image_transform`] last when present. Trimming,
    /// reversing or composing an outer similarity leaves this list shared.
    pub fn rational_maps(&self) -> &[crate::RationalMap2] {
        self.maps.as_deref().unwrap_or_default()
    }

    /// Certify that two branches evaluate the same source parameter to
    /// the same image point on their shared chart. The slab, ordered root
    /// and topology must agree. The caller checks the active ranges and
    /// traversal separately. Equal retained maps take the structural path.
    ///
    /// Otherwise cross multiply each coordinate, preserving the original
    /// weight guards certified at construction. Divisibility by the graph
    /// equation is sufficient. Different source charts give `Unsupported`
    /// and failed divisibility gives `Predicate`. Neither proves that the
    /// images differ. Refused rows and exhausted work remain explicit.
    pub fn certify_same_parameterization(&self, other: &Self) -> Classification<()> {
        crate::policy::classify_with_work(|| {
            if self.slab != other.slab
                || self.root != other.root
                || !(self.shares_source(other) || self.source == other.source)
            {
                return Classification::Uncertain(UncertaintyReason::Unsupported);
            }
            if self.same_image_maps(other) {
                return Classification::Decided(());
            }
            for axis in 0..2 {
                let (a, b) = decided!(self.coordinate_form(axis));
                let (c, d) = decided!(other.coordinate_form(axis));
                let residual = a
                    .product(&d)
                    .and_then(|left| left.difference(&c.product(&b)?));
                let Ok(residual) = residual else {
                    return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
                };
                decided!(residual.certify_multiple_of(self.topology().graph_equation()));
            }
            Classification::Decided(())
        })
    }

    /// Certify that the equation vanishes on this entire image. Pull
    /// the equation through the retained maps and similarity, then prove
    /// divisibility by the graph support. Each original pole exclusion
    /// still applies, even when the pulled equation vanishes identically.
    ///
    /// A failed divisibility proof gives `Predicate`. The equation may
    /// still vanish on the selected branch alone. Refused coefficient
    /// grids give `StorageUnavailable` and denied work gives `BudgetExhausted`.
    /// No additional total-work or scalar allocation bound is imposed.
    pub fn certify_polynomial_identity(
        &self,
        equation: &hypersolve::BivariatePolynomial,
    ) -> Classification<()> {
        crate::policy::classify_with_work(|| {
            let support = self.topology().graph_equation();
            if self.is_source_image() {
                return equation.certify_multiple_of(support);
            }
            let (nx, wx) = decided!(self.coordinate_form(0));
            let (ny, wy) = decided!(self.coordinate_form(1));
            let Some(degree) =
                hypersolve::bivariate_arithmetic::bivariate_active_total_degree(equation)
            else {
                return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
            };
            let common = || -> Result<_, std::collections::TryReserveError> {
                Ok([nx.product(&wy)?, ny.product(&wx)?, wx.product(&wy)?])
            };
            let Ok([x, y, w]) = common() else {
                return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
            };
            decided!(equation.compose_homogeneous(&x, &y, &w, degree)).certify_multiple_of(support)
        })
    }

    /// Pull the horizontal (axis zero) or vertical coordinate back to
    /// source variables. Even the initial unit-weight chart is fallible.
    fn coordinate_form(&self, axis: usize) -> Classification<CoordinateForm> {
        use storage::bivariate_rows;
        let numerator = if axis == 0 {
            decided!(bivariate_rows([&[][..], &[Real::one()]].into_iter()))
        } else {
            decided!(bivariate_rows(
                [&[Real::zero(), Real::one()][..]].into_iter()
            ))
        };
        self.pullback_form(
            numerator,
            decided!(bivariate_rows([&[Real::one()][..]].into_iter())),
        )
    }

    /// Substitute the final similarity, then the rational maps newest
    /// first. Stop on the first refusal before consuming an older map.
    fn pullback_form(
        &self,
        numerator: hypersolve::BivariatePolynomial,
        denominator: hypersolve::BivariatePolynomial,
    ) -> Classification<CoordinateForm> {
        let mut pair = (numerator, denominator);
        if let Some(transform) = &self.transform {
            let map = decided!(crate::RationalMap2::from_similarity(transform));
            pair = decided!(map.pullback(&pair.0, &pair.1));
        }
        for map in self.rational_maps().iter().rev() {
            pair = decided!(map.pullback(&pair.0, &pair.1));
        }
        Classification::Decided(pair)
    }

    /// Whether two branches retain the same topology allocation.
    pub fn shares_source(&self, other: &Self) -> bool {
        Shared::ptr_eq(&self.source, &other.source)
    }

    /// Complete possible source contacts of two distinct ordered roots in one
    /// checked slab. They cannot meet in its open interval. At an event, the
    /// retained arc incidence identifies whether both select the same root.
    /// The caller must check a common injective image and both active trims.
    pub(crate) fn distinct_slab_branch_contacts(
        &self,
        other: &Self,
    ) -> ExactCurveResult<Option<Vec<CurveParameter2>>> {
        if self.slab != other.slab
            || self.root == other.root
            || !(self.shares_source(other) || self.topology() == other.topology())
        {
            return Ok(None);
        }
        let arcs = self.topology().slabs()[self.slab].arcs();
        let first = &arcs[self.root];
        let second = &arcs[other.root];
        let mut contacts = Vec::new();
        for (event, a, b) in [
            (self.slab, first.left_root(), second.left_root()),
            (self.slab + 1, first.right_root(), second.right_root()),
        ] {
            if a == b {
                decided(storage::push(
                    &mut contacts,
                    CurveParameter2::from(parameter(self.topology().events()[event].parameter())?),
                ))?;
            }
        }
        Ok(Some(contacts))
    }

    /// Clone the requested endpoint in traversal order. Reversal exchanges the start and
    /// end without changing either point.
    pub(crate) fn endpoint(&self, start: bool) -> CurvePoint2 {
        self.endpoints[usize::from(start == self.reversed)].clone()
    }

    /// Certify the composed similarity from the source plane into the image.
    /// `Decided(None)` denotes the untransformed source. An explicit
    /// identity transform remains `Decided(Some(_))`. Each retained
    /// rational map must separately admit an exact similarity quotient.
    ///
    /// An unrecognized quotient or similarity gives no certificate.
    /// Preserve the original maps and all denominator guards. A refused
    /// rational grid or division row gives `StorageUnavailable`. Shared
    /// work exhaustion gives `BudgetExhausted` before publication.
    pub fn certify_similarity_view(&self) -> Classification<Option<Similarity2>> {
        crate::policy::classify_with_work(|| {
            let mut maps = self.rational_maps().iter();
            let Some(first) = maps.next() else {
                return Classification::Decided(self.transform.clone());
            };
            let mut image = decided!(first.rational_similarity());
            for map in maps {
                image = image.then(&decided!(map.rational_similarity()));
            }
            if let Some(next) = &self.transform {
                image = image.then(next);
            }
            Classification::Decided(Some(image))
        })
    }

    /// Certify coefficients `[a, b, d, e, x, y]` of the image
    /// `(a*u + b*v + x, d*u + e*v + y)` of a source point `(u, v)`.
    /// Each retained map must admit a rational affine quotient and
    /// their composition must be nonsingular. The final certified similarity
    /// may have algebraic coefficients. Original denominator guards still apply.
    ///
    /// A singular or unrecognized composition gives no inverse witness.
    /// A refused grid or quotient row gives `StorageUnavailable`. Shared
    /// work exhaustion gives `BudgetExhausted`. Neither permits fallback.
    pub fn certify_affine_view(&self) -> Classification<[Real; 6]> {
        crate::policy::classify_with_work(|| self.oriented_affine_view().map(|(matrix, _)| matrix))
    }

    /// World-chart loops and cross-chart resultants need a rational
    /// composed determinant. Only a geometric decline permits fallback.
    pub(crate) fn rational_determinant_affine_view(&self) -> Classification<Option<[Real; 6]>> {
        optional_predicate(self.certify_affine_view()).map(|view| {
            view.filter(|image| {
                if self.transform.is_none() {
                    return true;
                }
                let [a, b, d, e, _, _] = image;
                (a * e - b * d).exact_rational_normal_form().is_some()
            })
        })
    }

    /// Compose the rational affine quotients, certify their determinant, then
    /// carry its sign through the final similarity using its certified orientation.
    fn oriented_affine_view(&self) -> Classification<([Real; 6], bool)> {
        use crate::transform::compose_affine as then;
        let mut image = [
            Real::one(),
            Real::zero(),
            Real::zero(),
            Real::one(),
            Real::zero(),
            Real::zero(),
        ];
        for map in self.rational_maps() {
            image = then(image, decided!(map.rational_affine()));
        }
        let [a, b, d, e, _, _] = &image;
        let Some(determinant) = (a * e - b * d).exact_rational_normal_form() else {
            return Classification::Uncertain(UncertaintyReason::Unsupported);
        };
        if determinant.is_zero() {
            return Classification::Uncertain(UncertaintyReason::Unsupported);
        }
        let mut reverses = determinant.is_negative();
        if let Some(transform) = &self.transform {
            reverses ^= transform.reverses_orientation();
            let (a, b, d, e, x, y) = transform.affine_components();
            image = then(
                image,
                [
                    a.clone(),
                    b.clone(),
                    d.clone(),
                    e.clone(),
                    x.clone(),
                    y.clone(),
                ],
            );
        }
        Classification::Decided((image, reverses))
    }

    /// Whether every retained map is certified as an exact affine map with
    /// a nonzero determinant, so the branch's image is an injective affine
    /// image of the source branch.
    pub(crate) fn has_injective_affine_view(&self) -> Classification<bool> {
        for map in self.rational_maps() {
            let Some([a, b, d, e, _, _]) = decided!(optional_predicate(map.rational_affine()))
            else {
                return Classification::Decided(false);
            };
            if (&a * &e - &b * &d).definitely_zero() {
                return Classification::Decided(false);
            }
        }
        Classification::Decided(true)
    }

    /// Whether this branch lies in its polynomial's own plane.
    pub(crate) fn is_source_image(&self) -> bool {
        self.transform.is_none() && self.maps.is_none()
    }

    /// Section the image by the segment's supporting line. The caller clips
    /// the result to the finite segment.
    /// Invert a certified affine view when available, or pull the line equation
    /// back through the retained rational maps. Branch parameters are source
    /// abscissas. Contact points and oriented tangent signs refer to the image.
    pub(crate) fn line_sections(
        &self,
        line: &crate::LineSeg2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Option<PolynomialLineSections2>> {
        // A retained rational definition may encode a similarity, including
        // a guarded identity. Use its proved affine view only for the query;
        // returned points still replay every original map and denominator.
        let Some(transform) = decided(optional_predicate(self.certify_similarity_view()))? else {
            // Other exact nonsingular affine views pull the line's authored
            // endpoints back through the inverse map.
            let Some((inverse, reverses)) = decided(self.inverse_affine_view())? else {
                // A nonlinear rational image: section the source branch
                // with the line's exact pullback curve.
                return self.pullback_line_sections(line, policy);
            };
            let pull = |point: &crate::Point2| {
                let [a, b, d, e, x, y] = &inverse;
                crate::Point2::new(
                    a * point.x() + b * point.y() + x,
                    d * point.x() + e * point.y() + y,
                )
            };
            let source_line =
                crate::LineSeg2::try_new(pull(line.start()), pull(line.end())).map_err(invalid)?;
            let map = decided(crate::RationalMap2::from_affine(&inverse))?;
            return self
                .pulled_source_line_sections(
                    &source_line,
                    |point| point.rational_image(&map),
                    reverses,
                    policy,
                )
                .map(Some);
        };
        let Some(transform) = transform else {
            return self.source_line_sections(line, policy).map(Some);
        };
        let inverse = transform.inverse().map_err(invalid)?;
        let source_line = line.transform_similarity(&inverse).map_err(invalid)?;
        self.image_source_line_sections(&source_line, &transform, policy)
            .map(Some)
    }

    /// Line sections of a branch carried by retained rational maps: the
    /// line `L(X, Y) = 0` pulls back exactly to `G = L(N1, N2, D) = 0` in the
    /// source chart; the source branch meets each branch of `G` through the
    /// exact pair intersection, and every contact replays the authoritative
    /// map. With `G = D L(F)`, the derivative of `G` along the branch toward
    /// increasing abscissa is `D (t x d)` at a contact, so the tangent sign is
    /// `sign(D) sign(F_y) sign(G_x F_y - G_y F_x)` at the source point; a
    /// vertical source tangent or an undecided sign leaves it unclassified.
    /// A zero determinant needs a separate nonzero image direction. A
    /// stationary map alone cannot certify tangency.
    /// A common component, an incomplete relation or an undecomposable
    /// pullback stays typed.
    fn pullback_line_sections(
        &self,
        line: &crate::LineSeg2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Option<PolynomialLineSections2>> {
        let (x0, y0) = (line.start().x(), line.start().y());
        let (dx, dy) = (line.end().x() - x0, line.end().y() - y0);
        // L(X, Y) = dy (X - x0) - dx (Y - y0).
        let line_form = hypersolve::BivariatePolynomial::new(vec![
            vec![&dx * y0 - &dy * x0, -dx.clone()],
            vec![dy.clone()],
        ]);
        let one = hypersolve::BivariatePolynomial::new(vec![vec![Real::one()]]);
        let (pullback, denominator) =
            decided(self.pullback_form(line_form, decided(storage::copy_bivariate(&one))?))?;
        let source_branch = self.source_branch(policy)?;
        let source_curve =
            Curve2::from_polynomial_branch(source_branch.clone(), CurveOperation2::Evaluation)?;
        let cross_at = |point: &CurvePoint2,
                        parameter: &CurveParameter2|
         -> ExactCurveResult<Option<RealSign>> {
            let sign = |polynomial: &hypersolve::BivariatePolynomial| {
                optional_cross_sign(
                    crate::bezier_offset::point_rational_form_sign(point, polynomial, &one, policy)
                        .map_err(invalid)?,
                )
            };
            let equation = self.topology().geometric_equation();
            let fy = equation
                .partial_derivative(CurveResultantParameter::Second)
                .map_err(row_failure)?;
            let Some(fy_sign) = sign(&fy)?.filter(|sign| *sign != RealSign::Zero) else {
                return Ok(None);
            };
            let Some(weight) = sign(&denominator)?.filter(|sign| *sign != RealSign::Zero) else {
                return Ok(None);
            };
            let cross = || {
                let first = pullback
                    .partial_derivative(CurveResultantParameter::First)?
                    .product(&fy)?;
                let second = pullback
                    .partial_derivative(CurveResultantParameter::Second)?
                    .product(&equation.partial_derivative(CurveResultantParameter::First)?)?;
                first.difference(&second)
            };
            let tangent = cross().map_err(row_failure)?;
            let flip = |sign: RealSign, by: RealSign| {
                if by == RealSign::Negative {
                    negate(sign)
                } else {
                    sign
                }
            };
            match sign(&tangent)? {
                Some(RealSign::Zero) => crate::error::optional_exact_proof(
                    self.tangent_at_source(point, parameter, policy)
                        .and_then(|v| v.compare_linear_form(&dy, &-dx.clone(), &Real::zero()))
                        .map(curve_vector::order_sign),
                ),
                other => Ok(other.map(|sign| flip(flip(sign, fy_sign), weight))),
            }
        };
        // A pullback in the source abscissa alone fixes the branch parameter:
        // its roots on the active range are the section abscissas of this
        // graph branch. A zero pullback is a continuous section and stays
        // typed; a nonzero constant one proves the line misses the image.
        if pullback
            .coefficients
            .iter()
            .all(|row| row.iter().skip(1).all(Real::definitely_zero))
        {
            let mut univariate = decided(storage::workspace(pullback.coefficients.len()))?;
            univariate.extend(
                pullback
                    .coefficients
                    .iter()
                    .map(|row| row.first().cloned().unwrap_or_else(Real::zero)),
            );
            let mut sections = Vec::new();
            for parameter in self.section_abscissas(univariate)? {
                let low = decided(
                    parameter
                        .cmp_by_refinement(self.range.start(), policy)
                        .map_err(invalid)?,
                )?;
                let high = decided(
                    parameter
                        .cmp_by_refinement(self.range.end(), policy)
                        .map_err(invalid)?,
                )?;
                if low.is_lt() || high.is_gt() {
                    continue;
                }
                let source = source_curve
                    .point_at_with_policy(&parameter, policy)?
                    .into_value();
                let cross = cross_at(&source, &parameter)?;
                let point = if low.is_eq() {
                    self.endpoints[0].clone()
                } else if high.is_eq() {
                    self.endpoints[1].clone()
                } else {
                    self.map_point(source, policy)?
                };
                decided(storage::push(
                    &mut sections,
                    PolynomialLineSection2 {
                        parameter,
                        point,
                        cross,
                    },
                ))?;
            }
            return Ok(Some(PolynomialLineSections2::Isolated(sections)));
        }
        let domain = self.topology().domain().clone();
        let topology = hypersolve::bivariate_topology::decompose_bivariate_curve(
            &pullback,
            &domain,
            Default::default(),
        )
        .map_err(|error| {
            use hypersolve::bivariate_topology::BivariateTopologyError;
            blocked(match error {
                BivariateTopologyError::StorageUnavailable => UncertaintyReason::StorageUnavailable,
                BivariateTopologyError::BudgetExhausted
                | BivariateTopologyError::DegreeLimit
                | BivariateTopologyError::RefinementLimit => UncertaintyReason::BudgetExhausted,
                BivariateTopologyError::Undecided => UncertaintyReason::Predicate,
                _ => UncertaintyReason::Unsupported,
            })
        })?;
        let pieces = PolynomialCurveSet2::from_topology(topology, self.source.fiber_config)?;
        let mut sections: Vec<PolynomialLineSection2> = Vec::new();
        let already_seen = |sections: &[PolynomialLineSection2], parameter: &CurveParameter2| {
            for known in sections {
                if decided(
                    known
                        .parameter
                        .cmp_by_refinement(parameter, policy)
                        .map_err(invalid)?,
                )?
                .is_eq()
                {
                    return Ok(true);
                }
            }
            Ok(false)
        };
        for piece in pieces.curves() {
            let relation = source_curve.intersect_curve(piece)?;
            if !relation.is_complete() || !relation.overlaps().is_empty() {
                return Err(blocked(UncertaintyReason::Unsupported));
            }
            for contact in relation.contacts() {
                let parameter = contact.first().parameter()?;
                let point = if parameter == *self.range.start() {
                    self.endpoints[0].clone()
                } else if parameter == *self.range.end() {
                    self.endpoints[1].clone()
                } else {
                    self.map_point(contact.point().clone(), policy)?
                };
                if already_seen(&sections, &parameter)? {
                    continue;
                }
                decided(storage::push(
                    &mut sections,
                    PolynomialLineSection2 {
                        cross: cross_at(contact.point(), &parameter)?,
                        parameter,
                        point,
                    },
                ))?;
            }
        }
        // A pullback zero set may contain isolated points without any arc.
        // They are candidates too, subject to the original branch selection.
        for source in pieces.isolated_points() {
            let Some(parameter) = source_branch.point_parameter(source, policy)? else {
                continue;
            };
            if already_seen(&sections, &parameter)? {
                continue;
            }
            decided(storage::push(
                &mut sections,
                PolynomialLineSection2 {
                    point: self.map_point(source.clone(), policy)?,
                    cross: cross_at(source, &parameter)?,
                    parameter,
                },
            ))?;
        }
        Ok(Some(PolynomialLineSections2::Isolated(sections)))
    }

    /// This branch in its authoritative source chart, with the same selected
    /// range and traversal. Arrangement endpoints may use another exact world
    /// definition, so their wrappers are not an inverse chart. Recover source
    /// endpoints from the retained parameter and original branch incidence.
    pub(crate) fn source_branch(&self, policy: &CurveContext) -> ExactCurveResult<Self> {
        let mut source = self.source_view();
        source.endpoints = [
            source.source_point_in_range(source.range.start(), policy)?,
            source.source_point_in_range(source.range.end(), policy)?,
        ];
        Ok(source)
    }

    /// Copy only the source selector and traversal. The caller installs
    /// the endpoint witnesses for its target chart before using the view.
    fn source_view(&self) -> Self {
        Self {
            source: Shared::clone(&self.source),
            slab: self.slab,
            root: self.root,
            range: self.range.clone(),
            endpoints: self.endpoints.clone(),
            transform: None,
            maps: None,
            reversed: self.reversed,
        }
    }

    /// Recover a point at an already admitted source abscissa. A slab
    /// boundary uses its event root in the residual fiber equation.
    /// The full equation vanishes identically on a whole vertical component.
    fn source_point_in_range(
        &self,
        value: &CurveParameter2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurvePoint2> {
        let arc = &self.topology().slabs()[self.slab].arcs()[self.root];
        for (index, root) in [
            (self.slab, arc.left_root()),
            (self.slab + 1, arc.right_root()),
        ] {
            let event = &self.topology().events()[index];
            let base = parameter(event.parameter())?;
            if decided(
                value
                    .cmp_by_refinement(&base.clone().into(), policy)
                    .map_err(invalid)?,
            )?
            .is_eq()
            {
                return PolynomialPoint2::from_fiber(
                    decided(storage::copy_bivariate(self.fiber_equation()))?,
                    base,
                    &event.roots()[root..=root],
                )?
                .pop()
                .ok_or_else(|| invalid(CurveError::InvalidBezierAlgebraicParameter));
            }
        }
        self.interior_point(value, policy)
    }

    /// Whether the retained maps and final similarity reverse orientation,
    /// after certifying each map injective on an enclosure of the complete
    /// preceding image. A missing certificate does not assert
    /// that the image self-intersects. The certificate is recomputed per call.
    pub(crate) fn injective_image_orientation(&self) -> Classification<Option<bool>> {
        let domain = self.topology().domain();
        let Some(rectangle) = decided!(optional_predicate(crate::Aabb2::from_points(&[
            crate::Point2::new(domain.first[0].clone(), domain.second[0].clone()),
            crate::Point2::new(domain.first[1].clone(), domain.second[1].clone()),
        ]))) else {
            return Classification::Decided(None);
        };
        self.injective_image_orientation_on(&rectangle)
    }

    /// A nonconstant affine coordinate in the graph's source abscissa proves
    /// injectivity of this one branch even if its surrounding plane map folds.
    /// This does not certify a common chart for two different branches.
    /// Refused division rows block the other axis and further fallback.
    pub(crate) fn has_injective_parameter_coordinate(&self) -> Classification<bool> {
        for axis in 0..2 {
            let Some((numerator, denominator)) =
                decided!(optional_predicate(self.coordinate_form(axis)))
            else {
                continue;
            };
            let Some(quotient) =
                decided!(optional_predicate(numerator.exact_quotient(&denominator)))
            else {
                continue;
            };
            if quotient.coefficients.iter().enumerate().any(|(i, row)| {
                row.iter()
                    .enumerate()
                    .any(|(j, c)| (i > 1 || j > 0) && !c.definitely_zero())
            }) {
                continue;
            }
            if quotient
                .coefficients
                .get(1)
                .and_then(|row| row.first())
                .and_then(Real::exact_rational_normal_form)
                .is_some_and(|slope| !slope.is_zero())
            {
                return Classification::Decided(true);
            }
        }
        Classification::Decided(false)
    }

    /// One shared convex source enclosure is required for comparing images
    /// of different branches. Each map consumes the previous box. A declined
    /// certificate permits another chart, while resource failures stop here.
    pub(crate) fn injective_image_orientation_on(
        &self,
        rectangle: &crate::Aabb2,
    ) -> Classification<Option<bool>> {
        let mut rectangle = rectangle.clone();
        let mut reverses = false;
        for map in self.rational_maps() {
            let Some(orientation) = decided!(crate::policy::optional_coordinate_proof(
                ExactCurveError::classify_result(map.certify_injective_orientation_on(&rectangle))
            )) else {
                return Classification::Decided(None);
            };
            reverses ^= orientation;
            let Some(next) = decided!(crate::policy::optional_coordinate_proof(
                ExactCurveError::classify_result(map.propagated_bounds(&rectangle))
            )) else {
                return Classification::Decided(None);
            };
            rectangle = next;
        }
        Classification::Decided(Some(
            reverses
                ^ self
                    .transform
                    .as_ref()
                    .is_some_and(Similarity2::reverses_orientation),
        ))
    }

    /// Compare the retained sequence of rational maps and final similarity structurally.
    pub(crate) fn same_image_maps(&self, other: &Self) -> bool {
        self.rational_maps() == other.rational_maps() && self.transform == other.transform
    }

    /// The inverse `[a, b, d, e, x, y]` of the exact affine view, and whether
    /// the view reverses orientation.
    pub(crate) fn inverse_affine_view(&self) -> Classification<Option<([Real; 6], bool)>> {
        optional_predicate(self.oriented_affine_view()).map(|view| {
            let (image, reverses) = view?;
            Some((crate::transform::inverse_affine(image)?, reverses))
        })
    }

    /// Consumes an already certified source-chart support without a forward
    /// and inverse coordinate roundtrip. Generated chords retain this view
    /// when their selected endpoints prove a source abscissa directly.
    pub(crate) fn source_chart_line_sections(
        &self,
        line: &crate::LineSeg2,
        policy: &CurveContext,
    ) -> ExactCurveResult<PolynomialLineSections2> {
        if self.maps.is_some() {
            return Err(blocked(UncertaintyReason::Unsupported));
        }
        match &self.transform {
            Some(transform) => self.image_source_line_sections(line, transform, policy),
            None => self.source_line_sections(line, policy),
        }
    }

    /// Intersect a line already expressed in source coordinates. Pull back the retained
    /// endpoints through the inverse similarity and transport each incidence and cross
    /// sign to the image plane.
    fn image_source_line_sections(
        &self,
        source_line: &crate::LineSeg2,
        transform: &crate::Similarity2,
        policy: &CurveContext,
    ) -> ExactCurveResult<PolynomialLineSections2> {
        let inverse = transform.inverse().map_err(invalid)?;
        self.pulled_source_line_sections(
            source_line,
            |point| {
                Ok(CurvePoint2::from(
                    BezierSimilarityPoint2::new(point.clone(), inverse.clone(), policy)
                        .map_err(invalid)?,
                ))
            },
            transform.reverses_orientation(),
            policy,
        )
    }

    /// Source-chart sections for a line already pulled back through an
    /// invertible view; `pull` carries the retained endpoints into the
    /// source chart and `reverses` records an orientation-reversing view.
    fn pulled_source_line_sections(
        &self,
        source_line: &crate::LineSeg2,
        pull: impl Fn(&CurvePoint2) -> ExactCurveResult<CurvePoint2>,
        reverses: bool,
        policy: &CurveContext,
    ) -> ExactCurveResult<PolynomialLineSections2> {
        let mut source = self.source_view();
        let [start, end] = &self.endpoints;
        source.endpoints = [pull(start)?, pull(end)?];
        let mut sections = source.source_line_sections(source_line, policy)?;
        let PolynomialLineSections2::Isolated(points) = &mut sections else {
            // An invertible image preserves the complete support identity;
            // the source-abscissa/line-parameter map is unchanged.
            return Ok(sections);
        };
        for section in points {
            // Reuse the actual selected boundary point at a retained endpoint.
            // Interior contacts transport the newly selected source fiber.
            section.point = if section.parameter == *self.range.start() {
                self.endpoints[0].clone()
            } else if section.parameter == *self.range.end() {
                self.endpoints[1].clone()
            } else {
                self.map_point(section.point.clone(), policy)?
            };
            if reverses {
                section.cross = section.cross.map(negate);
            }
        }
        Ok(sections)
    }

    /// Every point of this source-plane branch on the exact native `line`.
    ///
    /// A vertical line `x = c` meets the graph at most once. Otherwise the
    /// candidate abscissas are all real roots of `F(x, y0 + (x - x0) dy/dx)`
    /// in the source rectangle, which include crossings of every branch; a
    /// root is kept only when this branch's own fiber point satisfies the
    /// line exactly. Keep even-multiplicity roots as candidates. At a node,
    /// distinct branches can contribute to one repeated root without
    /// sharing a tangent. The gradient test below supplies the sign
    /// when the source chart is regular.
    /// An identically zero substitution identifies a line component; its
    /// selected branch retains an overlap correspondence, while the exact
    /// quotient supplies the other branches' finite contacts.
    ///
    /// An active boundary returns its retained parameter and stored endpoint,
    /// so an event keeps the event fiber's incidence rather than an open-slab
    /// root ordinal. An interior point is a simple root of an open fiber, so
    /// `F_y` is nonzero and `t x d` has the sign of `(dy F_y + dx F_x) F_y`.
    /// If the line is a component, the selected line branch returns its
    /// support correspondence. For another branch, the exact quotient by
    /// that line supplies candidate roots and tangent signs, while points
    /// retain the original polynomial and selected fiber as authority.
    /// A boundary is classified only when `F_y` is proved nonzero there:
    /// vertical-tangent and singular events of that branch are not. An undecided sign leaves
    /// a contact unclassified, never tangent. Budget exhaustion propagates.
    fn source_line_sections(
        &self,
        line: &crate::LineSeg2,
        policy: &CurveContext,
    ) -> ExactCurveResult<PolynomialLineSections2> {
        use hypersolve::BivariatePolynomial;
        use hypersolve::bivariate_arithmetic::{
            bivariate_scale, bivariate_substitute_second_equal_affine_first,
        };
        debug_assert!(self.is_source_image());
        let (dx, dy) = line.delta();
        let (x0, y0) = (line.start().x(), line.start().y());
        let compare_zero = |value: &Real| {
            decided(
                CurveParameter2::from(value.clone())
                    .cmp_by_refinement(&Real::zero().into(), &policy.strict_counterpart())
                    .map_err(invalid)?,
            )
        };
        let vertical = compare_zero(&dx)? == Ordering::Equal;
        let mut residual_equation = None;
        let candidates = if vertical {
            Vec::new()
        } else {
            let slope = (&dy / &dx).map_err(|cause| invalid(cause.into()))?;
            let offset = y0 - &slope * x0;
            let mut substituted = bivariate_substitute_second_equal_affine_first(
                self.topology().graph_equation(),
                &slope,
                &offset,
            )
            .map_err(row_failure)?;
            if polynomial_is_zero(&substituted, policy)? {
                if self.selects_line_component(&slope, &offset, policy)? {
                    return Ok(PolynomialLineSections2::SharedLine([
                        x0.clone(),
                        line.end().x().clone(),
                    ]));
                }
                // Keep the original polynomial and selector as point
                // authority. The exact quotient isolates the other branches'
                // finite contacts and their regular tangent directions.
                let component = BivariatePolynomial::new(vec![
                    vec![-offset.clone(), Real::one()],
                    vec![-slope.clone()],
                ]);
                let residual =
                    decided(self.topology().graph_equation().exact_quotient(&component))?;
                substituted =
                    bivariate_substitute_second_equal_affine_first(&residual, &slope, &offset)
                        .map_err(row_failure)?;
                residual_equation = Some(residual);
            }
            self.section_abscissas(substituted)?
        };
        let dy_sign = || {
            compare_zero(&dy).map(|order| match order {
                Ordering::Less => RealSign::Negative,
                Ordering::Equal => RealSign::Zero,
                Ordering::Greater => RealSign::Positive,
            })
        };
        // Sign queries are built on first use; an interior vertical section
        // needs none of them.
        let forms = std::cell::OnceCell::new();
        let build_forms = || -> ExactCurveResult<LineSectionForms> {
            let equation = residual_equation
                .as_ref()
                .unwrap_or_else(|| self.topology().graph_equation());
            let fy = equation
                .partial_derivative(CurveResultantParameter::Second)
                .map_err(row_failure)?;
            // Where Fy is nonzero, the cross sign is that of (dy Fy + dx Fx) Fy.
            let sloped = if vertical {
                None
            } else {
                let line = BivariatePolynomial::new(vec![
                    vec![&dx * y0 - &dy * x0, -&dx],
                    vec![dy.clone()],
                ]);
                let first = bivariate_scale(decided(storage::copy_bivariate(&fy))?, &dy);
                let fx = equation
                    .partial_derivative(CurveResultantParameter::First)
                    .map_err(row_failure)?;
                let tangent = first.sum(&bivariate_scale(fx, &dx)).map_err(row_failure)?;
                Some([line, tangent])
            };
            Ok(LineSectionForms {
                one: BivariatePolynomial::new(vec![vec![Real::one()]]),
                fy,
                sloped,
            })
        };
        let compare = |value: &CurveParameter2, boundary: &CurveParameter2| {
            decided(value.cmp_by_refinement(boundary, policy).map_err(invalid)?)
        };
        let section_at = |candidate: CurveParameter2| -> ExactCurveResult<_> {
            let start = compare(&candidate, self.range.start())?;
            if start.is_lt() {
                return Ok(None);
            }
            let end = compare(&candidate, self.range.end())?;
            if end.is_gt() {
                return Ok(None);
            }
            let interior = start.is_gt() && end.is_lt();
            let (parameter, point) = if interior {
                let point = self.interior_point(&candidate, policy)?;
                (candidate, point)
            } else {
                let index = usize::from(start.is_gt());
                (
                    [self.range.start(), self.range.end()][index].clone(),
                    self.endpoints[index].clone(),
                )
            };
            if vertical && interior {
                return Ok(Some(PolynomialLineSection2 {
                    parameter,
                    point,
                    cross: Some(dy_sign()?),
                }));
            }
            let forms = forms
                .get_or_init(build_forms)
                .as_ref()
                .map_err(Clone::clone)?;
            let sign = |point: &CurvePoint2, polynomial: &BivariatePolynomial| {
                crate::bezier_offset::point_rational_form_sign(
                    point, polynomial, &forms.one, policy,
                )
                .map_err(invalid)
            };
            if let Some([residual, _]) = &forms.sloped
                && decided(sign(&point, residual)?)? != RealSign::Zero
            {
                return Ok(None);
            }
            let cross = match (
                optional_cross_sign(sign(&point, &forms.fy)?)?,
                &forms.sloped,
            ) {
                (Some(RealSign::Zero), _) if interior => {
                    // Every open-slab fiber root is simple.
                    return Err(invalid(CurveError::InvalidBezierAlgebraicParameter));
                }
                (Some(RealSign::Zero) | None, _) => None,
                (Some(_), None) => Some(dy_sign()?),
                (Some(fy_sign), Some([_, tangent])) => optional_cross_sign(sign(&point, tangent)?)?
                    .map(|cross| {
                        if fy_sign == RealSign::Negative {
                            negate(cross)
                        } else {
                            cross
                        }
                    }),
            };
            Ok(Some(PolynomialLineSection2 {
                parameter,
                point,
                cross,
            }))
        };
        if vertical {
            return Ok(PolynomialLineSections2::Isolated(
                match section_at(x0.clone().into())? {
                    Some(section) => decided(storage::singleton(section))?,
                    None => Vec::new(),
                },
            ));
        }
        let mut sections = Vec::new();
        for candidate in candidates {
            if let Some(section) = section_at(candidate)? {
                decided(storage::push(&mut sections, section))?;
            }
        }
        Ok(PolynomialLineSections2::Isolated(sections))
    }

    /// The global line identity and the complete slab certificate together
    /// identify its ordered branch. Simple continuous roots cannot exchange
    /// order inside this slab. The checked sample fiber therefore selects a
    /// whole component. Its own authority interprets isolator endpoint
    /// ownership; a closed numerical box would not be a sufficient selector.
    fn selects_line_component(
        &self,
        slope: &Real,
        offset: &Real,
        policy: &CurveContext,
    ) -> ExactCurveResult<bool> {
        let point = self.checked_slab_sample()?;
        Ok(decided(
            crate::bezier_offset::point_affine_form_order_to_real(
                &point,
                &(-slope),
                &Real::one(),
                offset,
                policy,
            )
            .map_err(invalid)?,
        )? == Ordering::Equal)
    }

    /// A selected graph of an equation independent of x has constant y on
    /// its checked connected slab. This is a support proof, not an endpoint fit.
    pub(crate) fn has_constant_source_ordinate(
        &self,
        policy: &CurveContext,
    ) -> ExactCurveResult<bool> {
        for row in self.topology().graph_equation().coefficients.iter().skip(1) {
            if !polynomial_is_zero(row, policy)? {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// Selects a caller-certified global factor on this original graph arc.
    /// Its reduced open-fiber root cannot change factor inside the source slab.
    pub(crate) fn selects_component(
        &self,
        component: &hypersolve::BivariatePolynomial,
        policy: &CurveContext,
    ) -> ExactCurveResult<bool> {
        let point = self.checked_slab_sample()?;
        Ok(decided(
            crate::bezier_offset::point_rational_form_sign(
                &point,
                component,
                &hypersolve::BivariatePolynomial::new(vec![vec![Real::one()]]),
                policy,
            )
            .map_err(invalid)?,
        )? == RealSign::Zero)
    }

    /// Recover the checked fiber root at the topology's slab sample. This representative
    /// belongs to the parent branch and may lie outside a later trim.
    fn checked_slab_sample(&self) -> ExactCurveResult<CurvePoint2> {
        let slab = &self.topology().slabs()[self.slab];
        let root = &slab.roots()[self.root];
        Ok(PolynomialPoint2::from_fiber(
            decided(storage::copy_bivariate(self.fiber_equation()))?,
            BezierParameter2::Exact(slab.sample().clone()),
            std::slice::from_ref(root),
        )?
        .pop()
        .expect("one checked root supplies one selected point"))
    }

    /// The distinct real roots of a section's candidate polynomial in the
    /// source rectangle's first interval, in increasing order. Every root
    /// still needs replay on the original selected branch and active domain.
    /// A zero polynomial needs a component proof. Refused square-free,
    /// isolation or parameter rows block the entire section.
    pub(crate) fn section_abscissas(
        &self,
        substituted: Vec<Real>,
    ) -> ExactCurveResult<Vec<CurveParameter2>> {
        use hypersolve::bivariate_arithmetic::polynomial_trim_structural_zeros;
        let substituted = polynomial_trim_structural_zeros(substituted);
        if polynomial_is_zero(&substituted, &CurveContext::STRICT)? {
            // A continuous section needs its own component correspondence.
            return Err(blocked(UncertaintyReason::Unsupported));
        }
        if substituted.len() <= 1 {
            return Ok(Vec::new());
        }
        let polynomial = decided(crate::bezier_parameter::square_free_projection(substituted))?
            .ok_or_else(|| blocked(UncertaintyReason::Predicate))?;
        let equation =
            hypersolve::BivariatePolynomial::new(decided(storage::singleton(polynomial))?);
        let domain = &self.topology().domain().first;
        let zero =
            AlgebraicRootRepresentation::from_exact_value(&Real::zero()).map_err(row_failure)?;
        let report = isolate_bivariate_fiber_roots_at_algebraic_parameter(
            &equation,
            CurveResultantParameter::First,
            &zero,
            &domain[0],
            &domain[1],
            self.source.fiber_config,
            hyperlimit::PredicatePolicy::STRICT,
        );
        match report.status {
            AlgebraicFiberRootIsolationStatus::NoRoots => return Ok(Vec::new()),
            AlgebraicFiberRootIsolationStatus::StorageUnavailable => {
                return Err(blocked(UncertaintyReason::StorageUnavailable));
            }
            AlgebraicFiberRootIsolationStatus::BudgetExhausted
            | AlgebraicFiberRootIsolationStatus::DepthLimit => {
                return Err(blocked(UncertaintyReason::BudgetExhausted));
            }
            AlgebraicFiberRootIsolationStatus::UnsupportedCoefficient => {
                return Err(blocked(UncertaintyReason::Unsupported));
            }
            _ => {}
        }
        if report.certainty != Certainty::Exact
            || report.status != AlgebraicFiberRootIsolationStatus::Isolated
        {
            return Err(blocked(UncertaintyReason::Predicate));
        }
        let mut parameters = decided(storage::workspace(report.intervals.len()))?;
        for (index, interval) in report.intervals.into_iter().enumerate() {
            let mut root = AlgebraicRootRepresentation {
                polynomial_coefficients: decided(storage::copy(&equation.coefficients[0]))?,
                interval,
                interval_index: index,
                validation: zero.validation.clone(),
                ..zero
            };
            root.validation = hypersolve::validate_algebraic_root_representation(
                &root,
                hyperlimit::PredicatePolicy::STRICT,
            );
            if !root.is_valid() {
                return Err(invalid(CurveError::InvalidBezierAlgebraicParameter));
            }
            parameters.push(parameter(&root)?.into());
        }
        Ok(parameters)
    }

    /// Locate a point in the original injective graph chart. The inverse
    /// similarity recovers the source coordinates. A known query point keeps
    /// its ordinate after an exact equation, branch-rank and full-census proof;
    /// other parameters use equality with the selected source fiber.
    pub(crate) fn point_parameter(
        &self,
        point: &CurvePoint2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Option<CurveParameter2>> {
        // A general rational image may have multiple or continuous
        // preimages; maps certified as exact similarities give their composed
        // affine view, while the final incidence check below still replays the
        // authoritative maps through `map_point`.
        let Some(view) = decided(optional_predicate(self.certify_similarity_view()))? else {
            // Other exact nonsingular affine views invert the same way.
            let Some(([a, b, d, e, x, y], _)) = decided(self.inverse_affine_view())? else {
                return self.nonlinear_point_parameter(point, policy);
            };
            return self.located_parameter(point, [a, b, x], [d, e, y], policy);
        };
        let (form, ordinate_form) = match &view {
            Some(image) => {
                let inverse = image.inverse().map_err(invalid)?;
                let (a, b, c, d, x, y) = inverse.affine_components();
                (
                    [a.clone(), b.clone(), x.clone()],
                    [c.clone(), d.clone(), y.clone()],
                )
            }
            None => (
                [Real::one(), Real::zero(), Real::zero()],
                [Real::zero(), Real::one(), Real::zero()],
            ),
        };
        self.located_parameter(point, form, ordinate_form, policy)
    }

    /// Complete finite preimages; `None` denotes a constant image equal to
    /// the query. The old single-location consumer keeps its uniqueness rule.
    pub(crate) fn point_parameters(
        &self,
        point: &CurvePoint2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Option<Vec<CurveParameter2>>> {
        if decided(optional_predicate(self.certify_similarity_view()))?.is_some()
            || decided(self.inverse_affine_view())?.is_some()
        {
            return Ok(Some(match self.point_parameter(point, policy)? {
                Some(parameter) => decided(storage::singleton(parameter))?,
                None => Vec::new(),
            }));
        }
        // Preserve the original ordinary-section and constant-image proofs
        // before spending work on previously unsupported common components.
        let mut common = [mapped_chord::CommonSectionAttempt2::default(); 2];
        match self.nonlinear_point_parameters_in_map(point, policy, None, &mut common) {
            Err(ExactCurveError::Blocked(blocker))
                if blocker.reason() == UncertaintyReason::Unsupported
                    && self.certifies_constant_image(None)? =>
            {
                Ok(if decided(self.endpoints[0].same_point(point, policy))? {
                    None
                } else {
                    Some(Vec::new())
                })
            }
            Err(ExactCurveError::Blocked(blocker))
                if blocker.reason() == UncertaintyReason::Unsupported =>
            {
                common
                    .iter_mut()
                    .for_each(mapped_chord::CommonSectionAttempt2::enable);
                self.nonlinear_point_parameters_in_map(point, policy, None, &mut common)
                    .map(Some)
            }
            result => result.map(Some),
        }
    }

    /// Locate all preimages of a point after an additional rational map. Distinguish a
    /// constant image from a finite list, respecting excluded denominators before
    /// admitting a whole domain.
    pub(crate) fn mapped_point_locations(
        &self,
        point: &CurvePoint2,
        map: &crate::RationalMap2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurvePointLocations2> {
        let locations = |parameters: Option<Vec<CurveParameter2>>| {
            let Some(parameters) = parameters else {
                return Ok(CurvePointLocations2::EntireCurve);
            };
            let mut visits = decided(storage::workspace(parameters.len()))?;
            for p in parameters {
                visits.push(CurveLocation2::new(
                    0,
                    CurveSpanRange2::from_affine_chart(&Real::one(), &Real::zero()),
                    p,
                ));
            }
            Ok(CurvePointLocations2::Locations(visits))
        };
        // Affine maps have a constant, already checked denominator. Retain the
        // existing inverse-chart fast paths when this temporary image is valid.
        if hypersolve::bivariate_arithmetic::bivariate_active_total_degree(map.denominator())
            == Some(0)
            && decided(optional_predicate(map.rational_affine()))?.is_some()
        {
            return self
                .mapped_branch(map)?
                .point_parameters(point, policy)
                .and_then(locations);
        }
        let mut common = [mapped_chord::CommonSectionAttempt2::default(); 2];
        match self.nonlinear_point_parameters_in_map(point, policy, Some(map), &mut common) {
            Err(ExactCurveError::Blocked(blocker))
                if blocker.reason() == UncertaintyReason::Unsupported
                    && self.certifies_constant_image(Some(map))? =>
            {
                if let Err(error) = map.bounds(&self.bounds()?) {
                    if matches!(&error, ExactCurveError::Blocked(b)
                        if b.reason().is_resource_failure())
                    {
                        return Err(error);
                    }
                    return self.constant_mapped_point_locations(point, map, policy);
                }
                let image = self.endpoints[0].rational_image_with_policy(map, policy)?;
                locations(if decided(image.same_point(point, policy))? {
                    None
                } else {
                    Some(Vec::new())
                })
            }
            Err(ExactCurveError::Blocked(blocker))
                if blocker.reason() == UncertaintyReason::Unsupported =>
            {
                common
                    .iter_mut()
                    .for_each(mapped_chord::CommonSectionAttempt2::enable);
                self.nonlinear_point_parameters_in_map(point, policy, Some(map), &mut common)
                    .and_then(|parameters| locations(Some(parameters)))
            }
            result => result.and_then(|parameters| locations(Some(parameters))),
        }
    }

    /// Compose one coordinate of an optional additional map with the branch image,
    /// preserving its denominator for exact section and derivative queries.
    fn mapped_coordinate_form(
        &self,
        axis: usize,
        map: Option<&crate::RationalMap2>,
    ) -> ExactCurveResult<Option<CoordinateForm>> {
        decided(optional_predicate(match map {
            None => self.coordinate_form(axis),
            Some(map) => self.pullback_form(
                decided(storage::copy_bivariate(&map.numerators()[axis]))?,
                decided(storage::copy_bivariate(map.denominator()))?,
            ),
        }))
    }

    // A rational coordinate with zero tangent derivative on this connected
    // regular graph has one constant value wherever it is defined. Analytic
    // continuation across isolated guard zeros cannot introduce a second
    // constant, but does not admit those excluded parameters. Retained maps
    // have nonzero denominator proofs; an extra map needs either a nonzero
    // box proof or a complete guard census before publishing its domain.
    /// Test whether both rational coordinates have zero tangent derivative modulo the
    /// reduced equation. A proof applies wherever the map is defined and does not remove
    /// pole exclusions. An inconclusive test returns false.
    /// A refused derivative, product or divisibility row stops the search
    /// before either another coordinate or a shared-component fallback.
    fn certifies_constant_image(
        &self,
        map: Option<&crate::RationalMap2>,
    ) -> ExactCurveResult<bool> {
        use CurveResultantParameter::{First, Second};
        let equation = self.topology().geometric_equation();
        let fx = equation.partial_derivative(First).map_err(row_failure)?;
        let fy = equation.partial_derivative(Second).map_err(row_failure)?;
        for axis in 0..2 {
            let Some((n, w)) = self.mapped_coordinate_form(axis, map)? else {
                return Ok(false);
            };
            let d = |variable| {
                n.partial_derivative(variable)?
                    .product(&w)?
                    .difference(&n.product(&w.partial_derivative(variable)?)?)
            };
            let along = d(First)
                .and_then(|dx| dx.product(&fy)?.difference(&d(Second)?.product(&fx)?))
                .map_err(row_failure)?;
            if decided(crate::policy::optional_predicate(
                along.exact_quotient(equation),
            ))?
            .is_none()
            {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// Find the sole preimage when it exists. A finite list with multiple visits blocks
    /// this single-location query as unsupported.
    fn nonlinear_point_parameter(
        &self,
        point: &CurvePoint2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Option<CurveParameter2>> {
        let mut parameters = self.nonlinear_point_parameters(point, policy)?;
        if parameters.len() > 1 {
            return Err(blocked(UncertaintyReason::Unsupported));
        }
        Ok(parameters.pop())
    }

    /// Locates a point on a retained rational image. Under a certified
    /// injective map chain, a point with that exact construction is located
    /// on the source branch. Otherwise the pulled-back vertical (or, for a
    /// vertical image, horizontal) coordinate level supplies candidates.
    /// Authored coordinates keep the native section path; selected coordinates
    /// use the caller-field resultant. Only sections proved equal to the full
    /// original point are kept. Every distinct finite preimage is retained;
    /// continuous sections require a separate constant-image proof.
    fn nonlinear_point_parameters(
        &self,
        point: &CurvePoint2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Vec<CurveParameter2>> {
        self.nonlinear_point_parameters_in_map(
            point,
            policy,
            None,
            &mut [mapped_chord::CommonSectionAttempt2::complete(); 2],
        )
    }

    /// Recover ordered, distinct preimages using a matching injective construction or a
    /// coordinate section. Check both coordinates of each candidate and defer continuous
    /// sections to the caller's constant-image analysis. A missing recipe
    /// can still allow a section proof. Invalid input and resource failures
    /// in a recipe terminate the search with the original diagnostic.
    fn nonlinear_point_parameters_in_map(
        &self,
        point: &CurvePoint2,
        policy: &CurveContext,
        map: Option<&crate::RationalMap2>,
        common: &mut [mapped_chord::CommonSectionAttempt2; 2],
    ) -> ExactCurveResult<Vec<CurveParameter2>> {
        if map.is_none() && decided(self.injective_image_orientation())?.is_some() {
            let mut source = Some(point.clone());
            if let Some(transform) = &self.transform {
                source = match crate::error::optional_exact_proof(point.definition())? {
                    Some(crate::CurvePointDefinition2::Similarity {
                        source,
                        transform: image,
                    }) if image == *transform => Some(source),
                    _ => None,
                };
            }
            for map in self.rational_maps().iter().rev() {
                let Some(point) = source else { break };
                source = match crate::error::optional_exact_proof(point.definition())? {
                    Some(crate::CurvePointDefinition2::RationalImage { source, map: image })
                        if image == *map =>
                    {
                        Some(source)
                    }
                    _ => None,
                };
            }
            if let Some(source) = source
                && let Some(parameter) = self
                    .source_branch(policy)?
                    .point_parameter(&source, policy)?
            {
                return decided(storage::singleton(parameter));
            }
        }
        let sections = if let Some(coordinates) = point.coordinates().filter(|_| map.is_none()) {
            let vertical =
                crate::LineSeg2::coordinate_level(crate::Axis2::X, coordinates.x(), Real::one())
                    .map_err(invalid)?;
            match self.pullback_line_sections(&vertical, policy) {
                Ok(sections) => sections,
                Err(ExactCurveError::Blocked(blocker))
                    if blocker.reason() == UncertaintyReason::Unsupported =>
                {
                    let horizontal = crate::LineSeg2::coordinate_level(
                        crate::Axis2::Y,
                        coordinates.y(),
                        Real::one(),
                    )
                    .map_err(invalid)?;
                    self.pullback_line_sections(&horizontal, policy)?
                }
                Err(error) => return Err(error),
            }
        } else {
            let selected = match self.mapped_selected_axis_sections(
                point,
                crate::Axis2::X,
                map,
                policy,
                &mut common[0],
            ) {
                Ok(sections) => sections,
                Err(ExactCurveError::Blocked(blocker))
                    if blocker.reason() == UncertaintyReason::Unsupported =>
                {
                    self.mapped_selected_axis_sections(
                        point,
                        crate::Axis2::Y,
                        map,
                        policy,
                        &mut common[1],
                    )?
                }
                Err(error) => return Err(error),
            };
            Some(PolynomialLineSections2::Isolated(selected))
        };
        let Some(PolynomialLineSections2::Isolated(sections)) = sections else {
            return Err(blocked(UncertaintyReason::Unsupported));
        };
        let mut found: Vec<CurveParameter2> = Vec::new();
        for section in sections {
            if !decided(section.point.same_point(point, policy))? {
                continue;
            }
            let mut index = 0;
            while index < found.len()
                && decided(
                    found[index]
                        .cmp_by_refinement(&section.parameter, policy)
                        .map_err(invalid)?,
                )?
                .is_lt()
            {
                index += 1;
            }
            if index == found.len()
                || !decided(
                    found[index]
                        .cmp_by_refinement(&section.parameter, policy)
                        .map_err(invalid)?,
                )?
                .is_eq()
            {
                decided(storage::reserve_for_append(&mut found, 1))?;
                found.insert(index, section.parameter);
            }
        }
        Ok(found)
    }

    /// The parameter of `point` through the source-chart inverse forms
    /// `form` (abscissa) and `ordinate_form`, proved against the branch.
    fn located_parameter(
        &self,
        point: &CurvePoint2,
        form: [Real; 3],
        ordinate_form: [Real; 3],
        policy: &CurveContext,
    ) -> ExactCurveResult<Option<CurveParameter2>> {
        let mut parameter = decided(
            crate::bezier_offset::point_affine_form_parameter(point, &form, policy)
                .map_err(invalid)?,
        )?;
        let first = decided(
            parameter
                .cmp_by_refinement(self.range.start(), policy)
                .map_err(invalid)?,
        )?;
        let last = decided(
            parameter
                .cmp_by_refinement(self.range.end(), policy)
                .map_err(invalid)?,
        )?;
        if first.is_lt() || last.is_gt() {
            return Ok(None);
        }
        let query_parameter =
            |parameter: CurveParameter2| -> ExactCurveResult<Option<CurveParameter2>> {
                let parameter = if parameter.as_polynomial_query().is_some() {
                    parameter
                } else {
                    // An affine coordinate of this known point can lack a rational
                    // source lift. Retain its original point/field recipe instead
                    // of requiring a new scalar projection of the coordinate.
                    let query = crate::bezier_offset::PointFormSource2::new(
                        point.clone(),
                        hypersolve::BivariatePolynomial::new(vec![
                            vec![form[2].clone(), form[1].clone()],
                            vec![form[0].clone()],
                        ]),
                        hypersolve::BivariatePolynomial::new(vec![vec![Real::one()]]),
                    );
                    CurveParameter2::from_polynomial_query(decided(
                        crate::selected_query_scalar::SelectedQueryScalar2::replay(query, policy)
                            .map_err(invalid)?,
                    )?)
                };
                let ordinate = crate::bezier_offset::PointFormSource2::new(
                    point.clone(),
                    hypersolve::BivariatePolynomial::new(vec![
                        vec![ordinate_form[2].clone(), ordinate_form[1].clone()],
                        vec![ordinate_form[0].clone()],
                    ]),
                    hypersolve::BivariatePolynomial::new(vec![vec![Real::one()]]),
                );
                let Some((rank, count)) = PolynomialPoint2::query_fiber_rank(
                    self.fiber_equation(),
                    &parameter,
                    &ordinate,
                    &self.topology().domain().second,
                    policy,
                )?
                else {
                    return Ok(None);
                };
                if count != self.topology().slabs()[self.slab].arcs().len() {
                    return Err(invalid(CurveError::InvalidBezierAlgebraicParameter));
                }
                Ok((rank == self.root).then_some(parameter))
            };
        let expected = if first.is_eq() {
            parameter = self.range.start().clone();
            self.endpoints[0].clone()
        } else if last.is_eq() {
            parameter = self.range.end().clone();
            self.endpoints[1].clone()
        } else if parameter.as_polynomial_query().is_some() {
            return query_parameter(parameter);
        } else {
            let source = match self.interior_point(&parameter, policy) {
                Ok(source) => source,
                Err(ExactCurveError::Blocked(blocker))
                    if blocker.reason() == UncertaintyReason::Unsupported =>
                {
                    return query_parameter(parameter);
                }
                Err(error) => return Err(error),
            };
            self.map_point(source, policy)?
        };
        Ok(decided(expected.same_point(point, policy))?.then_some(parameter))
    }

    /// Check the retained closed interval in source coordinates, reusing the stored
    /// endpoints even after reversal. Evaluate and map an interior fiber only after
    /// deciding membership.
    pub(super) fn point_at(
        &self,
        value: &CurveParameter2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurvePoint2> {
        let compare =
            |boundary| decided(value.cmp_by_refinement(boundary, policy).map_err(invalid)?);
        let first = compare(self.range.start())?;
        let last = compare(self.range.end())?;
        if first.is_lt() || last.is_gt() {
            return Err(invalid(CurveError::InvalidCurveParameter));
        }
        if first.is_eq() {
            return Ok(self.endpoints[0].clone());
        }
        if last.is_eq() {
            return Ok(self.endpoints[1].clone());
        }
        self.map_point(self.interior_point(value, policy)?, policy)
    }

    /// Select the interior ordinate by its slab rank, preserving selected abscissa
    /// dependencies. Require a complete strict fiber census consistent with the admitted
    /// slab and propagate isolation limits.
    fn interior_point(
        &self,
        value: &CurveParameter2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurvePoint2> {
        if value.as_polynomial_query().is_some() {
            return self.query_fiber_point(value, policy);
        }
        let (base, equation, map) = if let Some(base) = value.as_bezier_parameter() {
            (
                base.clone(),
                decided(storage::copy_bivariate(self.fiber_equation()))?,
                None,
            )
        } else {
            let (base, equation, map) = abscissa::pullback(self.fiber_equation(), value, policy)?;
            (base, equation, Some(map))
        };
        let root = match &base {
            BezierParameter2::Exact(value) => {
                AlgebraicRootRepresentation::from_exact_value(value).map_err(row_failure)?
            }
            BezierParameter2::Algebraic(value) => {
                parameter_representation(value, policy).map_err(invalid)?
            }
        };
        let domain = &self.topology().domain().second;
        let report = isolate_bivariate_fiber_roots_at_algebraic_parameter(
            &equation,
            CurveResultantParameter::First,
            &root,
            &domain[0],
            &domain[1],
            self.source.fiber_config,
            hyperlimit::PredicatePolicy::STRICT,
        );
        match report.status {
            AlgebraicFiberRootIsolationStatus::StorageUnavailable => {
                return Err(blocked(UncertaintyReason::StorageUnavailable));
            }
            AlgebraicFiberRootIsolationStatus::BudgetExhausted
            | AlgebraicFiberRootIsolationStatus::DepthLimit => {
                return Err(blocked(UncertaintyReason::BudgetExhausted));
            }
            AlgebraicFiberRootIsolationStatus::UnsupportedCoefficient => {
                return Err(blocked(UncertaintyReason::Unsupported));
            }
            _ => {}
        }
        if report.certainty != Certainty::Exact
            || report.status != AlgebraicFiberRootIsolationStatus::Isolated
        {
            return Err(blocked(UncertaintyReason::Predicate));
        }
        // Projection completeness proves every open fiber has the same ordered
        // distinct roots. A contradictory census must never select a different arc.
        if report.intervals.len() != self.topology().slabs()[self.slab].arcs().len() {
            return Err(invalid(CurveError::InvalidBezierAlgebraicParameter));
        }
        let mut points =
            PolynomialPoint2::from_fiber(equation, base, &report.intervals[self.root..=self.root])?;
        let point = points
            .pop()
            .ok_or_else(|| invalid(CurveError::InvalidBezierAlgebraicParameter))?;
        match map {
            Some(map) => point.rational_image(&map),
            None => Ok(point),
        }
    }

    /// Reuse a source point only after proving branch incidence and matching the requested abscissa. Otherwise isolate the selected ordinate over that parameter.
    fn query_fiber_point(
        &self,
        value: &CurveParameter2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurvePoint2> {
        if self.maps.is_none()
            && let Some(query) = value.as_polynomial_query()
        {
            let source = query.source_point();
            // An affine-form parameter can pull back a similarity and retain
            // its point in the source chart. Try both exact interpretations;
            // each must prove branch incidence and the requested abscissa.
            for source_chart in [false, true] {
                if source_chart && self.transform.is_none() {
                    continue;
                }
                let retained = (|| {
                    let candidate = if source_chart {
                        self.map_point(source.clone(), policy)?
                    } else {
                        source.clone()
                    };
                    let Some(parameter) = self.point_parameter(&candidate, policy)? else {
                        return Ok(None);
                    };
                    if decided(
                        parameter
                            .cmp_by_refinement(value, policy)
                            .map_err(invalid)?,
                    )? != Ordering::Equal
                    {
                        return Ok(None);
                    }
                    Ok(Some(if source_chart {
                        source.clone()
                    } else {
                        match &self.transform {
                            Some(transform) => CurvePoint2::from(
                                BezierSimilarityPoint2::new(
                                    candidate,
                                    transform.inverse().map_err(invalid)?,
                                    policy,
                                )
                                .map_err(invalid)?,
                            ),
                            None => candidate,
                        }
                    }))
                })();
                if let Some(point) = crate::error::optional_exact_proof(retained)?.flatten() {
                    return Ok(point);
                }
            }
        }
        let equation = self.fiber_equation();
        let report = PolynomialPoint2::query_fiber_roots(
            equation,
            value,
            &self.topology().domain().second,
            self.source.fiber_config,
            policy,
        )?;
        // The source topology proves this census and ordinal on the open slab.
        // Reject a contradictory fiber instead of choosing another branch.
        if report.len() != self.topology().slabs()[self.slab].arcs().len() {
            return Err(invalid(CurveError::InvalidBezierAlgebraicParameter));
        }
        let mut points = PolynomialPoint2::from_parameter_fiber(
            decided(storage::copy_bivariate(equation))?,
            value.clone(),
            &report[self.root..=self.root],
            policy,
        )?;
        points
            .pop()
            .ok_or_else(|| invalid(CurveError::InvalidBezierAlgebraicParameter))
    }

    /// Extend the map list only after proving the new guard on the current
    /// box. Copy each preceding definition once and fold a final similarity
    /// into the list before the new map. Freeze the completed list before
    /// transporting endpoints. A failed endpoint drops the new list.
    fn mapped_branch(&self, map: &crate::RationalMap2) -> ExactCurveResult<Self> {
        map.bounds(&self.bounds()?)?;
        let mut branch = self.source_view();
        let count = self
            .rational_maps()
            .len()
            .checked_add(if self.transform.is_some() { 2 } else { 1 })
            .ok_or_else(|| blocked(UncertaintyReason::StorageUnavailable))?;
        let mut maps = decided(storage::workspace(count))?;
        for previous in self.rational_maps() {
            maps.push(decided(previous.copy_definition())?);
        }
        if let Some(transform) = &self.transform {
            maps.push(decided(crate::RationalMap2::from_similarity(transform))?);
        }
        maps.push(decided(map.copy_definition())?);
        branch.maps = Some(decided(storage::share_slice(maps))?);
        branch.endpoints = [
            self.endpoints[0].rational_image(map)?,
            self.endpoints[1].rational_image(map)?,
        ];
        Ok(branch)
    }

    /// Apply retained rational guards in construction order, then carry the selected point through the outer similarity with its local replay requirement.
    fn map_point(
        &self,
        mut point: CurvePoint2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurvePoint2> {
        for map in self.rational_maps() {
            point = point.rational_image(map)?;
        }
        Ok(match &self.transform {
            Some(transform) => CurvePoint2::from(
                BezierSimilarityPoint2::new(point, transform.clone(), policy).map_err(invalid)?,
            ),
            None => point,
        })
    }

    /// Reverse traversal while retaining the selected slab, parameter chart and endpoint evidence.
    pub(crate) fn reversed(&self) -> Self {
        let mut result = self.clone();
        result.reversed = !result.reversed;
        result
    }

    /// Compose the branch map in world order and transport both selected endpoints with their inherited construction evidence.
    /// If either image owner is refused, the original branch remains intact.
    pub(super) fn transformed(
        &self,
        transform: &Similarity2,
        policy: &CurveContext,
    ) -> crate::CurveResult<Self> {
        let mut result = self.clone();
        result.transform = Some(
            self.transform
                .as_ref()
                .map_or_else(|| transform.clone(), |source| source.then(transform)),
        );
        let image = |point| {
            BezierSimilarityPoint2::new(point, transform.clone(), policy).map(CurvePoint2::from)
        };
        let [start, end] = self.endpoints.clone();
        result.endpoints = [image(start)?, image(end)?];
        Ok(result)
    }

    /// Restricts a source whose range order, containment and endpoint incidence
    /// have already been certified by the arrangement. Preserve those points
    /// instead of reconstructing their selected fibers.
    pub(crate) fn restricted_with_certified_endpoints(
        &self,
        range: CurveParameterRange2,
        endpoints: [CurvePoint2; 2],
    ) -> Self {
        let mut result = self.clone();
        result.range = range;
        result.endpoints = endpoints;
        result
    }

    /// Require an increasing interval, recover both exact endpoints on the current
    /// branch and retain traversal, chart and map history on the restriction.
    pub(crate) fn restricted(
        &self,
        start: CurveParameter2,
        end: CurveParameter2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Self> {
        if decided(start.cmp_by_refinement(&end, policy).map_err(invalid)?)? != Ordering::Less {
            return Err(invalid(CurveError::InvalidCurveRange));
        }
        let endpoints = [self.point_at(&start, policy)?, self.point_at(&end, policy)?];
        let mut result = self.clone();
        result.range = CurveParameterRange2::new_validated(start, end);
        result.endpoints = endpoints;
        Ok(result)
    }

    /// Tighten the source rectangle where strict endpoint enclosures allow, then
    /// transport it to the image. An inconclusive tightening leaves the wider source
    /// bound in force.
    pub(super) fn bounds(&self) -> ExactCurveResult<Aabb2> {
        let domain = self.topology().domain();
        let mut lower = domain.first[0].clone();
        let mut upper = domain.first[1].clone();
        // Retained scalar enclosures are exact evidence in the source chart.
        // A loose or unavailable enclosure keeps the original conservative
        // side; it never rejects a supported selected parameter.
        if let Some((start, _)) = self.range.start().scalar_bounds()
            && crate::classify::compare_reals(start, &lower, &CurveContext::STRICT)
                == Some(Ordering::Greater)
        {
            lower = start.clone();
        }
        if let Some((_, end)) = self.range.end().scalar_bounds()
            && crate::classify::compare_reals(end, &upper, &CurveContext::STRICT)
                == Some(Ordering::Less)
        {
            upper = end.clone();
        }
        self.image_box(Aabb2::new_unchecked(
            Point2::new(lower, domain.second[0].clone()),
            Point2::new(upper, domain.second[1].clone()),
        ))
    }

    /// Propagate the enclosing rectangle through each guarded rational map and bound the
    /// four corners after the final similarity. Forward denominator and enclosure
    /// failures.
    fn image_box(&self, mut bounds: Aabb2) -> ExactCurveResult<Aabb2> {
        for map in self.rational_maps() {
            bounds = map.propagated_bounds(&bounds)?;
        }
        let mut corners = decided(storage::workspace(4))?;
        for x in [bounds.min().x(), bounds.max().x()] {
            for y in [bounds.min().y(), bounds.max().y()] {
                let point = Point2::new(x.clone(), y.clone());
                corners.push(
                    self.transform
                        .as_ref()
                        .map_or_else(|| point.clone(), |map| map.transform_point(&point)),
                );
            }
        }
        decided(Aabb2::from_points(&corners))
    }
}

impl Curve2 {
    /// Maps a polynomial branch through rational coordinates, retaining its
    /// source parameter chart and original pole guards. The whole selected source
    /// box must certify a nonzero denominator; other carriers report a blocker.
    /// Injectivity is a separate claim, checked by callers that require it.
    /// Refusing a coefficient copy, the new shared list, the branch owner or
    /// the curve owner blocks evaluation and leaves the original branch
    /// intact. Scalar and endpoint storage still have separate costs.
    pub fn rational_image(&self, map: &crate::RationalMap2) -> ExactCurveResult<Self> {
        let source = self
            .polynomial_branch()
            .ok_or_else(|| blocked(UncertaintyReason::Unsupported))?;
        Self::from_polynomial_branch(source.mapped_branch(map)?, CurveOperation2::Evaluation)
    }

    /// Borrow the selected graph with its source and root identity. Unchanged
    /// fragments and supports share this branch. A new restriction, reversal
    /// or image can retain its source without sharing the branch itself.
    pub fn polynomial_branch(&self) -> Option<&PolynomialCurveBranch2> {
        match &self.data.carrier {
            CurveCarrier2::Polynomial(branch) => Some(branch),
            _ => None,
        }
    }

    /// Share this graph as a fragment. A different domain, image or traversal
    /// requires a newly validated branch. No curve caches enter the fragment.
    pub(crate) fn polynomial_fragment(&self) -> Option<crate::BezierSplitFragment2> {
        match &self.data.carrier {
            CurveCarrier2::Polynomial(branch) => {
                Some(crate::BezierSplitFragment2::Polynomial(branch.clone()))
            }
            _ => None,
        }
    }

    /// Evaluate an unchanged selected graph in a new curve with fresh caches.
    /// Refusal of the curve owner blocks the caller without copying the graph.
    pub(crate) fn from_shared_polynomial_branch(
        branch: &Shared<PolynomialCurveBranch2>,
        operation: CurveOperation2,
    ) -> ExactCurveResult<Self> {
        crate::policy::curve_result_with_work(|| {
            Self::from_retained_fragment(crate::BezierSplitFragment2::Polynomial(branch.clone()))
        })
        .map_err(|cause| {
            ExactCurveError::invalid(operation, CurveFamily2::ImplicitPolynomial, cause)
        })
    }

    /// Publish a selected graph with fresh caches for its own domain and
    /// traversal. Refusal of the branch owner or the shared curve owner and
    /// cancellation before publication block the requesting operation.
    pub(crate) fn from_polynomial_branch(
        branch: PolynomialCurveBranch2,
        operation: CurveOperation2,
    ) -> ExactCurveResult<Self> {
        crate::policy::curve_result_with_work(|| {
            let branch = storage::share(branch)?;
            let data = CurveData2::new(CurveCarrier2::Polynomial(branch), None);
            storage::share(data).map(|data| Self { data })
        })
        .map_err(|cause| {
            ExactCurveError::invalid(operation, CurveFamily2::ImplicitPolynomial, cause)
        })
    }
}

#[cfg(test)]
/// Check local and inherited policy receipts on selected polynomial branch endpoints.
mod policy_tests {
    use super::*;
    use hypersolve::bivariate_topology::{BivariateCurveDomain, decompose_bivariate_curve};

    /// Require strict refusal and observe the inherited receipt in a fresh
    /// approved scope for this individual query.
    #[track_caller]
    fn qualified_query<T: std::fmt::Debug>(query: impl Fn() -> ExactCurveResult<T>) -> T {
        let strict = crate::evaluate_under(hyperlimit::PredicatePolicy::STRICT, &query);
        assert!(
            matches!(strict.as_unverified(), Err(ExactCurveError::Blocked(blocker))
            if blocker.reason() == UncertaintyReason::Unsupported),
            "{strict:?}"
        );
        let approved = crate::evaluate_under(hyperlimit::PredicatePolicy::APPROXIMATE_512, query);
        assert_eq!(
            approved.certainty(),
            crate::CurveCertainty::Approximate512Consumed
        );
        approved.into_unverified().unwrap()
    }

    /// Retain the parent receipt through a locally certified translation and
    /// consume it in each query on both generations of the selected point.
    #[test]
    fn selected_similarity_keeps_approximate_endpoint_dependencies() {
        let topology = decompose_bivariate_curve(
            &hypersolve::BivariatePolynomial::new(vec![vec![
                5.into(),
                5.into(),
                0.into(),
                0.into(),
                0.into(),
                1.into(),
            ]]),
            &BivariateCurveDomain {
                first: [(-1).into(), 1.into()],
                second: [(-2).into(), 2.into()],
            },
            Default::default(),
        )
        .unwrap();
        let source = PolynomialCurveSet2::from_topology(topology, Default::default()).unwrap();
        let branch = source.curves()[0].polynomial_branch().unwrap();
        let translation = Similarity2::try_from_real_affine(
            1.into(),
            0.into(),
            0.into(),
            1.into(),
            1.into(),
            0.into(),
        )
        .unwrap();
        let aggregate = crate::evaluate_under(hyperlimit::PredicatePolicy::APPROXIMATE_512, || {
            let parent = crate::policy::resolve_certified_operation(
                &CurveContext::APPROXIMATE_512,
                |policy| {
                    // Seed an actual consumed-policy receipt, independently
                    // of the following locally exact image construction.
                    policy.observe_approximate_512();
                    branch.transformed(&translation, policy)
                },
            )
            .unwrap();
            assert_eq!(
                parent.certainty,
                crate::CurveCertainty::Approximate512Consumed
            );
            let child = crate::policy::resolve_certified_operation(
                &CurveContext::APPROXIMATE_512,
                |policy| parent.value.transformed(&translation, policy),
            )
            .unwrap();
            assert_eq!(child.certainty, crate::CurveCertainty::Certified);
            for endpoint in [&parent.value.endpoints[0], &child.value.endpoints[0]] {
                let policy = CurveContext::APPROXIMATE_512;
                policy.strict_predicate_pass(|| {
                    let probe = endpoint.coincides_with_with_policy(endpoint, &policy);
                    assert_eq!(
                        probe.value,
                        Classification::Uncertain(UncertaintyReason::Unsupported)
                    );
                    assert_eq!(probe.certainty, crate::CurveCertainty::Certified);
                });
                let constant = endpoint.affine_form(0.into(), 0.into(), 7.into());
                let one = hypersolve::BivariatePolynomial::new(vec![vec![1.into()]]);
                assert!(qualified_query(|| endpoint.coincides_with(endpoint)));
                assert_eq!(
                    qualified_query(|| endpoint.compare_coordinate(endpoint, crate::Axis2::X)),
                    Ordering::Equal
                );
                assert_eq!(
                    qualified_query(|| constant.compare_to_real(&7.into())),
                    Ordering::Equal
                );
                assert_eq!(qualified_query(|| constant.bounds()), (7.into(), 7.into()));
                assert_eq!(
                    qualified_query(|| constant.parameter()),
                    CurveParameter2::from(Real::from(7))
                );
                let _ = qualified_query(|| endpoint.bounds());
                let rational = qualified_query(|| endpoint.rational_form(one.clone(), one.clone()));
                assert_eq!(
                    qualified_query(|| rational.compare_to_real(&1.into())),
                    Ordering::Equal
                );
            }
            let [left, right] = &child.value.endpoints;
            let x = |point: &CurvePoint2| point.affine_form(1.into(), 0.into(), 0.into());
            assert_eq!(
                qualified_query(|| x(left).compare(&x(right))),
                Ordering::Less
            );
            assert_eq!(
                qualified_query(|| x(right).compare(&x(left))),
                Ordering::Greater
            );
            crate::evaluate_under(hyperlimit::PredicatePolicy::STRICT, || {
                for endpoint in &child.value.endpoints {
                    let query = endpoint
                        .affine_form(0.into(), 1.into(), 0.into())
                        .compare_to_real(&Real::zero());
                    assert!(matches!(query, Err(ExactCurveError::Blocked(blocker))
                        if blocker.reason() == UncertaintyReason::Unsupported));
                    let replay = endpoint
                        .definition()
                        .and_then(crate::CurvePointDefinition2::into_point);
                    assert!(matches!(replay, Err(ExactCurveError::Blocked(blocker))
                        if blocker.reason() == UncertaintyReason::Unsupported));
                }
            })
            .certified()
            .unwrap();
        });
        assert_eq!(
            aggregate.certainty(),
            crate::CurveCertainty::Approximate512Consumed
        );
    }

    /// An unclassified tangent may survive an ordinary sign decline. Even
    /// outside the scope that refused work or storage, a refusal must escape.
    #[test]
    fn optional_cross_sign_keeps_resource_diagnostics() {
        use Classification::{Decided, Uncertain};
        use UncertaintyReason::{BudgetExhausted, RealSign as SignDeclined, StorageUnavailable};
        for sign in [RealSign::Positive, RealSign::Zero, RealSign::Negative] {
            assert_eq!(optional_cross_sign(Decided(sign)).unwrap(), Some(sign));
        }
        assert_eq!(optional_cross_sign(Uncertain(SignDeclined)).unwrap(), None);
        for reason in [BudgetExhausted, StorageUnavailable] {
            assert!(
                matches!(optional_cross_sign(Uncertain(reason)),
                Err(ExactCurveError::Blocked(b)) if b.reason()==reason &&
                b.operation()==CurveOperation2::Evaluation &&
                b.family()==Some(CurveFamily2::ImplicitPolynomial)),
                "{reason:?}"
            );
        }
    }

    /// The orientation-reversing map (x,y) ↦ (3−x, 2y+1) has determinant −2.
    /// Work denial must reach both the rectangle proofs and the point image.
    #[test]
    fn rational_image_and_box_proofs_observe_refusal() {
        use crate::test_support::{after_denial, point as p};
        let map = crate::test_support::decided(crate::RationalMap2::from_affine(
            &[-1, 0, 0, 2, 3, 1].map(Real::from),
        ));
        let domain = Aabb2::new_unchecked(p(0, 0), p(2, 3));
        let point = CurvePoint2::from(p(2, 3));
        let check = || {
            let image = map.bounds(&domain).unwrap();
            assert_eq!(image.min(), &p(1, 1));
            assert_eq!(image.max(), &p(3, 7));
            map.certify_injective_on(&domain).unwrap();
            assert!(map.certify_injective_orientation_on(&domain).unwrap());
            assert_eq!(
                point.rational_image(&map).unwrap().coordinates(),
                Some(&p(1, 7))
            );
        };
        check();
        after_denial(|| {
            let refused = |err| {
                matches!(err,Some(ExactCurveError::Blocked(b))
                if b.reason() == UncertaintyReason::BudgetExhausted && b.operation() == CurveOperation2::Construction)
            };
            assert_eq!(
                [
                    refused(map.bounds(&domain).err()),
                    refused(map.certify_injective_on(&domain).err()),
                    refused(map.certify_injective_orientation_on(&domain).err()),
                    refused(point.rational_image(&map).err())
                ],
                [true; 4]
            )
        });
        check();
    }

    /// A matching injective map locates the positive cubic fiber over x = 1/2.
    /// Refusing its padded numerator during definition export must reach the
    /// location caller before any independent coordinate search.
    #[test]
    fn inverse_search_preserves_definition_refusal() {
        use crate::test_support::{bivariate as p, cube_root_half_point, ratio};
        let topology = decompose_bivariate_curve(
            &p(&[&[0, 0, 0, 1], &[-1]]),
            &BivariateCurveDomain {
                first: [0.into(), 1.into()],
                second: [0.into(), 2.into()],
            },
            Default::default(),
        )
        .unwrap();
        let set = PolynomialCurveSet2::from_topology(topology, Default::default()).unwrap();
        let map = crate::RationalMap2::new(
            [p(&[&[1], &[1]]), p(&[&[0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0]])],
            p(&[&[1]]),
        );
        let image = set.curves()[0].rational_image(&map).unwrap();
        let branch = image.polynomial_branch().unwrap();
        let point = cube_root_half_point().rational_image(&map).unwrap();
        let locate = || branch.nonlinear_point_parameters(&point, &CurveContext::STRICT);
        let result = crate::storage::with_refused_workspace(11, 0, locate);
        assert!(
            matches!(result, Err(ExactCurveError::Blocked(b))
            if b.reason() == UncertaintyReason::StorageUnavailable
                && b.operation() == CurveOperation2::Evaluation),
            "{result:?}"
        );
        let parameters = locate().unwrap();
        assert_eq!(parameters.len(), 1);
        assert_eq!(
            parameters[0].compare(&ratio(1, 2).into()).unwrap(),
            Ordering::Equal
        );
    }

    /// A previously solved parabola must still refuse fresh admission or
    /// mapping after a stop. Replay then carries the vertex to (3, 1).
    #[test]
    fn polynomial_admission_and_rational_image_observe_refusal() {
        use crate::test_support::{after_denial, assert_same_point, point as p};
        let equation = hypersolve::BivariatePolynomial::new(vec![
            vec![0.into(), 1.into()],
            vec![],
            vec![(-1).into()],
        ]);
        let topology = decompose_bivariate_curve(
            &equation,
            &BivariateCurveDomain {
                first: [(-1).into(), 1.into()],
                second: [(-1).into(), 2.into()],
            },
            Default::default(),
        )
        .unwrap();
        let import = || PolynomialCurveSet2::from_topology(topology.clone(), Default::default());
        let set = import().unwrap();
        let branch = &set.curves()[0];
        let map = crate::test_support::decided(crate::RationalMap2::from_affine(
            &[-1, 0, 0, 2, 3, 1].map(Real::from),
        ));
        after_denial(|| {
            let refused = |err| {
                matches!(err,Some(ExactCurveError::Blocked(b))
                if b.reason()==UncertaintyReason::BudgetExhausted)
            };
            assert_eq!(
                [
                    refused(import().err()),
                    refused(branch.rational_image(&map).err())
                ],
                [true; 2]
            )
        });
        let set = import().unwrap();
        let image = set.curves()[0].rational_image(&map).unwrap();
        for (t, expected) in [(-1, p(4, 3)), (0, p(3, 1)), (1, p(2, 3))] {
            let actual = image.point_at(&Real::from(t).into()).unwrap();
            assert_same_point(&actual, &expected.into(), &CurveContext::STRICT);
        }
    }
}

/// Rebuild endpoints in the source polynomial chart after another defining equation has
/// certified their positions.
#[cfg(test)]
mod source_chart_tests {
    use super::*;

    /// For the image x ↦ x + x²/4 of a parabola, replace the boundary witnesses with
    /// their mapped coordinates and check that source replay recovers (−1, 1) and (1,
    /// 1).
    #[test]
    fn source_chart_rebuilds_endpoints_certified_in_another_definition() {
        let p = |rows: Vec<Vec<i32>>| {
            hypersolve::BivariatePolynomial::new(
                rows.into_iter()
                    .map(|r| r.into_iter().map(Real::from).collect())
                    .collect(),
            )
        };
        let topology = hypersolve::bivariate_topology::decompose_bivariate_curve(
            &p(vec![vec![0, 1], vec![0], vec![-1]]),
            &hypersolve::bivariate_topology::BivariateCurveDomain {
                first: [(-1).into(), 1.into()],
                second: [(-1).into(), 2.into()],
            },
            Default::default(),
        )
        .unwrap();
        let set = PolynomialCurveSet2::from_topology(topology, Default::default()).unwrap();
        let image = set.curves()[0]
            .rational_image(&crate::RationalMap2::new(
                [p(vec![vec![0], vec![4], vec![1]]), p(vec![vec![0, 4]])],
                p(vec![vec![4]]),
            ))
            .unwrap();
        let branch = image.polynomial_branch().unwrap();
        let q = |n| (Real::from(n) / Real::from(4)).unwrap();
        let branch = branch.restricted_with_certified_endpoints(
            branch.parameter_range().clone(),
            [
                crate::Point2::new(q(-3), Real::one()).into(),
                crate::Point2::new(q(5), Real::one()).into(),
            ],
        );
        let source = branch.source_branch(&CurveContext::STRICT).unwrap();
        for (t, x) in [(-1, -1), (1, 1)] {
            let point = source
                .point_at(&Real::from(t).into(), &CurveContext::STRICT)
                .unwrap();
            assert_eq!(
                point.same_point(
                    &crate::Point2::from_values(x, 1).into(),
                    &CurveContext::STRICT
                ),
                Classification::Decided(true)
            );
        }
    }
}

/// Reconstruct incident graph roots and exercise refused proof storage.
#[cfg(test)]
#[path = "polynomial_curve_tests.rs"]
mod section_tests;
