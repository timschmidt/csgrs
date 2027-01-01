//! Exact retained rest-material graph for rectangular CAM stock.
//!
//! Rest machining is a material-domain question, but `hyperpath` should not
//! hide that question inside tolerance-driven booleans. This module retains
//! exact stock/cutter records, emits the exact
//! stage schedule, and replays area-conservation predicates before a later
//! `hypermesh` or process planner accepts material removal. The separation is
//! also consistent with contour-parallel pocketing discussions such as Held,
//! "On the Computational Geometry of Pocket Machining" (1991): offset/link
//! candidates and rest-material state are distinct algorithmic objects.

use hypersolve::{
    CandidateCertificationReport, Constraint, Expr, Problem, certify_candidate,
    context_from_problem,
};

use crate::cam::{
    RectangularPocket, RectangularRegionDifference, RegionBooleanError, subtract_rectangular_region,
};
use crate::solve::RectangularRegion;
use hyperlimit::PredicatePolicy;
use hyperreal::Real;

/// One exact subtraction of one active stock piece by one rectangular cutter.
///
/// This is a retained source record, not a merged polygon. `removed` is the
/// positive-area intersection that was actually consumed from `subject`;
/// touching or disjoint cuts leave it `None` and keep the subject in
/// `remainder`.
#[derive(Clone, Debug, PartialEq)]
pub struct RectangularRestCutRecord {
    /// Zero-based active-piece index at the start of the stage.
    pub subject_index: usize,
    /// Exact subtraction report for that active piece and cutter.
    pub difference: RectangularRegionDifference,
    /// Positive-area material removed from this subject by the cutter.
    pub removed: Option<RectangularPocket>,
}

/// One retained rest-material update caused by a single rectangular cutter.
///
/// The stage keeps both the before/after active stock sets and per-subject
/// subtraction records. Its `area_certification` replays the exact invariant
/// `area(before) = area(removed) + area(after)` with constant exact
/// `hypersolve` rows. The records and the receipt stay together even
/// when a stage is cloned.
///
/// ```compile_fail,E0616
/// use hyperpath::RectangularRestMaterialStage;
/// fn discard_cuts(stage: &mut RectangularRestMaterialStage) {
///     stage.cuts.clear();
/// }
/// ```
#[derive(Clone, Debug, PartialEq)]
pub struct RectangularRestMaterialStage {
    /// Zero-based cutter index in the input sequence.
    cutter_index: usize,
    /// Exact cutter applied at this stage.
    cutter: RectangularPocket,
    /// Active rest-material pieces before the cutter is applied.
    before: Vec<RectangularPocket>,
    /// One retained subtraction record per `before` piece.
    cuts: Vec<RectangularRestCutRecord>,
    /// Active rest-material pieces after the cutter is applied.
    after: Vec<RectangularPocket>,
    /// Exact area-conservation certification for this stage.
    area_certification: CandidateCertificationReport,
}

impl RectangularRestMaterialStage {
    /// Position of the cutter in the original input order, starting at zero.
    pub const fn cutter_index(&self) -> usize {
        self.cutter_index
    }

    /// Closed cutter applied to every active piece in this stage.
    pub const fn cutter(&self) -> &RectangularPocket {
        &self.cutter
    }

    /// Active pieces in subject-index order before this cut.
    pub const fn before(&self) -> &[RectangularPocket] {
        self.before.as_slice()
    }

    /// One subtraction per input piece, including disjoint and touching pairs.
    pub const fn cuts(&self) -> &[RectangularRestCutRecord] {
        self.cuts.as_slice()
    }

    /// Positive-area remainders passed to the next stage, in construction order.
    pub const fn after(&self) -> &[RectangularPocket] {
        self.after.as_slice()
    }

    /// Solver receipt for the equality of incoming area to removed plus outgoing area.
    pub const fn area_certification(&self) -> &CandidateCertificationReport {
        &self.area_certification
    }
}

/// Retained exact rest-material graph for rectangular stock and cutters.
///
/// Inspect the positive-area cover with [`Self::remaining`]. The graph
/// has no mutable access to its inputs, stages or receipts. Apply a new
/// cutter sequence with [`rectangular_rest_material_graph`] to obtain
/// a new cover and corresponding proofs.
///
/// ```compile_fail,E0616
/// use hyperpath::RectangularRestMaterialGraph;
/// fn discard_cover(graph: &mut RectangularRestMaterialGraph) {
///     graph.remaining.clear();
/// }
/// ```
///
/// ```compile_fail,E0616
/// use hyperpath::RectangularRestMaterialGraph;
/// fn discard_cuts(graph: &mut RectangularRestMaterialGraph) {
///     graph.stages[0].cuts.clear();
/// }
/// ```
#[derive(Clone, Debug, PartialEq)]
pub struct RectangularRestMaterialGraph {
    /// Original exact stock rectangle.
    stock: RectangularPocket,
    /// Exact cutter rectangles in application order.
    cutters: Vec<RectangularPocket>,
    /// Per-cutter retained material updates.
    stages: Vec<RectangularRestMaterialStage>,
    /// Final positive-area rest-material cover.
    remaining: Vec<RectangularPocket>,
    /// Exact total area-conservation certification over the whole graph.
    total_area_certification: CandidateCertificationReport,
}

impl RectangularRestMaterialGraph {
    /// Source stock, even when its regularized material cover was empty.
    pub const fn stock(&self) -> &RectangularPocket {
        &self.stock
    }

    /// Original cutters in application order, including repeated cutters.
    pub const fn cutters(&self) -> &[RectangularPocket] {
        self.cutters.as_slice()
    }

    /// One certified stage per cutter, including cuts after complete removal.
    pub const fn stages(&self) -> &[RectangularRestMaterialStage] {
        self.stages.as_slice()
    }

    /// Final cover of closed rectangles with disjoint interiors.
    pub const fn remaining(&self) -> &[RectangularPocket] {
        self.remaining.as_slice()
    }

    /// Solver receipt for stock area minus all removals and final material.
    pub const fn total_area_certification(&self) -> &CandidateCertificationReport {
        &self.total_area_certification
    }

    /// Inspect every stored area receipt without rerunning the solver.
    /// The equalities alone cannot establish that the right set was removed.
    pub fn all_area_certified(&self) -> bool {
        self.total_area_certification.all_satisfied()
            && self
                .stages
                .iter()
                .all(|stage| stage.area_certification.all_satisfied())
    }

    /// Return the exact total area removed by all positive-area cut records.
    pub fn removed_area(&self) -> Real {
        self.stages
            .iter()
            .flat_map(|stage| stage.cuts.iter())
            .filter_map(|cut| cut.removed.as_ref())
            .fold(Real::zero(), |sum, region| sum + area(region))
    }

    /// Return the exact area of the final rest-material cover.
    pub fn remaining_area(&self) -> Real {
        self.remaining
            .iter()
            .fold(Real::zero(), |sum, region| sum + area(region))
    }
}

/// Errors while constructing retained rectangular rest-material graphs.
#[derive(Clone, Debug, PartialEq)]
pub enum RectangularRestMaterialError {
    /// At least one cutter must be supplied so a rest-material schedule exists.
    EmptyCutterSet,
    /// The stock area classification or a rectangular subtraction failed.
    RegionBoolean(
        /// Rectangle order or region-construction failure for the active material.
        RegionBooleanError,
    ),
    /// Inspect the retained row to distinguish a proved imbalance,
    /// an undecided sign and a failure to evaluate the residual.
    AreaCertificationFailed {
        /// Zero-based input cutter index, or `None` for the final stock balance.
        cutter_index: Option<usize>,
        /// Original solver evidence for the first balance that did not certify.
        report: CandidateCertificationReport,
    },
}

impl std::fmt::Display for RectangularRestMaterialError {
    /// Identify the failing balance without treating an undecided sign as a violation.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::EmptyCutterSet => f.write_str("rest machining requires a cutter"),
            Self::RegionBoolean(error) => error.fmt(f),
            Self::AreaCertificationFailed {
                cutter_index,
                report,
            } => {
                match cutter_index {
                    Some(index) => write!(f, "area balance for cutter {index}")?,
                    None => f.write_str("total stock area balance")?,
                }
                if report.has_certified_violation() {
                    f.write_str(" was violated")
                } else if report.has_only_uncertainty() {
                    f.write_str(" was undecided")
                } else {
                    f.write_str(" could not be certified")
                }
            }
        }
    }
}

impl std::error::Error for RectangularRestMaterialError {
    /// Forward the rectangle error or the solver's evaluation error when present.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::EmptyCutterSet => None,
            Self::RegionBoolean(error) => Some(error),
            Self::AreaCertificationFailed { report, .. } => match &report.rows.first()?.status {
                hypersolve::CertifiedCandidateStatus::ReplayFailure { error } => Some(error),
                _ => None,
            },
        }
    }
}

/// Create an exact retained rest-material graph for rectangular stock.
///
/// Supply a finite, nonempty sequence of cutters in application order.
/// Each stage subtracts one cutter from every active rectangle and passes
/// the positive-area remainders to the next stage. Zero-area stock starts
/// with an empty cover. Even an empty cover produces a stage for each
/// remaining cutter.
///
/// The graph retains both covers and one cut record per incoming piece at
/// every stage. Storage therefore grows with the sum of the cover sizes.
/// Area replay checks one equality per stage and one for the whole graph.
/// These receipts establish area balance only. Cutter engagement and path
/// linking require separate checks.
///
/// # Errors
///
/// Returns [`RectangularRestMaterialError`] for an empty cutter sequence,
/// a failed rectangle decision or an uncertified area balance. No partial
/// graph is returned on error.
pub fn rectangular_rest_material_graph(
    stock: RectangularPocket,
    cutters: impl IntoIterator<Item = RectangularPocket>,
    policy: PredicatePolicy,
) -> Result<RectangularRestMaterialGraph, RectangularRestMaterialError> {
    let cutters: Vec<_> = cutters.into_iter().collect();
    if cutters.is_empty() {
        return Err(RectangularRestMaterialError::EmptyCutterSet);
    }

    let mut stages = Vec::with_capacity(cutters.len());
    let mut active = Vec::new();
    if stock
        .has_positive_area(policy.certified_only())
        .map_err(RectangularRestMaterialError::RegionBoolean)?
    {
        active.push(stock.clone());
    }
    for (cutter_index, cutter) in cutters.iter().cloned().enumerate() {
        let before = active.clone();
        let mut cuts = Vec::with_capacity(before.len());
        let mut after = Vec::new();
        for (subject_index, subject) in before.iter().cloned().enumerate() {
            let difference = subtract_rectangular_region(subject, cutter.clone(), policy)
                .map_err(RectangularRestMaterialError::RegionBoolean)?;
            let removed = difference.intersection.clone().filter(|_| {
                difference.relation == crate::cam::RectangularRegionRelation::AreaOverlap
            });
            after.extend(difference.remainder.iter().cloned());
            cuts.push(RectangularRestCutRecord {
                subject_index,
                difference,
                removed,
            });
        }
        let area_certification = certify_area_balance(
            format!("rectangular rest stage {cutter_index} area"),
            before.iter(),
            cuts.iter().filter_map(|cut| cut.removed.as_ref()),
            after.iter(),
        );
        if !area_certification.all_satisfied() {
            return Err(RectangularRestMaterialError::AreaCertificationFailed {
                cutter_index: Some(cutter_index),
                report: area_certification,
            });
        }
        stages.push(RectangularRestMaterialStage {
            cutter_index,
            cutter,
            before,
            cuts,
            after: after.clone(),
            area_certification,
        });
        active = after;
    }

    let total_area_certification = certify_area_balance(
        "rectangular rest total area",
        std::iter::once(&stock),
        stages
            .iter()
            .flat_map(|stage| stage.cuts.iter())
            .filter_map(|cut| cut.removed.as_ref()),
        active.iter(),
    );
    if !total_area_certification.all_satisfied() {
        return Err(RectangularRestMaterialError::AreaCertificationFailed {
            cutter_index: None,
            report: total_area_certification,
        });
    }

    Ok(RectangularRestMaterialGraph {
        stock,
        cutters,
        stages,
        remaining: active,
        total_area_certification,
    })
}

/// Certify one constant residual for the before area minus removed and remaining area.
fn certify_area_balance<'a>(
    name: impl Into<String>,
    before: impl IntoIterator<Item = &'a RectangularPocket>,
    removed: impl IntoIterator<Item = &'a RectangularPocket>,
    after: impl IntoIterator<Item = &'a RectangularPocket>,
) -> CandidateCertificationReport {
    let mut residual = sum_area_expr(before);
    residual = residual - sum_area_expr(removed);
    residual = residual - sum_area_expr(after);
    let mut problem = Problem::default();
    problem.add_constraint(Constraint::equality(name, residual));
    let analysis = problem.analyze();
    let context = context_from_problem(&problem);
    let report = certify_candidate(&analysis, &context);
    // Each subtraction has a whole cover sum on its right. Release those
    // sums separately before releasing the incoming cover on the left.
    for row in problem.constraints {
        let mut residual = row.residual;
        while let Expr::Sub(left, right) = residual {
            release_area_sum(*right);
            residual = *left;
        }
        release_area_sum(residual);
    }
    report
}

/// Dismantle the left-associated additions built by [`sum_area_expr`].
/// Each right operand is one fixed-depth rectangle product. Dropping the
/// left operands iteratively keeps stack use independent of the piece count.
fn release_area_sum(mut sum: Expr) {
    while let Expr::Add(left, _) = sum {
        sum = *left;
    }
}

/// Accumulate solver area expressions, using an exact zero for an empty cover.
fn sum_area_expr<'a>(regions: impl IntoIterator<Item = &'a RectangularPocket>) -> Expr {
    regions
        .into_iter()
        .map(to_solver_region)
        .fold(Expr::real(Real::zero()), |sum, region| {
            sum + region.area_expr()
        })
}

/// Retain both corners in the rectangle used by the constant solver constraint.
fn to_solver_region(region: &RectangularPocket) -> RectangularRegion {
    RectangularRegion::new(region.min().clone(), region.max().clone())
}

/// Multiply the two exact side lengths of this closed rectangle.
fn area(region: &RectangularPocket) -> Real {
    region.width() * region.height()
}
