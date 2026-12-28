//! Route selection, preprocessing evidence and termination of numerical proposals.

use crate::eval::ResidualEvaluation;
use crate::linalg::LinearSolveReport;

/// Numerical proposal engine requested for candidate generation.
///
/// Use the selected family to generate trial coordinates. Candidate certification
/// independently checks their exact constraint and domain claims.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ProposalEngineKind {
    /// Current dense damped least-squares implementation.
    DampedLeastSquares,
    /// MINPACK-style Powell hybrid proposal engine.
    ///
    /// The first implementation uses the same dense dogleg trust-region step
    /// as [`Self::Dogleg`], surfaced under the Powell-hybrid name so callers
    /// can audit the requested lossy proposal policy.
    PowellHybrid,
    /// Levenberg-Marquardt proposal route.
    ///
    /// This is implemented by the same dense damped normal-equation step as
    /// [`Self::DampedLeastSquares`], surfaced under the Levenberg-Marquardt
    /// name so callers can audit which lossy proposal policy they requested.
    LevenbergMarquardt,
    /// SolveSpace-style modified Newton least-squares proposal route.
    ///
    /// The first route uses hypersolve's existing symbolic Jacobian,
    /// soluble-alone preprocessing surfaces, fixed-parameter masking, and
    /// damped normal-equation least-squares step under a named report. It is a
    /// compatibility proposal engine, not a convergence or proof certificate.
    ModifiedNewtonLeastSquares,
    /// Trust-region dogleg proposal engine.
    Dogleg,
    /// Quasi-Newton BFGS proposal engine.
    ///
    /// This route retains a dense inverse-Hessian approximation across
    /// iterations. It remains a lossy proposal engine, not an exact Hessian
    /// certificate.
    Bfgs,
    /// Sequential quadratic programming proposal engine.
    ///
    /// The first implementation uses the equality least-squares QP relaxation
    /// already exposed by the dense damped normal-equation adapter.
    Sqp,
}

impl ProposalEngineKind {
    /// Returns whether this engine is implemented in this crate today.
    pub const fn is_implemented(self) -> bool {
        matches!(
            self,
            Self::DampedLeastSquares
                | Self::PowellHybrid
                | Self::LevenbergMarquardt
                | Self::ModifiedNewtonLeastSquares
                | Self::Dogleg
                | Self::Bfgs
                | Self::Sqp
        )
    }
}

/// Precision boundary crossed by a proposal engine.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ProposalEnginePrecision {
    /// The proposal engine crosses a primitive-float boundary.
    LossyF64,
    /// The requested proposal engine is declared but not implemented.
    Unsupported,
}

/// Report describing the proposal engine selected for a solve attempt.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct ProposalEngineReport {
    /// Engine requested by the caller.
    pub requested: ProposalEngineKind,
    /// Engine selected for this attempt. Configuration or evaluation can fail before the first step.
    pub used: Option<ProposalEngineKind>,
    /// Precision boundary for the selected route.
    pub precision: ProposalEnginePrecision,
    /// Whether this proposal route is implemented.
    pub supported: bool,
}

/// Exact preprocessing surfaced before a numerical proposal step.
///
/// SolveSpace-style solvers perform substitution and "soluble alone" passes
/// before Newton iteration. In Hyper these passes are exact proposal
/// diagnostics: they may explain or seed a candidate route, but the exact
/// construction/proof boundary still requires ordinary exact residual replay
/// before any candidate is accepted.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ProposalPreprocessingReport {
    /// Whether the requested proposal route asked for this preprocessing.
    pub requested: bool,
    /// Number of exact equality-substitution candidates found.
    pub equality_substitutions: usize,
    /// Classes admitted as proposal seeds using agreeing anchors, the current
    /// representative or a point in the translated bound intersection.
    pub substitution_seed_classes: usize,
    /// Classes skipped when an anchor, member or bound check failed or was
    /// undecided. This count alone cannot establish infeasibility.
    pub rejected_substitution_seed_classes: usize,
    /// Free member assignments in admitted classes, including earlier affine
    /// or quadratic seeds retained with their original expressions.
    pub substitution_seed_assignments: usize,
    /// Number of active one-variable affine equality rows solved exactly.
    pub affine_soluble_alone_rows: usize,
    /// Number of active univariate quadratic equality rows inspected exactly.
    pub quadratic_soluble_alone_rows: usize,
    /// Number of exact affine soluble-alone assignments applied as initial
    /// proposal seeds.
    pub affine_seed_assignments: usize,
    /// Number of exact affine soluble-alone assignments rejected before
    /// seeding.
    pub rejected_affine_seed_assignments: usize,
    /// Number of branch-safe exact quadratic-root assignments applied as
    /// initial proposal seeds. A quadratic row is branch-safe when it has a
    /// repeated root or exact variable bounds admit exactly one real root.
    pub quadratic_seed_assignments: usize,
    /// Number of quadratic-root candidates rejected before seeding.
    pub rejected_quadratic_seed_assignments: usize,
    /// Number of dragged-parameter proposal weights accepted for the named
    /// modified-Newton route.
    pub dragged_parameter_weights: usize,
    /// Number of dragged-parameter proposal weights rejected before numerical
    /// iteration.
    pub invalid_dragged_parameter_weights: usize,
    /// Whether preprocessing finished without an unsupported branch or a cancelled drag projection.
    pub completed: bool,
}

impl ProposalPreprocessingReport {
    /// Return an empty report for proposal engines that do not request this
    /// SolveSpace-style preprocessing route.
    pub const fn not_requested() -> Self {
        Self {
            requested: false,
            equality_substitutions: 0,
            substitution_seed_classes: 0,
            rejected_substitution_seed_classes: 0,
            substitution_seed_assignments: 0,
            affine_soluble_alone_rows: 0,
            quadratic_soluble_alone_rows: 0,
            affine_seed_assignments: 0,
            rejected_affine_seed_assignments: 0,
            quadratic_seed_assignments: 0,
            rejected_quadratic_seed_assignments: 0,
            dragged_parameter_weights: 0,
            invalid_dragged_parameter_weights: 0,
            completed: true,
        }
    }
}

/// Event that ended a proposal attempt, including numerical stops and typed failures.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum ConvergenceReason {
    /// The norm of the projected weighted residual vector met the residual tolerance.
    Converged,
    /// A computed direction met the step tolerance before the solver applied it.
    StepTooSmall,
    /// The configured iteration count was reached.
    MaxIterations,
    /// The dense system had incompatible dimensions or failed a numerical singularity test.
    LinearSolveFailed,
    /// The linear proposal adapter rejected a NaN or infinite input.
    NonFiniteLinearInput,
    /// Finite linear-adapter inputs produced non-finite arithmetic.
    NonFiniteLinearArithmetic,
    /// A required scalar projection or expression reported cancellation.
    /// Retry from the original state after clearing the signal.
    Cancelled,
    /// Expression replay, a required projection or bound handling failed.
    EvaluationFailed,
    /// The selected engine has no implementation.
    UnsupportedProposalEngine,
}

/// Last evaluation and numerical diagnostics available when proposal iteration ended.
#[derive(Clone, Debug)]
pub struct SolveReport {
    /// Numerical stopping condition or failure.
    pub reason: ConvergenceReason,
    /// Index of the stopping iteration, or the configured limit on exhaustion.
    pub iterations: usize,
    /// Proposal engine selected for candidate generation.
    ///
    /// This makes the construction/proof boundary explicit. The current dense
    /// step supports the default damped least-squares route, named
    /// Levenberg-Marquardt and modified-Newton least-squares routes, dense
    /// Powell-hybrid/dogleg routes, BFGS, and an equality-SQP relaxation.
    /// Accepted coordinates still require exact candidate certification; see
    /// the exact-geometric-computation model.
    pub proposal_engine: ProposalEngineReport,
    /// Last completed active-constraint replay, in declaration order. Drag rows are proposal-only.
    pub residuals: Vec<ResidualEvaluation>,
    /// One diagnostic per direction successfully computed, including a
    /// direction subsequently rejected during coordinate update.
    pub linear_reports: Vec<LinearSolveReport>,
    /// Exact proposal preprocessing found before lossy iteration.
    ///
    /// This is currently populated for
    /// [`ProposalEngineKind::ModifiedNewtonLeastSquares`] to expose
    /// SolveSpace-like equality substitution and soluble-alone discovery
    /// without letting those proposal facts bypass exact replay.
    pub preprocessing: ProposalPreprocessingReport,
}
