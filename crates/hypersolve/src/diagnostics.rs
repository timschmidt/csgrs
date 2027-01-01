//! Route selection, preprocessing evidence and termination of numerical proposals.

use crate::eval::ResidualEvaluation;
use crate::linalg::{LinearAdapterKind, LinearAdapterPrecision, LinearSolveReport};

/// Method selected for a numerical proposal. Selection alone says nothing
/// about how far the attempt progressed. See [`SolveReport::linear_reports`]
/// for the directions computed and [`SolveReport::preprocessing`] for seeds.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ProposalEngineKind {
    /// Solve the dense damped normal equations with fixed diagonal damping.
    DampedLeastSquares,
    /// Try exact affine, quadratic and substitution seeds before damped
    /// least squares. Only this method adds valid drag rows to the proposal.
    /// Replay the original constraints independently to check a candidate.
    SeededDampedLeastSquares,
    /// Follow the steepest descent and Gauss–Newton dogleg within a fixed radius.
    /// The undamped normal solve must succeed even for a clipped step.
    Dogleg,
    /// Apply a dense inverse BFGS approximation to the negative gradient.
    /// Start at the identity and limit the length of each proposed step.
    Bfgs,
}

impl ProposalEngineKind {
    /// Precision of the selected method's numerical directions, even if
    /// the attempt stops before computing one. Exact seeds and independent
    /// candidate replay retain their own evidence.
    pub const fn precision(self) -> LinearAdapterPrecision {
        match self {
            Self::DampedLeastSquares | Self::SeededDampedLeastSquares | Self::Dogleg => {
                LinearAdapterKind::DenseF64NormalEquations.precision()
            }
            Self::Bfgs => LinearAdapterKind::DenseF64BfgsDirection.precision(),
        }
    }
}

/// Exact seed discovery and initial drag checks for a proposal.
/// An assignment supplies a starting value. Replay the complete problem
/// to check whether the assignments satisfy the source constraints.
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
    /// Number of drag requests accepted at the initial point before seeding.
    pub dragged_parameter_weights: usize,
    /// Number of dragged-parameter proposal weights rejected before numerical
    /// iteration.
    pub invalid_dragged_parameter_weights: usize,
    /// Whether initial drag projection avoided cancellation and all three
    /// discovery passes returned counts. Also true if no work was requested.
    /// Individual seed assignments can still be rejected.
    pub completed: bool,
}

impl ProposalPreprocessingReport {
    /// Return zero counts for a method that skips preprocessing.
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
    /// The projected weighted norm, including accepted drag rows, met the tolerance.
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
}

/// Last evaluation and numerical diagnostics available when proposal iteration ended.
#[derive(Clone, Debug)]
pub struct SolveReport {
    /// Numerical stopping condition or failure.
    pub reason: ConvergenceReason,
    /// Index of the stopping iteration, or the configured limit on exhaustion.
    pub iterations: usize,
    /// Configured method, including when projection fails or the initial
    /// point meets the stopping test. Only completed directions appear
    /// in [`Self::linear_reports`]. Convergence still requires independent
    /// candidate replay before it can be used as evidence of feasibility.
    pub proposal_engine: ProposalEngineKind,
    /// Last completed active-constraint replay, in declaration order, without
    /// drag rows. On exhaustion this precedes the last coordinate update.
    /// Empty when no evaluation finished or no constraint was active.
    pub residuals: Vec<ResidualEvaluation>,
    /// One diagnostic per direction successfully computed, including a
    /// direction subsequently rejected during coordinate update.
    pub linear_reports: Vec<LinearSolveReport>,
    /// Initial discovery and assignments for
    /// [`ProposalEngineKind::SeededDampedLeastSquares`]. Other methods
    /// report [`ProposalPreprocessingReport::not_requested`].
    pub preprocessing: ProposalPreprocessingReport,
}
