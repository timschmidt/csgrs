//! Route selection, preprocessing evidence and termination of numerical proposals.

use crate::direct::{DirectSolveError, EqualitySubstitutionValidation};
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

/// A pass that stopped during preprocessing. Discovery inspects the initial
/// problem. Each seeding pass analyzes the problem with earlier assignments
/// installed, so even the same source row can fail in two distinct passes.
#[derive(Clone, Debug, PartialEq)]
pub enum ProposalPreprocessingFailure {
    /// Initial drag projection observed cancellation before discovery began.
    DragCancelled,
    /// Could not count unit-difference equalities.
    SubstitutionDiscovery(
        /// First row whose coefficient sign was unknown.
        DirectSolveError,
    ),
    /// Could not count isolated affine solutions.
    AffineDiscovery(
        /// First failed coefficient decision or division.
        DirectSolveError,
    ),
    /// Could not count quadratic rows and construct their real roots.
    QuadraticDiscovery(
        /// First failed decision or root construction.
        DirectSolveError,
    ),
    /// The affine pass could not produce its batch of assignments.
    AffineSeeding(
        /// First failed decision or division before applying any affine root.
        DirectSolveError,
    ),
    /// The quadratic pass could not produce its batch of root sets.
    QuadraticSeeding(
        /// First failed decision or construction after affine seeding.
        DirectSolveError,
    ),
    /// Could not extract substitution edges for the final pass.
    SubstitutionSeeding(
        /// First unresolved coefficient after the two root passes.
        DirectSolveError,
    ),
    /// Extracted edges could not be assembled into consistent classes.
    SubstitutionValidation(
        /// Graph evidence distinguishing inconsistent offsets from undecided ones.
        EqualitySubstitutionValidation,
    ),
}

/// Exact seed discovery, application and initial drag checks for a proposal.
/// Discovery stops at its first failure. Counts for that pass and subsequent
/// discovery passes stay zero. Unless drag projection cancelled, each seeding
/// pass still runs independently. Its assignment counts can therefore be
/// positive even when the corresponding discovery count is zero.
///
/// Replay the complete problem to check whether a candidate is feasible.
#[derive(Clone, Debug, PartialEq)]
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
    /// Quadratic rows found during discovery, including proved empty root sets.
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
    /// Quadratic rows proved to have no real root during seed application,
    /// even if an earlier pass already assigned the variable.
    pub no_real_root_rows: usize,
    /// Nonempty quadratic rows skipped during seed application. Count once
    /// per row, including fixed or already seeded variables, ambiguous roots
    /// and bounds that excluded every root or could not be decided.
    pub rejected_quadratic_seed_assignments: usize,
    /// Number of drag requests accepted at the initial point before seeding.
    pub dragged_parameter_weights: usize,
    /// Number of dragged-parameter proposal weights rejected before numerical
    /// iteration.
    pub invalid_dragged_parameter_weights: usize,
    /// Failures in execution order. An individual rejected seed or invalid
    /// drag weight contributes only to its own counter.
    pub failures: Vec<ProposalPreprocessingFailure>,
}

impl ProposalPreprocessingReport {
    /// Whether all requested passes finished, also true when none were requested.
    /// This allows empty root sets, skipped seeds and later numerical failure.
    pub fn completed(&self) -> bool {
        self.failures.is_empty()
    }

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
            no_real_root_rows: 0,
            rejected_quadratic_seed_assignments: 0,
            dragged_parameter_weights: 0,
            invalid_dragged_parameter_weights: 0,
            failures: Vec::new(),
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
