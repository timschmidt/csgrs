//! Error types for exact circuit carriers.

use std::fmt::{Display, Formatter};

/// Result alias used by `hypercircuit`.
pub type CircuitResult<T> = Result<T, CircuitError>;

/// Errors surfaced by circuit construction and replay.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum CircuitError {
    /// The active solver scope denied work, including cancellation during route admission.
    WorkDenied(
        /// Receipt describing cancellation or the exhausted resource and its limit.
        hypersolve::work_budget::BudgetExceeded,
    ),
    /// A stable id was empty.
    EmptyIdentifier,
    /// A stamp referenced an unknown net.
    MissingNet,
    /// Manual assembly requires at most one marked reference net.
    MultipleGroundNets,
    /// Repeated voltage or branch unknown, or a voltage unknown sharing the reference name.
    DuplicateUnknown,
    /// Candidate or equation dimensions disagree with the ordered MNA unknowns.
    CandidateLengthMismatch,
    /// A replay residual sign could not be certified.
    UnknownResidual,
    /// A resistance value was certified negative.
    NegativeResistance,
    /// Strict predicates could not establish the sign of an electrothermal resistance.
    IndeterminateResistance,
    /// A requested circuit instance was not present in the circuit.
    MissingInstance,
    /// A requested net was not present in the declarative circuit.
    MissingConnectionNet,
    /// A pin already had a retained net binding.
    DuplicatePinBinding,
    /// A linear MNA system is singular and has no unique solution.
    SingularLinearSystem,
    /// Exact pivot classification could not decide whether a candidate is zero.
    IndeterminateLinearPivot,
    /// Original unqualified elimination failure retained during migration.
    #[deprecated(
        since = "0.3.0",
        note = "use LinearDivision for the original scalar failure"
    )]
    LinearSolveArithmetic,
    /// Dividing a matrix entry or right-hand side by a pivot failed.
    LinearDivision(
        /// Checked scalar rejection from real or rectangular complex elimination.
        hyperreal::Problem,
    ),
}

impl Display for CircuitError {
    /// Describe the failed circuit operation or display the original resource receipt.
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        formatter.write_str(match self {
            Self::WorkDenied(error) => return Display::fmt(error, formatter),
            Self::EmptyIdentifier => "circuit identifier is empty",
            Self::MissingNet => "circuit stamp references a missing net",
            Self::MultipleGroundNets => "multiple circuit nets are marked as ground",
            Self::DuplicateUnknown => "MNA unknown is declared more than once",
            Self::CandidateLengthMismatch => {
                "MNA candidate or equation dimensions disagree with the unknown count"
            }
            Self::UnknownResidual => "replay residual could not be certified",
            Self::IndeterminateResistance => "electrothermal resistance sign is undecided",
            Self::NegativeResistance => "resistance is negative",
            Self::MissingInstance => "circuit instance is missing",
            Self::MissingConnectionNet => "connection net is missing",
            Self::DuplicatePinBinding => "instance pin is already connected",
            Self::SingularLinearSystem => "linear MNA system is singular",
            Self::IndeterminateLinearPivot => "linear MNA pivot is indeterminate",
            Self::LinearDivision(error) => {
                return write!(formatter, "linear MNA division failed: {error}");
            }
            #[expect(
                deprecated,
                reason = "display the legacy failure during its migration release"
            )]
            Self::LinearSolveArithmetic => "linear MNA elimination arithmetic failed",
        })
    }
}

impl std::error::Error for CircuitError {
    /// Expose the original work receipt or scalar division failure.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::WorkDenied(error) => Some(error),
            Self::LinearDivision(error) => Some(error),
            _ => None,
        }
    }
}
