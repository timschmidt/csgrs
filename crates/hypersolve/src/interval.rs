//! Interval-box certification for solver candidates.
//!
//! Residual enclosures describe values on a box. Individual scalar
//! root proofs can select different points. Only a successful square
//! system proof establishes a common unique root here. Its columns must
//! name distinct symbols even when two candidate values coincide.
//!
//! Box and system tables use checked reservations. A reservation failure
//! says nothing about the solution set. The work scope polls for denial
//! between stages and does not bound allocations inside scalar operations.
//!
//! This module is the first variable-box proof stage for `hypersolve`. For an
//! affine residual `c + a*x + b*y`, a box around the candidate maps to an exact
//! residual ball with radius `|a|*rx + |b|*ry`. For quadratic row forms,
//! the same proof stage uses exact Taylor enclosures: univariate
//! `|(2*a*x0 + b)|*r + |a|*r^2`, and multivariate
//! `sum_i |grad_i(x0)|*r_i + sum_ij |q_ij|*r_i*r_j`. The final sign proof is
//! delegated to `hyperlimit`'s certified ball filter, keeping this layer inside the exact
//! proof-producing filter model rather than turning solver tolerances into
//! topology. The interval-box shape follows Moore's interval-analysis
//! tradition and the Taylor-model/Krawczyk validation lineage, while the
//! exact/candidate separation follows the exact-geometric-computation model.

use crate::bivariate_arithmetic::zero_power_row;
use crate::integer_interpolation::{collect_row, reserved_row};
use crate::root_isolation::copy_row;
use std::cmp::Ordering;
use std::collections::{HashMap, TryReserveError};

use crate::work_budget::{BudgetExceeded, check_work};
use hyperlimit::{PredicateOutcome, PredicatePolicy, PredicateRefinement, compare_reals};
use hyperreal::{Rational, Real, RealSign};

use crate::analysis::ProblemAnalysis;
use crate::certification::{CandidateResidualBall, replay_interval_balls};
use crate::classification::certified_ordering;
use crate::eval::EvaluationContext;
use crate::polynomial::QuadraticResidual;
use crate::symbolic::SymbolId;

/// Exact product hull for two ordered rational intervals.
///
/// Sign partitioning needs only the extremal two products except when both
/// intervals straddle zero. Keeping this crate-private kernel shared avoids
/// constructing and sorting four exact products in root and value enclosures.
#[inline]
pub(crate) fn rational_interval_product(
    left_lower: &Rational,
    left_upper: &Rational,
    right_lower: &Rational,
    right_upper: &Rational,
) -> (Rational, Rational) {
    if !left_lower.is_negative() {
        if !right_lower.is_negative() {
            return (left_lower * right_lower, left_upper * right_upper);
        }
        if !right_upper.is_positive() {
            return (left_upper * right_lower, left_lower * right_upper);
        }
        return (left_upper * right_lower, left_upper * right_upper);
    }
    if !left_upper.is_positive() {
        if !right_lower.is_negative() {
            return (left_lower * right_upper, left_upper * right_lower);
        }
        if !right_upper.is_positive() {
            return (left_upper * right_upper, left_lower * right_lower);
        }
        return (left_lower * right_upper, left_lower * right_lower);
    }
    if !right_lower.is_negative() {
        return (left_lower * right_upper, left_upper * right_upper);
    }
    if !right_upper.is_positive() {
        return (left_upper * right_lower, left_lower * right_lower);
    }
    let first_lower = left_lower * right_upper;
    let second_lower = left_upper * right_lower;
    let first_upper = left_lower * right_lower;
    let second_upper = left_upper * right_upper;
    let lower = if first_lower <= second_lower {
        first_lower
    } else {
        second_lower
    };
    let upper = if first_upper >= second_upper {
        first_upper
    } else {
        second_upper
    };
    (lower, upper)
}

/// Request a symmetric closed interval about the candidate binding.
/// Every supplied radius needs a nonnegative sign proof, including unused
/// symbols and earlier requests for the same symbol. The last request wins.
/// Square proofs require all coordinates. Row enclosures fix omitted
/// coordinates at the center.
#[derive(Clone, Debug, PartialEq)]
pub struct VariableBall {
    /// Solver symbol.
    pub symbol: SymbolId,
    /// Exact radius to validate.
    pub radius: Real,
}

/// Retained polynomial package used for interval-box certification.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum IntervalBoxCertificationPackage {
    /// Use retained affine residual enclosures only.
    Affine,
    /// Combine affine bounds with retained univariate quadratic Taylor enclosures.
    UnivariateQuadratic,
    /// Combine affine bounds with retained multivariate quadratic Taylor enclosures.
    MultivariateQuadratic,
}

/// Verdict for the whole variable box or the reason no replay was published.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum IntervalBoxCertificationStatus {
    /// Every active row holds throughout the box. Requires at least one active row.
    Certified,
    /// At least one active row is violated throughout the box.
    Violation,
    /// Replay completed without proving either verdict. This includes
    /// empty active sets and point evidence on varying coordinates.
    Unknown,
    /// Validation, enclosure construction or work admission failed.
    Failed(
        /// Original failure from the selected package or work scope.
        IntervalBoxError,
    ),
}

/// Immutable record of the requested box and its proof attempt.
///
/// A replay may contain center-only evidence. Use [`Self::status`] for the
/// whole-box verdict. Retain the original problem and candidate separately
/// to repeat the computation.
///
/// ```compile_fail,E0616
/// fn change_box(mut report: hypersolve::IntervalBoxCertificationReport) {
///     report.variable_balls.clear();
/// }
/// ```
#[derive(Clone, Debug, PartialEq)]
pub struct IntervalBoxCertificationReport {
    /// Selected enclosure rules.
    package: IntervalBoxCertificationPackage,
    /// Input order and duplicate entries are preserved even after failure.
    variable_balls: Vec<VariableBall>,
    /// Completed replay, absent exactly when the attempt failed.
    certification: Option<crate::CandidateCertificationReport>,
    /// Whole-box conclusion or typed failure for this replay.
    status: IntervalBoxCertificationStatus,
}

impl IntervalBoxCertificationReport {
    /// Enclosure rules selected by the caller.
    pub fn package(&self) -> IntervalBoxCertificationPackage {
        self.package
    }

    /// Borrow the original radius requests before coalescing repeated symbols.
    pub fn variable_balls(&self) -> &[VariableBall] {
        &self.variable_balls
    }

    /// Borrow the active-row evidence, including any point-only or uncertain rows.
    /// A failed attempt returns no partial replay.
    pub fn certification(&self) -> Option<&crate::CandidateCertificationReport> {
        self.certification.as_ref()
    }

    /// Read the whole-box verdict without extrapolating a point result.
    pub fn status(&self) -> IntervalBoxCertificationStatus {
        self.status
    }
}

/// Input, storage or work failure during interval replay or Krawczyk certification.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum IntervalBoxError {
    /// A box table, diagnostic label or center evaluation could not obtain storage.
    /// Retry with sufficient space. Scalar arithmetic can still allocate independently.
    StorageUnavailable {
        /// Source index (including inactive rows) for a failed Krawczyk
        /// center evaluation. Shared box and replay storage has no such index.
        constraint_index: Option<usize>,
    },
    /// The active scope cancelled or denied work before publication.
    WorkDenied(
        /// First denial recorded by the work scope.
        BudgetExceeded,
    ),
    /// One supplied radius was proved strictly negative.
    NegativeVariableRadius {
        /// Symbol associated with the rejected radius.
        symbol: SymbolId,
    },
    /// The radius sign remains open. Its mathematical validity is unknown.
    UnknownVariableRadiusSign {
        /// Symbol whose radius requires a sign proof.
        symbol: SymbolId,
        /// Request and stage from the comparison with zero.
        reason: PredicateRefinement,
    },
    /// A square Krawczyk proof needs a radius for every problem variable.
    /// Ordinary interval replay treats omitted radii as zero.
    MissingVariableRadius {
        /// First solved coordinate with no radius in problem order.
        symbol: SymbolId,
    },
    /// An evaluation or proof needed a missing center coordinate.
    UnboundCandidateSymbol {
        /// Symbol required by the row or system.
        symbol: SymbolId,
    },
}

impl std::fmt::Display for IntervalBoxError {
    /// Identify the input, storage failure or work scope that stopped the attempt.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::StorageUnavailable {
                constraint_index: None,
            } => f.write_str("storage unavailable for interval box replay"),
            Self::StorageUnavailable {
                constraint_index: Some(constraint_index),
            } => {
                write!(
                    f,
                    "storage unavailable while evaluating constraint {constraint_index}"
                )
            }
            Self::WorkDenied(receipt) => receipt.fmt(f),
            Self::MissingVariableRadius { symbol } => {
                write!(f, "missing variable radius for symbol {symbol:?}")
            }
            Self::NegativeVariableRadius { symbol } => {
                write!(f, "negative variable radius for symbol {symbol:?}")
            }
            Self::UnknownVariableRadiusSign { symbol, reason } => write!(
                f,
                "unknown variable radius sign for symbol {symbol:?} ({reason})"
            ),
            Self::UnboundCandidateSymbol { symbol } => {
                write!(f, "unbound candidate symbol {symbol:?}")
            }
        }
    }
}

impl std::error::Error for IntervalBoxError {
    /// Preserve the scope receipt or predicate diagnostic for error-chain consumers.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::WorkDenied(receipt) => Some(receipt),
            Self::UnknownVariableRadiusSign { reason, .. } => Some(reason),
            _ => None,
        }
    }
}

/// Why a square affine or multivariate quadratic box proof stopped.
///
/// Columns follow problem variable order. Elimination uses the first certified
/// nonzero candidate in each column. Even a singular center Jacobian leaves
/// existence and uniqueness of a nonlinear root open.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum KrawczykSystemError {
    /// Two problem columns would treat one binding as independent coordinates.
    DuplicateSymbol {
        /// Reused binding in the first collision in problem order.
        symbol: SymbolId,
        /// Zero-based position of the original variable.
        first_column: usize,
        /// Zero-based position of its first repetition.
        repeated_column: usize,
    },
    /// Column indexing, system assembly, elimination or result storage failed.
    /// No partial matrix or proof is published. Scalar internals may still allocate.
    StorageUnavailable,
    /// Every remaining entry of the reduced column was certified zero.
    Singular {
        /// Zero-based column at which the center matrix proved singular.
        pivot: usize,
    },
    /// No pivot was proved nonzero and at least one sign remains open.
    UndecidedPivot {
        /// Zero-based column that could not be reduced.
        pivot: usize,
        /// First unresolved row in working order after earlier swaps.
        row: usize,
        /// Request and stage from that row's certified comparison with zero.
        reason: PredicateRefinement,
    },
    /// Normalization failed after the pivot was proved nonzero.
    DivisionFailed {
        /// Zero-based column being normalized.
        pivot: usize,
        /// Scalar failure from division or the proof-backed reciprocal.
        source: hyperreal::Problem,
    },
    /// The active scope denied work. The report contains no proof payloads.
    WorkDenied(
        /// Original cancellation or exhaustion receipt.
        BudgetExceeded,
    ),
}

/// Status for an affine interval-Newton/Krawczyk box certificate.
///
/// For a square system of active affine equalities, the Jacobian is constant.
/// Certified elimination gives the exact Newton displacement. Success requires
/// that displacement to fit every closed variable ball.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum AffineKrawczykStatus {
    /// The exact affine Newton/Krawczyk image lies inside every variable ball.
    CertifiedUniqueRoot,
    /// The active system is not square in all problem variables.
    ShapeMismatch {
        /// Number of variables in the source problem.
        variables: usize,
        /// Number of active equality rows considered.
        equality_rows: usize,
    },
    /// An active row was not an equality row.
    NonEqualityRow {
        /// Source constraint index.
        constraint_index: usize,
    },
    /// An active equality row did not have an affine form.
    NonAffineRow {
        /// Source constraint index.
        constraint_index: usize,
    },
    /// A center or radius was missing, radius validation failed or box storage was unavailable.
    BoxError(
        /// Original box diagnostic. Work denial uses the system error.
        IntervalBoxError,
    ),
    /// Duplicate symbols, storage failure, work denial or a failed matrix reduction stopped the proof.
    SystemError(
        /// Failure retained from the square-system proof.
        KrawczykSystemError,
    ),
    /// The exact displacement was proved strictly larger in magnitude than the supplied radius.
    RootOutsideBox {
        /// Symbol whose Newton/Krawczyk displacement exceeded its radius.
        symbol: SymbolId,
    },
    /// The exact comparison between displacement and radius was undecided.
    UndecidedContainment {
        /// Symbol whose containment comparison was undecided.
        symbol: SymbolId,
        /// Request and stage from comparing the absolute displacement with the radius.
        reason: PredicateRefinement,
    },
}

/// Exact displacement for one variable in an affine Krawczyk certificate.
#[derive(Clone, Debug, PartialEq)]
pub struct AffineKrawczykVariableStep {
    /// Solver symbol.
    pub symbol: SymbolId,
    /// Candidate center supplied by the caller.
    pub candidate: Real,
    /// Exact Newton/Krawczyk displacement from the candidate center.
    pub step: Real,
    /// Exact root coordinate `candidate + step`.
    pub certified_root: Real,
    /// Exact variable-ball radius used for containment.
    pub radius: Real,
}

/// Immutable result of an affine interval-Newton proof attempt.
///
/// A failed containment check can leave a prefix of exact root coordinates.
/// Use [`Self::status`] to determine whether the entire root fits. Keep the
/// source problem and bindings separately to repeat the computation.
///
/// ```compile_fail,E0616
/// fn discard_steps(mut proof: hypersolve::AffineKrawczykReport) {
///     proof.steps.clear();
/// }
/// ```
#[derive(Clone, Debug, PartialEq)]
pub struct AffineKrawczykReport {
    /// System verdict or the first failure encountered.
    status: AffineKrawczykStatus,
    /// Source column count including fixed variables.
    variable_count: usize,
    /// Number of accepted active equalities at the end of assembly or on early exit.
    equality_rows: usize,
    /// Contained coordinates in problem order.
    steps: Vec<AffineKrawczykVariableStep>,
}

impl AffineKrawczykReport {
    /// Return the verdict for the whole system, including any failure diagnostic.
    pub fn status(&self) -> AffineKrawczykStatus {
        self.status
    }

    /// Whether the active equalities have a certified unique root in the
    /// requested box. The empty system in zero dimensions has one solution,
    /// the empty tuple. Solver update limits are outside this claim.
    pub fn certified_unique_root(&self) -> bool {
        self.status == AffineKrawczykStatus::CertifiedUniqueRoot
    }

    /// Count all problem variables, including fixed and unused columns.
    pub fn variable_count(&self) -> usize {
        self.variable_count
    }

    /// Count the active equalities assembled before stopping. This count
    /// excludes a rejected row and can be zero if validation stopped early.
    pub fn assembled_row_count(&self) -> usize {
        self.equality_rows
    }

    /// Borrow the exact displacements and root coordinates that passed
    /// containment. The first failing coordinate is excluded. A system
    /// error, including work denial, leaves this slice empty.
    pub fn steps(&self) -> &[AffineKrawczykVariableStep] {
        &self.steps
    }

    /// Preserve the scope's first denial and the assembly progress, discarding partial proofs.
    fn denied(receipt: BudgetExceeded, variable_count: usize, equality_rows: usize) -> Self {
        Self {
            status: AffineKrawczykStatus::SystemError(KrawczykSystemError::WorkDenied(receipt)),
            variable_count,
            equality_rows,
            steps: Vec::new(),
        }
    }
}

/// Status for a one-variable quadratic Krawczyk certificate.
///
/// For a retained quadratic in one variable, each active row is considered on
/// its own closed ball. Certification requires image containment and a strict
/// derivative contraction. Separate certified rows may have different roots.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum QuadraticKrawczykStatus {
    /// The Krawczyk image is contained in the supplied variable ball and the
    /// derivative interval is contractive, certifying a unique root in the box.
    CertifiedUniqueRoot,
    /// The active row is not an equality row.
    NonEqualityRow {
        /// Source constraint index.
        constraint_index: usize,
    },
    /// The active equality row does not have a univariate quadratic form.
    NonQuadraticRow {
        /// Source constraint index.
        constraint_index: usize,
    },
    /// The candidate context did not bind the row's symbol.
    UnboundCandidateSymbol {
        /// Missing symbol.
        symbol: SymbolId,
    },
    /// No radius was supplied for the row's symbol.
    MissingVariableRadius {
        /// Missing symbol.
        symbol: SymbolId,
    },
    /// The center derivative was proved zero. This rules out the Newton
    /// step at that center and leaves root existence open.
    ZeroDerivative,
    /// Structural division failed and the signed derivative comparison
    /// could not establish whether the center is regular.
    UndecidedDerivative(
        /// Capability request and stage from the certified comparison with zero.
        PredicateRefinement,
    ),
    /// The derivative was proved nonzero but its reciprocal failed.
    ReciprocalFailed(
        /// Scalar failure from the proof-backed inverse.
        hyperreal::Problem,
    ),
    /// The computed image bound exceeds the supplied radius. The fixed-point
    /// image itself may still fit inside the box.
    ImageBoundExceedsRadius,
    /// The derivative variation bound is at least the center derivative magnitude.
    ContractionBoundAtLeastOne,
    /// Neither bound proved failure and at least one comparison remains open.
    UndecidedBounds {
        /// Missing evidence for image containment, absent when containment was proved.
        containment: Option<PredicateRefinement>,
        /// Missing evidence for strict contraction, absent when contraction was proved.
        contraction: Option<PredicateRefinement>,
    },
}

/// Exact payload for a one-variable quadratic Krawczyk row.
#[derive(Clone, Debug, PartialEq)]
pub struct QuadraticKrawczykRow {
    /// Source constraint index.
    pub constraint_index: usize,
    /// Retained quadratic symbol, absent for a non-equality or unsupported expression.
    pub symbol: Option<SymbolId>,
    /// Supplied center for the retained symbol, when bound.
    pub candidate: Option<Real>,
    /// Validated radius for the retained symbol, when supplied.
    pub radius: Option<Real>,
    /// Exact residual at the center, computed once both center and radius are available.
    pub residual: Option<Real>,
    /// Signed derivative at the center, computed alongside the residual.
    pub derivative: Option<Real>,
    /// Exact Newton displacement `-f(x0)/f'(x0)`.
    pub step: Option<Real>,
    /// Bound from the derivative interval, evaluated exactly as
    /// `|2*a/f'(x0)| * radius^2`.
    pub remainder_radius: Option<Real>,
    /// Exact derivative contraction numerator `|2*a|*radius`.
    pub contraction_numerator: Option<Real>,
    /// Exact derivative contraction denominator `|f'(x0)|`.
    pub contraction_denominator: Option<Real>,
    /// Proof status.
    pub status: QuadraticKrawczykStatus,
}

/// Report for one-variable quadratic Krawczyk proof attempts.
#[derive(Clone, Debug, PartialEq)]
pub struct QuadraticKrawczykReport {
    /// Attempts for all active constraints in source order, including inapplicable rows.
    rows: Vec<QuadraticKrawczykRow>,
}

impl QuadraticKrawczykReport {
    /// Borrow the complete row list. Use its length for the number examined.
    /// The report keeps ownership so a caller cannot discard failed rows.
    ///
    /// ```compile_fail,E0616
    /// fn remove_rows(mut report: hypersolve::QuadraticKrawczykReport) {
    ///     report.rows.clear();
    /// }
    /// ```
    pub fn rows(&self) -> &[QuadraticKrawczykRow] {
        &self.rows
    }

    /// Count rows with a certified unique root in one pass over the examined rows.
    pub fn certified_rows(&self) -> usize {
        self.rows
            .iter()
            .filter(|row| row.status == QuadraticKrawczykStatus::CertifiedUniqueRoot)
            .count()
    }

    /// Require a nonempty list and a proof for each examined row.
    /// Different rows may certify different roots of the same variable.
    pub fn all_examined_rows_certified(&self) -> bool {
        !self.rows.is_empty()
            && self
                .rows
                .iter()
                .all(|row| row.status == QuadraticKrawczykStatus::CertifiedUniqueRoot)
    }
}

/// Status for a square multivariate quadratic Krawczyk certificate.
///
/// For a square system of retained affine and quadratic rows, use the inverse center
/// Jacobian `C` to bound the fixed-point map `x - C*f(x)` on the closed box.
/// The quadratic Taylor remainder bounds its image. A separate infinity-norm
/// bound on the derivative establishes strict contraction and hence uniqueness.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum MultivariateQuadraticKrawczykStatus {
    /// The Krawczyk image is contained in the supplied variable box and the
    /// derivative-variation bound is contractive in every coordinate.
    CertifiedUniqueRoot,
    /// The active equality system is not square in all problem variables.
    ShapeMismatch {
        /// Number of variables in the source problem.
        variables: usize,
        /// Number of active equality rows considered.
        equality_rows: usize,
    },
    /// An active row was not an equality row.
    NonEqualityRow {
        /// Source constraint index.
        constraint_index: usize,
    },
    /// An active equality row had no usable affine or quadratic form.
    NonQuadraticRow {
        /// Source constraint index.
        constraint_index: usize,
    },
    /// A center or radius was missing, radius validation failed or box storage was unavailable.
    BoxError(
        /// Original box diagnostic. Work denial uses the system error.
        IntervalBoxError,
    ),
    /// Duplicate symbols, storage failure, work denial or a failed matrix reduction stopped the proof.
    SystemError(
        /// Failure retained from the square-system proof.
        KrawczykSystemError,
    ),
    /// The computed image bound strictly exceeded the variable radius.
    /// Cancellation between remainders can make the true image smaller.
    ImageBoundExceedsRadius {
        /// Symbol whose image bound exceeded the supplied radius.
        symbol: SymbolId,
    },
    /// The derivative-variation row bound was proved to be at least one.
    /// The fixed-point map may still be a contraction.
    ContractionBoundAtLeastOne {
        /// Symbol whose coordinate contraction bound was at least one.
        symbol: SymbolId,
    },
    /// The closed image test was unresolved. Contraction was not tested for this coordinate.
    UndecidedContainment {
        /// First coordinate with an unresolved image bound.
        symbol: SymbolId,
        /// Request and stage from comparing the image bound with the radius.
        reason: PredicateRefinement,
    },
    /// The image bound fits, but strict contraction remains open.
    UndecidedContraction {
        /// First coordinate with an unresolved derivative bound.
        symbol: SymbolId,
        /// Request and stage from comparing the row sum with one.
        reason: PredicateRefinement,
    },
}

/// Per-residual payload for a multivariate quadratic Krawczyk proof.
#[derive(Clone, Debug, PartialEq)]
pub struct MultivariateQuadraticKrawczykResidual {
    /// Source constraint index.
    pub constraint_index: usize,
    /// Exact residual at the candidate center.
    pub residual: Real,
    /// Exact bound for the quadratic Taylor remainder over the supplied box.
    pub remainder_radius: Real,
}

/// Per-variable payload for a multivariate quadratic Krawczyk proof.
#[derive(Clone, Debug, PartialEq)]
pub struct MultivariateQuadraticKrawczykVariable {
    /// Solver symbol.
    pub symbol: SymbolId,
    /// Candidate center supplied by the caller.
    pub candidate: Real,
    /// Supplied exact variable-ball radius.
    pub radius: Real,
    /// Exact Newton displacement `-(J(x0)^-1*f(x0))`.
    pub step: Real,
    /// Bound on displacement from the box center under `x - C*f(x)`, including the quadratic Taylor remainder.
    pub image_radius: Real,
    /// Dimensionless infinity-norm row bound for `I - J(x0)^-1 * J(X)`.
    /// Variable radii enter the derivative variation, not a second image scaling.
    pub contraction_bound: Real,
}

/// Immutable result of a square quadratic fixed-point proof attempt.
///
/// A residual bound or a prefix of accepted coordinates alone cannot prove
/// a root. Use [`Self::status`] for the system verdict. Keep the source
/// problem, bindings and box separately to repeat the computation.
///
/// ```compile_fail,E0616
/// fn discard_rows(mut proof: hypersolve::MultivariateQuadraticKrawczykReport) {
///     proof.residuals.clear();
/// }
/// ```
///
/// ```compile_fail,E0616
/// fn discard_coordinates(mut proof: hypersolve::MultivariateQuadraticKrawczykReport) {
///     proof.variables.clear();
/// }
/// ```
#[derive(Clone, Debug, PartialEq)]
pub struct MultivariateQuadraticKrawczykReport {
    /// System verdict or the first failure encountered.
    status: MultivariateQuadraticKrawczykStatus,
    /// Source column count including fixed variables.
    variable_count: usize,
    /// Number of accepted active equalities at the end of assembly or on early exit.
    equality_rows: usize,
    /// Source-indexed Taylor remainders after successful inversion.
    residuals: Vec<MultivariateQuadraticKrawczykResidual>,
    /// Coordinates that passed both bounds, in problem order.
    variables: Vec<MultivariateQuadraticKrawczykVariable>,
}

impl MultivariateQuadraticKrawczykReport {
    /// Return the verdict for the whole system, including any failure diagnostic.
    pub fn status(&self) -> MultivariateQuadraticKrawczykStatus {
        self.status
    }

    /// Whether the active equalities have a certified unique root in the
    /// requested box. The empty system in zero dimensions has one solution,
    /// the empty tuple. Solver update limits are outside this claim.
    pub fn certified_unique_root(&self) -> bool {
        self.status == MultivariateQuadraticKrawczykStatus::CertifiedUniqueRoot
    }

    /// Count all problem variables, including fixed and unused columns.
    pub fn variable_count(&self) -> usize {
        self.variable_count
    }

    /// Count the active equalities assembled before stopping. This count
    /// excludes a rejected row and can be zero if validation stopped early.
    pub fn assembled_row_count(&self) -> usize {
        self.equality_rows
    }

    /// Borrow all center residuals and Taylor remainder bounds after
    /// successful inversion, even if a later coordinate fails. Earlier
    /// failures and work denial leave this slice empty.
    pub fn residuals(&self) -> &[MultivariateQuadraticKrawczykResidual] {
        &self.residuals
    }

    /// Borrow the prefix in problem order that passed containment and
    /// contraction. The first failing coordinate is excluded. Work
    /// denial discards the entire prefix.
    pub fn variables(&self) -> &[MultivariateQuadraticKrawczykVariable] {
        &self.variables
    }

    /// Preserve the scope's first denial and the assembly progress, discarding partial proofs.
    fn denied(receipt: BudgetExceeded, variable_count: usize, equality_rows: usize) -> Self {
        Self {
            status: MultivariateQuadraticKrawczykStatus::SystemError(
                KrawczykSystemError::WorkDenied(receipt),
            ),
            variable_count,
            equality_rows,
            residuals: Vec::new(),
            variables: Vec::new(),
        }
    }
}

/// Certify a candidate using affine variable-box residual enclosures.
///
/// Rows without affine residual forms fall back to exact point replay. For
/// retained affine forms, this computes an exact residual ball and asks
/// `hyperlimit` to certify the whole ball sign. Missing variable radii are
/// treated as exact zero-radius variables.
///
/// Every supplied radius must be certified nonnegative. The last valid
/// radius per symbol applies. A denied scope returns its original receipt.
/// Rows without an applicable enclosure may retain only center evidence.
/// Use [`certify_interval_box_candidate`] for a verdict over the entire box.
pub fn certify_affine_interval_candidate(
    analysis: &ProblemAnalysis<'_>,
    context: &EvaluationContext,
    variable_balls: &[VariableBall],
    policy: PredicatePolicy,
) -> Result<crate::CandidateCertificationReport, IntervalBoxError> {
    let radii = validate_variable_balls(variable_balls)?;
    affine_interval_rows(analysis, context, &radii, policy)
}

/// Construct affine residual balls using the validated symbol table.
/// Keep source order and address only active rows in the replay.
fn affine_interval_rows(
    analysis: &ProblemAnalysis<'_>,
    context: &EvaluationContext,
    radius_by_symbol: &HashMap<SymbolId, &Real>,
    policy: PredicatePolicy,
) -> Result<crate::CandidateCertificationReport, IntervalBoxError> {
    let mut residual_balls = Vec::new();
    let mut active_row = 0_usize;

    for (constraint_index, constraint) in analysis.problem().constraints.iter().enumerate() {
        check_work().map_err(IntervalBoxError::WorkDenied)?;
        if !constraint.active {
            continue;
        }
        if let Some(affine) = &analysis.affine_residuals()[constraint_index] {
            let radius = affine_box_radius(analysis, affine, radius_by_symbol);
            residual_balls.try_reserve(1).map_err(box_storage)?;
            residual_balls.push(CandidateResidualBall { active_row, radius });
        }
        active_row += 1;
    }

    let report =
        replay_interval_balls(analysis, context, &residual_balls, policy).map_err(box_storage)?;
    check_work().map_err(IntervalBoxError::WorkDenied)?;
    Ok(report)
}

/// Sum absolute coefficients times the corresponding variable radii in source column order.
/// Omitted radii contribute zero.
fn affine_box_radius(
    analysis: &ProblemAnalysis<'_>,
    affine: &crate::AffineResidual,
    radius_by_symbol: &HashMap<SymbolId, &Real>,
) -> Real {
    let mut radius = Real::zero();
    for (column, coefficient) in affine.coefficients().iter().enumerate() {
        let variable = &analysis.problem().variables[column];
        let Some(&variable_radius) = radius_by_symbol.get(&variable.symbol) else {
            continue;
        };
        let coefficient_abs = abs_real(coefficient);
        radius += coefficient_abs * variable_radius.clone();
    }
    radius
}

/// Certify a candidate interval box and retain the proof payload.
///
/// The report takes ownership of the radius list and retains its exact
/// order even on failure. Every radius must be certified nonnegative.
/// The final entry for each symbol applies. Omitted coordinates are fixed.
/// A proved negative, an unresolved sign and a missing Taylor center
/// produce distinct [`IntervalBoxError`] values.
///
/// Work denial takes precedence at entry and before publication. Polls
/// during validation and row construction are cooperative. They do not
/// interrupt scalar operations or charge for arithmetic or storage.
///
/// # Current proof coverage
///
/// The aggregate status uses only evidence that covers the whole box. A
/// certified violation needs box evidence on at least one row, and universal
/// satisfaction needs it on every active row. Both quadratic packages enclose
/// varying affine rows over the box. A point verdict covers a row when
/// all its dependencies are fixed or the retained affine form has a
/// structurally zero image radius. Otherwise a center-only verdict stays
/// in the replay without proving the row throughout the box.
///
/// The affine package encloses the half-space residual below. Its center `x = 1`
/// satisfies the constraint, while the box `[-1, 3]` contains both signs.
///
/// ```
/// use hypersolve::{
///     Constraint, ConstraintKind, Expr, IntervalBoxCertificationPackage,
///     IntervalBoxCertificationStatus, PredicatePolicy, Problem, SymbolId,
///     VariableBall, certify_interval_box_candidate, context_from_problem,
/// };
///
/// let mut problem = Problem::default();
/// let x = SymbolId::from(problem.add_variable("x", 1.into()));
/// let mut row = Constraint::equality("nonnegative x", Expr::anonymous_symbol(x));
/// row.kind = ConstraintKind::GreaterOrEqual;
/// problem.add_constraint(row);
/// let report = certify_interval_box_candidate(
///     &problem.analyze(),
///     &context_from_problem(&problem),
///     vec![VariableBall { symbol: x, radius: 2.into() }],
///     IntervalBoxCertificationPackage::Affine,
///     PredicatePolicy::STRICT,
/// );
/// assert_eq!(report.status(), IntervalBoxCertificationStatus::Unknown);
/// assert!(report.certification().unwrap().has_only_uncertainty());
/// ```
pub fn certify_interval_box_candidate(
    analysis: &ProblemAnalysis<'_>,
    context: &EvaluationContext,
    variable_balls: Vec<VariableBall>,
    package: IntervalBoxCertificationPackage,
    policy: PredicatePolicy,
) -> IntervalBoxCertificationReport {
    let result = validate_variable_balls(&variable_balls).and_then(|radii| {
        let certification = match package {
            IntervalBoxCertificationPackage::Affine => {
                affine_interval_rows(analysis, context, &radii, policy)
            }
            IntervalBoxCertificationPackage::UnivariateQuadratic => {
                quadratic_interval_rows(analysis, context, &radii, policy)
            }
            IntervalBoxCertificationPackage::MultivariateQuadratic => {
                multivariate_quadratic_interval_rows(analysis, context, &radii, policy)
            }
        }?;
        let status = interval_box_status(analysis, &radii, &certification);
        Ok((status, certification))
    });
    let (status, certification) = match check_work()
        .map_err(IntervalBoxError::WorkDenied)
        .and(result)
    {
        Ok((status, certification)) => (status, Some(certification)),
        Err(error) => (IntervalBoxCertificationStatus::Failed(error), None),
    };
    IntervalBoxCertificationReport {
        package,
        variable_balls,
        certification,
        status,
    }
}

/// A certified violation must cover the box on at least one row. Universal
/// satisfaction requires box evidence on every active row.
fn interval_box_status(
    analysis: &ProblemAnalysis<'_>,
    radius_by_symbol: &HashMap<SymbolId, &Real>,
    certification: &crate::CandidateCertificationReport,
) -> IntervalBoxCertificationStatus {
    let has_violation = certification.has_certified_violation();
    if !has_violation && !certification.all_satisfied() {
        return IntervalBoxCertificationStatus::Unknown;
    }
    let active_constraints = analysis.constraints().iter().filter(|facts| facts.active);
    for (row, facts) in certification.rows.iter().zip(active_constraints) {
        if has_violation && !row.status.is_certified_violation() {
            continue;
        }
        // An affine residual whose box radius is structurally zero is constant
        // over the box, so its center evidence covers the whole box. This is
        // the same test that lets replay skip refining such a row.
        let constant_over_box = analysis
            .affine_residuals()
            .get(row.constraint_index)
            .and_then(Option::as_ref)
            .is_some_and(|affine| {
                affine_box_radius(analysis, affine, radius_by_symbol).definitely_zero()
            });
        let covers_box = constant_over_box
            || matches!(row.status, crate::CertifiedCandidateStatus::BallSign { .. })
            || facts.residual.dependencies.iter().all(|symbol| {
                radius_by_symbol
                    .get(symbol)
                    .is_none_or(|radius| match radius.immediate_sign() {
                        Some(sign) => sign == RealSign::Zero,
                        None => variable_radius_sign(radius) == Ok(Ordering::Equal),
                    })
            });
        if has_violation && covers_box {
            return IntervalBoxCertificationStatus::Violation;
        }
        if !has_violation && !covers_box {
            return IntervalBoxCertificationStatus::Unknown;
        }
    }
    if has_violation {
        IntervalBoxCertificationStatus::Unknown
    } else {
        IntervalBoxCertificationStatus::Certified
    }
}

/// Certify a square affine equality system with an exact Krawczyk box.
///
/// For affine rows `f(x) = A*x + c`, the interval Newton/Krawczyk operator has
/// no nonlinear interval remainder when `A` is exactly invertible. This helper
/// solves `A*step = -f(candidate)` over `Real`, then proves
/// `|step_i| <= radius_i` for every variable. Pivot selection, elimination and
/// containment use the certified stages of the supplied policy.
///
/// After assembling the square system, check every supplied radius in input
/// order. The last certified value per symbol applies. After solving, each
/// coordinate needs a radius, including a fixed coordinate with radius zero.
/// An unresolved displacement comparison stops at that coordinate and
/// retains the preceding contained steps.
///
/// The proof uses the active equalities and the supplied box, including
/// all problem variables. Fixed flags and lower or upper solver update
/// limits do not restrict this box. With no variables and no active rows
/// the box contains exactly the empty tuple. Supplied radii still require
/// validation. Each symbol must identify exactly one problem column.
/// Repeated radius requests for that column are allowed.
///
/// A denied scope takes precedence at entry and report construction.
/// Cancellation is cooperative. Polls between radii and rows do not interrupt scalar
/// operations or charge units for matrix storage and arithmetic.
pub fn certify_affine_krawczyk_box(
    analysis: &ProblemAnalysis<'_>,
    context: &EvaluationContext,
    variable_balls: &[VariableBall],
    policy: PredicatePolicy,
) -> AffineKrawczykReport {
    let policy = policy.certified_only();
    let variable_count = analysis.problem().variables.len();
    if let Err(receipt) = check_work() {
        return AffineKrawczykReport::denied(receipt, variable_count, 0);
    }
    let failed = |error, count| {
        affine_krawczyk_report(
            AffineKrawczykStatus::SystemError(error),
            variable_count,
            count,
            Vec::new(),
        )
    };
    let mut matrix = Vec::new();
    let mut rhs = Vec::new();

    for (constraint_index, constraint) in analysis.problem().constraints.iter().enumerate() {
        if let Err(receipt) = check_work() {
            return AffineKrawczykReport::denied(receipt, variable_count, matrix.len());
        }
        if !constraint.active {
            continue;
        }
        if constraint.kind != crate::ConstraintKind::Equality {
            return affine_krawczyk_report(
                AffineKrawczykStatus::NonEqualityRow { constraint_index },
                variable_count,
                matrix.len(),
                Vec::new(),
            );
        }
        let Some(affine) = &analysis.affine_residuals()[constraint_index] else {
            return affine_krawczyk_report(
                AffineKrawczykStatus::NonAffineRow { constraint_index },
                variable_count,
                matrix.len(),
                Vec::new(),
            );
        };
        let residual = match affine
            .eval_real(analysis.problem().variables.as_slice(), context.bindings())
        {
            Ok(value) => value,
            Err(error) => {
                use crate::ExprEvalError;
                let status = match error {
                    ExprEvalError::StorageUnavailable => {
                        AffineKrawczykStatus::BoxError(IntervalBoxError::StorageUnavailable {
                            constraint_index: Some(constraint_index),
                        })
                    }
                    ExprEvalError::UnboundSymbol(symbol) => {
                        AffineKrawczykStatus::BoxError(IntervalBoxError::UnboundCandidateSymbol {
                            symbol: symbol.id,
                        })
                    }
                    ExprEvalError::ResidualShapeMismatch { .. } | ExprEvalError::Hyperreal(_) => {
                        AffineKrawczykStatus::NonAffineRow { constraint_index }
                    }
                };
                return affine_krawczyk_report(status, variable_count, matrix.len(), Vec::new());
            }
        };
        // Reserve only after accepting a row. The solved right-hand side
        // stays live through containment, so avoid spare capacity there.
        let reserve =
            if matrix.is_empty() && analysis.facts().active_constraint_count == variable_count {
                matrix
                    .try_reserve_exact(variable_count)
                    .and_then(|()| rhs.try_reserve_exact(variable_count))
            } else {
                matrix.try_reserve(1).and_then(|()| rhs.try_reserve(1))
            };
        if reserve.is_err() {
            return failed(KrawczykSystemError::StorageUnavailable, matrix.len());
        }
        let Ok(row) = copy_row(affine.coefficients()) else {
            return failed(KrawczykSystemError::StorageUnavailable, matrix.len());
        };
        matrix.push(row);
        rhs.push(-residual);
    }

    if matrix.len() != variable_count {
        return affine_krawczyk_report(
            AffineKrawczykStatus::ShapeMismatch {
                variables: variable_count,
                equality_rows: matrix.len(),
            },
            variable_count,
            matrix.len(),
            Vec::new(),
        );
    }

    let radius_by_symbol = match validate_krawczyk_variable_balls(variable_balls, policy) {
        Ok(radii) => radii,
        Err(IntervalBoxError::WorkDenied(receipt)) => {
            return AffineKrawczykReport::denied(receipt, variable_count, matrix.len());
        }
        Err(error) => {
            return affine_krawczyk_report(
                AffineKrawczykStatus::BoxError(error),
                variable_count,
                matrix.len(),
                Vec::new(),
            );
        }
    };
    if let Err(error) = SystemColumns::new(&analysis.problem().variables) {
        return failed(error, variable_count);
    }
    let step = match solve_exact_linear_system(matrix, rhs, policy) {
        Ok(step) => step,
        Err(error) => return failed(error, variable_count),
    };

    let Ok(mut steps) = reserved_row(variable_count) else {
        return failed(KrawczykSystemError::StorageUnavailable, variable_count);
    };
    for (variable, step) in analysis.problem().variables.iter().zip(step) {
        if let Err(receipt) = check_work() {
            return AffineKrawczykReport::denied(receipt, variable_count, variable_count);
        }
        let Some(candidate) = context.bindings().get(&variable.symbol) else {
            return affine_krawczyk_report(
                AffineKrawczykStatus::BoxError(IntervalBoxError::UnboundCandidateSymbol {
                    symbol: variable.symbol,
                }),
                variable_count,
                variable_count,
                steps,
            );
        };
        let Some(&radius) = radius_by_symbol.get(&variable.symbol) else {
            return affine_krawczyk_report(
                AffineKrawczykStatus::BoxError(IntervalBoxError::MissingVariableRadius {
                    symbol: variable.symbol,
                }),
                variable_count,
                variable_count,
                steps,
            );
        };
        let displacement = abs_real(&step);
        match certified_ordering(compare_reals(&displacement, radius, policy)) {
            Ok(Ordering::Less | Ordering::Equal) => {}
            Ok(Ordering::Greater) => {
                return affine_krawczyk_report(
                    AffineKrawczykStatus::RootOutsideBox {
                        symbol: variable.symbol,
                    },
                    variable_count,
                    variable_count,
                    steps,
                );
            }
            Err(reason) => {
                return affine_krawczyk_report(
                    AffineKrawczykStatus::UndecidedContainment {
                        symbol: variable.symbol,
                        reason,
                    },
                    variable_count,
                    variable_count,
                    steps,
                );
            }
        }
        steps.push(AffineKrawczykVariableStep {
            symbol: variable.symbol,
            candidate: candidate.clone(),
            certified_root: candidate.clone() + step.clone(),
            step,
            radius: radius.clone(),
        });
    }

    affine_krawczyk_report(
        AffineKrawczykStatus::CertifiedUniqueRoot,
        variable_count,
        variable_count,
        steps,
    )
}

/// Certify univariate quadratic rows with a Krawczyk box.
///
/// For `f(x) = a*x^2 + b*x + c` and candidate center `x0`, this uses
/// `C = 1 / f'(x0)`. The one-dimensional Krawczyk image is bounded by
///
/// `| -f(x0)/f'(x0) | + |2*a/f'(x0)| * r^2`.
///
/// A row is certified only when that bound fits inside the supplied radius
/// `r` and the derivative interval is contractive:
///
/// `|2*a|*r < |f'(x0)|`.
///
/// All terms are exact `Real` values. Radius validation and row classification
/// use the certified stages of the supplied policy. An unresolved containment
/// or contraction comparison cannot establish a unique root.
///
/// Every supplied radius must have a certified nonnegative sign. A negative or
/// undecided radius returns an [`IntervalBoxError`] before row examination.
/// Every occurrence is checked. The last radius per symbol applies.
/// A completed report gives each active constraint its own result in source order.
/// If the radius index or report table cannot be stored, the call returns
/// [`IntervalBoxError::StorageUnavailable`] without a partial report.
/// A failed Newton step preserves both point measurements. Separate successful
/// rows may enclose different roots.
///
/// A prior work denial takes precedence at entry. Polls between radii and
/// rows and before publication return [`IntervalBoxError::WorkDenied`]
/// with the scope receipt and discard partial rows. Polling neither charges
/// arithmetic units nor interrupts an individual scalar operation.
///
/// ```
/// use hypersolve::{certify_univariate_quadratic_krawczyk_box, Constraint, EvaluationContext,
///     Expr, PredicatePolicy, Problem, IntervalBoxError, QuadraticKrawczykStatus, VariableBall};
///
/// let mut problem = Problem::default();
/// let x = problem.add_variable("x", 2.into()).into();
/// problem.add_constraint(Constraint::equality("square", Expr::anonymous_symbol(x).powi(2) - Expr::int(4)));
/// let analysis = problem.analyze();
/// let mut candidate = EvaluationContext::default();
/// let balls = [VariableBall { symbol: x, radius: 1.into() }];
/// let missing = certify_univariate_quadratic_krawczyk_box(&analysis, &candidate, &balls, PredicatePolicy::STRICT)?;
/// assert_eq!(missing.rows()[0].candidate, None);
/// assert_eq!(missing.rows()[0].radius, Some(1.into()));
/// candidate.bind(x, 2.into());
/// let report = certify_univariate_quadratic_krawczyk_box(&analysis, &candidate, &balls, PredicatePolicy::STRICT)?;
/// assert_eq!(report.rows()[0].status, QuadraticKrawczykStatus::CertifiedUniqueRoot);
/// assert_eq!(report.rows()[0].residual, Some(0.into()));
/// # Ok::<(), IntervalBoxError>(())
/// ```
pub fn certify_univariate_quadratic_krawczyk_box(
    analysis: &ProblemAnalysis<'_>,
    context: &EvaluationContext,
    variable_balls: &[VariableBall],
    policy: PredicatePolicy,
) -> Result<QuadraticKrawczykReport, IntervalBoxError> {
    check_work().map_err(IntervalBoxError::WorkDenied)?;
    let radius_by_symbol = validate_krawczyk_variable_balls(variable_balls, policy)?;
    let mut rows = reserved_row(analysis.facts().active_constraint_count).map_err(box_storage)?;

    for (constraint_index, constraint) in analysis.problem().constraints.iter().enumerate() {
        check_work().map_err(IntervalBoxError::WorkDenied)?;
        if !constraint.active {
            continue;
        }
        if constraint.kind != crate::ConstraintKind::Equality {
            rows.push(quadratic_krawczyk_empty_row(
                constraint_index,
                QuadraticKrawczykStatus::NonEqualityRow { constraint_index },
            ));
            continue;
        }
        let Some(quadratic) = &analysis.univariate_quadratic_residuals()[constraint_index] else {
            rows.push(quadratic_krawczyk_empty_row(
                constraint_index,
                QuadraticKrawczykStatus::NonQuadraticRow { constraint_index },
            ));
            continue;
        };
        let symbol = quadratic.symbol();
        let radius = radius_by_symbol.get(&symbol).copied();
        let Some(candidate) = context.bindings().get(&symbol) else {
            rows.push(QuadraticKrawczykRow {
                symbol: Some(symbol),
                radius: radius.cloned(),
                ..quadratic_krawczyk_empty_row(
                    constraint_index,
                    QuadraticKrawczykStatus::UnboundCandidateSymbol { symbol },
                )
            });
            continue;
        };
        let Some(radius) = radius else {
            rows.push(QuadraticKrawczykRow {
                symbol: Some(symbol),
                candidate: Some(candidate.clone()),
                ..quadratic_krawczyk_empty_row(
                    constraint_index,
                    QuadraticKrawczykStatus::MissingVariableRadius { symbol },
                )
            });
            continue;
        };
        let residual = quadratic
            .eval_real(&analysis.problem().variables, context.bindings())
            .expect("retained quadratic symbol and candidate binding were checked");
        let derivative = quadratic.quadratic().clone() * Real::from(2) * candidate.clone()
            + quadratic.linear().clone();
        let row = classify_quadratic_krawczyk_row(
            constraint_index,
            symbol,
            candidate.clone(),
            radius.clone(),
            residual,
            derivative,
            quadratic.quadratic(),
            policy,
        );
        rows.push(row);
    }

    check_work().map_err(IntervalBoxError::WorkDenied)?;
    Ok(QuadraticKrawczykReport { rows })
}

/// Certify a square multivariate quadratic system with a Krawczyk box.
///
/// Each active equality must have a retained affine or quadratic form.
/// An affine row supplies its constant gradient and has zero remainder
/// and zero derivative variation. A constant row has a zero gradient,
/// so it cannot produce an invertible center Jacobian.
///
/// For retained residuals
/// `f_m(x) = c_m + sum_i l_mi*x_i + sum_ij q_mij*x_i*x_j`, this constructs the
/// exact center Jacobian `J(x0)` and solves with `C = J(x0)^-1`. The image
/// coordinate bound is
///
/// `|-(C*f(x0))_i| + sum_m |C_im| * R_m`,
///
/// where `R_m = sum_ij |q_mij|*r_i*r_j` bounds the quadratic Taylor remainder
/// over the caller's variable box. A separate derivative-variation bound
/// checks that the infinity-norm row sums of `I - C*J(X)` are strictly below
/// one. Together the bounds prove that `x - C*f(x)` maps the closed box into
/// itself and is a contraction there. A failed sufficient bound leaves root
/// existence and uniqueness open.
///
/// Before assembling rows, check every supplied radius in input order.
/// The last certified value per symbol applies. Each solved variable needs
/// a radius. Check coordinates in problem order, containment first and
/// contraction only after containment succeeds. An unresolved comparison
/// retains its request and stage together with the completed prefix.
///
/// The proof uses the active equalities and the supplied box, including
/// all problem variables. Fixed flags and lower or upper solver update
/// limits do not restrict this box. With no variables and no active rows
/// the box contains exactly the empty tuple. Supplied radii still require
/// validation. Each symbol must identify exactly one problem column.
/// Repeated radius requests for that column are allowed.
///
/// A denied scope takes precedence at entry and report construction.
/// Cancellation is cooperative. Polls between radii and rows do not interrupt scalar
/// operations or charge units for matrix storage and arithmetic.
pub fn certify_multivariate_quadratic_krawczyk_box(
    analysis: &ProblemAnalysis<'_>,
    context: &EvaluationContext,
    variable_balls: &[VariableBall],
    policy: PredicatePolicy,
) -> MultivariateQuadraticKrawczykReport {
    let policy = policy.certified_only();
    let variable_count = analysis.problem().variables.len();
    if let Err(receipt) = check_work() {
        return MultivariateQuadraticKrawczykReport::denied(receipt, variable_count, 0);
    }
    let radius_by_symbol = match validate_krawczyk_variable_balls(variable_balls, policy) {
        Ok(radii) => radii,
        Err(IntervalBoxError::WorkDenied(receipt)) => {
            return MultivariateQuadraticKrawczykReport::denied(receipt, variable_count, 0);
        }
        Err(error) => {
            return multivariate_quadratic_krawczyk_report(
                MultivariateQuadraticKrawczykStatus::BoxError(error),
                variable_count,
                0,
                Vec::new(),
                Vec::new(),
            );
        }
    };
    let failed = |error, count| {
        multivariate_quadratic_krawczyk_report(
            MultivariateQuadraticKrawczykStatus::SystemError(error),
            variable_count,
            count,
            Vec::new(),
            Vec::new(),
        )
    };
    let mut rows = Vec::new();

    for (constraint_index, constraint) in analysis.problem().constraints.iter().enumerate() {
        if let Err(receipt) = check_work() {
            return MultivariateQuadraticKrawczykReport::denied(
                receipt,
                variable_count,
                rows.len(),
            );
        }
        if !constraint.active {
            continue;
        }
        if constraint.kind != crate::ConstraintKind::Equality {
            return multivariate_quadratic_krawczyk_report(
                MultivariateQuadraticKrawczykStatus::NonEqualityRow { constraint_index },
                variable_count,
                rows.len(),
                Vec::new(),
                Vec::new(),
            );
        }
        if analysis.quadratic_residuals()[constraint_index].is_none()
            && analysis.affine_residuals()[constraint_index].is_none()
        {
            return multivariate_quadratic_krawczyk_report(
                MultivariateQuadraticKrawczykStatus::NonQuadraticRow { constraint_index },
                variable_count,
                rows.len(),
                Vec::new(),
                Vec::new(),
            );
        }
        if rows.try_reserve(1).is_err() {
            return failed(KrawczykSystemError::StorageUnavailable, rows.len());
        }
        rows.push(constraint_index);
    }

    if rows.len() != variable_count {
        return multivariate_quadratic_krawczyk_report(
            MultivariateQuadraticKrawczykStatus::ShapeMismatch {
                variables: variable_count,
                equality_rows: rows.len(),
            },
            variable_count,
            rows.len(),
            Vec::new(),
            Vec::new(),
        );
    }

    for variable in &analysis.problem().variables {
        if !context.bindings().contains_key(&variable.symbol) {
            return multivariate_quadratic_krawczyk_report(
                MultivariateQuadraticKrawczykStatus::BoxError(
                    IntervalBoxError::UnboundCandidateSymbol {
                        symbol: variable.symbol,
                    },
                ),
                variable_count,
                rows.len(),
                Vec::new(),
                Vec::new(),
            );
        }
        if !radius_by_symbol.contains_key(&variable.symbol) {
            return multivariate_quadratic_krawczyk_report(
                MultivariateQuadraticKrawczykStatus::BoxError(
                    IntervalBoxError::MissingVariableRadius {
                        symbol: variable.symbol,
                    },
                ),
                variable_count,
                rows.len(),
                Vec::new(),
                Vec::new(),
            );
        }
    }

    let columns = match SystemColumns::new(&analysis.problem().variables) {
        Ok(columns) => columns,
        Err(error) => return failed(error, rows.len()),
    };
    let storage = || failed(KrawczykSystemError::StorageUnavailable, rows.len());
    let Ok(mut residual_payloads) = reserved_row(variable_count) else {
        return storage();
    };
    let Ok(mut jacobian) = reserved_row(variable_count) else {
        return storage();
    };
    let Ok(mut derivative_variation) = reserved_row(variable_count) else {
        return storage();
    };
    for &constraint_index in &rows {
        if let Err(receipt) = check_work() {
            return MultivariateQuadraticKrawczykReport::denied(
                receipt,
                variable_count,
                rows.len(),
            );
        }
        let residual = match analysis.evaluate_constraint_residual(constraint_index, context) {
            Ok(value) => value,
            Err(crate::EvalError::Expr(crate::ExprEvalError::StorageUnavailable)) => {
                return multivariate_quadratic_krawczyk_report(
                    MultivariateQuadraticKrawczykStatus::BoxError(
                        IntervalBoxError::StorageUnavailable {
                            constraint_index: Some(constraint_index),
                        },
                    ),
                    variable_count,
                    rows.len(),
                    Vec::new(),
                    Vec::new(),
                );
            }
            Err(crate::EvalError::Expr(crate::ExprEvalError::UnboundSymbol(symbol))) => {
                return multivariate_quadratic_krawczyk_report(
                    MultivariateQuadraticKrawczykStatus::BoxError(
                        IntervalBoxError::UnboundCandidateSymbol { symbol: symbol.id },
                    ),
                    variable_count,
                    rows.len(),
                    Vec::new(),
                    Vec::new(),
                );
            }
            Err(_) => {
                return multivariate_quadratic_krawczyk_report(
                    MultivariateQuadraticKrawczykStatus::NonQuadraticRow { constraint_index },
                    variable_count,
                    rows.len(),
                    Vec::new(),
                    Vec::new(),
                );
            }
        };
        let remainder_radius =
            if let Some(quadratic) = &analysis.quadratic_residuals()[constraint_index] {
                let Ok(gradient) = quadratic_gradient(quadratic, &columns, context) else {
                    return storage();
                };
                jacobian.push(gradient);
                let radius = add_quadratic_remainder(Real::zero(), quadratic, &radius_by_symbol);
                let Ok(variation) =
                    quadratic_derivative_variation(quadratic, &columns, &radius_by_symbol)
                else {
                    return storage();
                };
                derivative_variation.push(variation);
                radius
            } else {
                let affine = analysis.affine_residuals()[constraint_index]
                    .as_ref()
                    .expect("row admission requires an affine or quadratic form");
                let Ok(row) = copy_row(affine.coefficients()) else {
                    return storage();
                };
                jacobian.push(row);
                // No varying partial derivatives for this row.
                derivative_variation.push(Vec::new());
                Real::zero()
            };
        residual_payloads.push(MultivariateQuadraticKrawczykResidual {
            constraint_index,
            residual,
            remainder_radius,
        });
    }

    drop(columns);
    let inverse = match invert_exact_matrix(jacobian, policy) {
        Ok(inverse) => inverse,
        Err(error) => return failed(error, rows.len()),
    };
    let Ok(mut variables) = reserved_row(variable_count) else {
        return storage();
    };
    for (variable_index, variable) in analysis.problem().variables.iter().enumerate() {
        if let Err(receipt) = check_work() {
            return MultivariateQuadraticKrawczykReport::denied(
                receipt,
                variable_count,
                rows.len(),
            );
        }
        let step = center_displacement(&inverse[variable_index], &residual_payloads);
        let step_abs = abs_real(&step);
        let remainder_image_radius =
            weighted_remainder_radius(&inverse[variable_index], &residual_payloads);
        let image_radius = step_abs + remainder_image_radius;
        let contraction_bound =
            contraction_row_bound(&inverse[variable_index], &derivative_variation);
        let &radius = radius_by_symbol
            .get(&variable.symbol)
            .expect("radius presence checked before Krawczyk construction");
        match certified_ordering(compare_reals(&image_radius, radius, policy)) {
            Ok(Ordering::Less | Ordering::Equal) => {}
            Ok(Ordering::Greater) => {
                return multivariate_quadratic_krawczyk_report(
                    MultivariateQuadraticKrawczykStatus::ImageBoundExceedsRadius {
                        symbol: variable.symbol,
                    },
                    variable_count,
                    rows.len(),
                    residual_payloads,
                    variables,
                );
            }
            Err(reason) => {
                return multivariate_quadratic_krawczyk_report(
                    MultivariateQuadraticKrawczykStatus::UndecidedContainment {
                        symbol: variable.symbol,
                        reason,
                    },
                    variable_count,
                    rows.len(),
                    residual_payloads,
                    variables,
                );
            }
        }
        match certified_ordering(compare_reals(&contraction_bound, &Real::from(1), policy)) {
            Ok(Ordering::Less) => {}
            Ok(Ordering::Equal | Ordering::Greater) => {
                return multivariate_quadratic_krawczyk_report(
                    MultivariateQuadraticKrawczykStatus::ContractionBoundAtLeastOne {
                        symbol: variable.symbol,
                    },
                    variable_count,
                    rows.len(),
                    residual_payloads,
                    variables,
                );
            }
            Err(reason) => {
                return multivariate_quadratic_krawczyk_report(
                    MultivariateQuadraticKrawczykStatus::UndecidedContraction {
                        symbol: variable.symbol,
                        reason,
                    },
                    variable_count,
                    rows.len(),
                    residual_payloads,
                    variables,
                );
            }
        }

        variables.push(MultivariateQuadraticKrawczykVariable {
            symbol: variable.symbol,
            candidate: context
                .bindings()
                .get(&variable.symbol)
                .expect("candidate presence checked before Krawczyk construction")
                .clone(),
            radius: radius.clone(),
            step,
            image_radius,
            contraction_bound,
        });
    }

    multivariate_quadratic_krawczyk_report(
        MultivariateQuadraticKrawczykStatus::CertifiedUniqueRoot,
        variable_count,
        rows.len(),
        residual_payloads,
        variables,
    )
}

/// Certify a candidate using univariate quadratic interval enclosures.
///
/// This is the first nonlinear interval proof stage in `hypersolve`. It does
/// not run interval Newton or Krawczyk iteration; instead it encloses each
/// retained quadratic residual form over the supplied variable ball using
/// the exact Taylor form
///
/// `f(x0 + dx) = f(x0) + (2*a*x0 + b)*dx + a*dx^2`.
///
/// The resulting residual ball is then certified by the same `hyperlimit`
/// ball-sign filter as affine interval replay. Missing variable radii are
/// treated as zero-radius variables. Retained affine rows use their exact linear
/// image over the same box, so callers can use this as a strict point
/// replay with optional local proof radii.
///
/// Every supplied radius must be certified nonnegative. The last valid
/// radius per symbol applies. A denied scope returns its original receipt.
/// Rows without an applicable enclosure may retain only center evidence.
/// Use [`certify_interval_box_candidate`] for a verdict over the entire box.
pub fn certify_quadratic_interval_candidate(
    analysis: &ProblemAnalysis<'_>,
    context: &EvaluationContext,
    variable_balls: &[VariableBall],
    policy: PredicatePolicy,
) -> Result<crate::CandidateCertificationReport, IntervalBoxError> {
    let radii = validate_variable_balls(variable_balls)?;
    quadratic_interval_rows(analysis, context, &radii, policy)
}

/// Construct univariate quadratic residual balls using the validated symbol table.
/// Keep source order and address only active rows in the replay.
fn quadratic_interval_rows(
    analysis: &ProblemAnalysis<'_>,
    context: &EvaluationContext,
    radius_by_symbol: &HashMap<SymbolId, &Real>,
    policy: PredicatePolicy,
) -> Result<crate::CandidateCertificationReport, IntervalBoxError> {
    let mut residual_balls = Vec::new();
    let mut active_row = 0_usize;

    for (constraint_index, constraint) in analysis.problem().constraints.iter().enumerate() {
        check_work().map_err(IntervalBoxError::WorkDenied)?;
        if !constraint.active {
            continue;
        }
        if let Some(quadratic) = &analysis.univariate_quadratic_residuals()[constraint_index] {
            let variable_radius = radius_by_symbol
                .get(&quadratic.symbol())
                .copied()
                .cloned()
                .unwrap_or_else(Real::zero);
            let candidate = context.bindings().get(&quadratic.symbol()).ok_or(
                IntervalBoxError::UnboundCandidateSymbol {
                    symbol: quadratic.symbol(),
                },
            )?;
            let derivative = quadratic.quadratic().clone() * Real::from(2) * candidate.clone()
                + quadratic.linear().clone();
            let derivative_abs = abs_real(&derivative);
            let quadratic_abs = abs_real(quadratic.quadratic());
            let radius = derivative_abs * variable_radius.clone()
                + quadratic_abs * variable_radius.clone() * variable_radius;
            residual_balls.try_reserve(1).map_err(box_storage)?;
            residual_balls.push(CandidateResidualBall { active_row, radius });
        }
        active_row += 1;
    }

    certify_mixed_degree_balls(analysis, context, &residual_balls, radius_by_symbol, policy)
}

/// Certify a candidate using multivariate quadratic interval enclosures.
///
/// Retained affine rows use their exact linear image over the supplied box.
///
/// This extends [`certify_quadratic_interval_candidate`] from single-symbol
/// rows to retained cross terms. For a quadratic residual form
///
/// `f(x) = c + sum_i l_i*x_i + sum_ij q_ij*x_i*x_j`,
///
/// the exact enclosure around candidate `x0` and variable radii `r_i` is
///
/// `|f(x)-f(x0)| <= sum_i |grad_i(x0)|*r_i + sum_ij |q_ij|*r_i*r_j`.
///
/// The formula is a Taylor-model style bound over the retained polynomial
/// package; it does not certify uniqueness of a nonlinear root. That later
/// step belongs to interval Newton/Krawczyk proof operators.
///
/// Every supplied radius must be certified nonnegative. The last valid
/// radius per symbol applies. A denied scope returns its original receipt.
/// Rows without an applicable enclosure may retain only center evidence.
/// Use [`certify_interval_box_candidate`] for a verdict over the entire box.
pub fn certify_multivariate_quadratic_interval_candidate(
    analysis: &ProblemAnalysis<'_>,
    context: &EvaluationContext,
    variable_balls: &[VariableBall],
    policy: PredicatePolicy,
) -> Result<crate::CandidateCertificationReport, IntervalBoxError> {
    let radii = validate_variable_balls(variable_balls)?;
    multivariate_quadratic_interval_rows(analysis, context, &radii, policy)
}

/// Construct multivariate quadratic residual balls using the validated symbol table.
/// Keep source order and address only active rows in the replay.
fn multivariate_quadratic_interval_rows(
    analysis: &ProblemAnalysis<'_>,
    context: &EvaluationContext,
    radius_by_symbol: &HashMap<SymbolId, &Real>,
    policy: PredicatePolicy,
) -> Result<crate::CandidateCertificationReport, IntervalBoxError> {
    let mut residual_balls = Vec::new();
    let mut active_row = 0_usize;

    for (constraint_index, constraint) in analysis.problem().constraints.iter().enumerate() {
        check_work().map_err(IntervalBoxError::WorkDenied)?;
        if !constraint.active {
            continue;
        }
        if let Some(radius) =
            multivariate_quadratic_radius(analysis, constraint_index, context, radius_by_symbol)?
        {
            residual_balls.try_reserve(1).map_err(box_storage)?;
            residual_balls.push(CandidateResidualBall { active_row, radius });
        }
        active_row += 1;
    }

    certify_mixed_degree_balls(analysis, context, &residual_balls, radius_by_symbol, policy)
}

/// Enclose one retained row about the supplied center. A row outside
/// the quadratic package has no Taylor radius here. Every factor of a
/// quadratic term needs a bound center even when its radius is zero.
/// Sum gradient contributions by increasing symbol ID, then append
/// remainder terms in the retained lexicographic order. This fixes
/// expression grouping independently of hash seeds and input order.
fn multivariate_quadratic_radius(
    analysis: &ProblemAnalysis<'_>,
    constraint_index: usize,
    context: &EvaluationContext,
    radius_by_symbol: &HashMap<SymbolId, &Real>,
) -> Result<Option<Real>, IntervalBoxError> {
    let Some(quadratic) = &analysis.quadratic_residuals()[constraint_index] else {
        return Ok(None);
    };
    // Reuse the sorted dependency order. When cancellation leaves far fewer
    // terms, bound temporary storage by the retained symbol occurrences.
    let dependencies = &analysis.constraints()[constraint_index]
        .residual
        .dependencies;
    let linear = quadratic.linear_terms();
    let terms = quadratic.quadratic_terms();
    let mut gradients: Vec<(SymbolId, Option<Real>)> =
        if dependencies.len() <= linear.len() + 2 * terms.len() {
            collect_row(dependencies.iter().map(|&id| (id, None))).map_err(box_storage)?
        } else {
            let mut ids = reserved_row(linear.len() + 2 * terms.len()).map_err(box_storage)?;
            ids.extend(
                linear
                    .iter()
                    .map(|t| t.symbol)
                    .chain(terms.iter().flat_map(|t| [t.first, t.second])),
            );
            ids.sort_unstable();
            ids.dedup();
            collect_row(ids.into_iter().map(|id| (id, None))).map_err(box_storage)?
        };
    let position = |entries: &[(SymbolId, Option<Real>)], symbol| {
        entries
            .binary_search_by_key(&symbol, |&(id, _)| id)
            .expect("retained terms use only source symbols")
    };
    for term in linear {
        let i = position(&gradients, term.symbol);
        gradients[i].1 = Some(term.coefficient.clone());
    }
    let mut add = |symbol, value: Real| {
        let i = position(&gradients, symbol);
        let entry = &mut gradients[i].1;
        *entry = Some(entry.take().unwrap_or_else(Real::zero) + value);
    };
    for term in terms {
        let first_value = context
            .bindings()
            .get(&term.first)
            .ok_or(IntervalBoxError::UnboundCandidateSymbol { symbol: term.first })?;
        let second_value = context.bindings().get(&term.second).ok_or(
            IntervalBoxError::UnboundCandidateSymbol {
                symbol: term.second,
            },
        )?;
        if term.first == term.second {
            let contribution = term.coefficient.clone() * Real::from(2) * first_value.clone();
            add(term.first, contribution);
        } else {
            add(term.first, term.coefficient.clone() * second_value.clone());
            add(term.second, term.coefficient.clone() * first_value.clone());
        }
    }

    let mut radius = Real::zero();
    for (symbol, gradient) in gradients {
        let Some(gradient) = gradient else {
            continue;
        };
        let variable_radius = radius_by_symbol
            .get(&symbol)
            .copied()
            .cloned()
            .unwrap_or_else(Real::zero);
        radius += abs_real(&gradient) * variable_radius;
    }
    Ok(Some(add_quadratic_remainder(
        radius,
        quadratic,
        radius_by_symbol,
    )))
}

/// Use structural signs first, then strict comparison for the radius
/// precondition and for transport of a point verdict to a fixed coordinate.
fn variable_radius_sign(radius: &Real) -> Result<Ordering, PredicateRefinement> {
    match radius.structural_facts().sign {
        Some(RealSign::Zero) => Ok(Ordering::Equal),
        Some(RealSign::Positive) => Ok(Ordering::Greater),
        Some(RealSign::Negative) => Ok(Ordering::Less),
        None => certified_ordering(compare_reals(
            radius,
            &Real::zero(),
            PredicatePolicy::STRICT,
        )),
    }
}

/// Replay the quadratic balls, then enclose varying affine rows using the same symbol radii.
/// Uncovered rows keep their point replay and the enclosing report determines whole-box status.
fn certify_mixed_degree_balls(
    analysis: &ProblemAnalysis<'_>,
    context: &EvaluationContext,
    quadratic_balls: &[CandidateResidualBall],
    radii: &HashMap<SymbolId, &Real>,
    policy: PredicatePolicy,
) -> Result<crate::CandidateCertificationReport, IntervalBoxError> {
    let mut report =
        replay_interval_balls(analysis, context, quadratic_balls, policy).map_err(box_storage)?;
    if !radii.is_empty()
        && analysis.facts().affine_form_active_rows != 0
        && analysis.facts().structural_jacobian_nonzeros != 0
    {
        refine_affine_box_rows(&mut report, analysis, radii, policy.certified_only())?;
    }
    check_work().map_err(IntervalBoxError::WorkDenied)?;
    Ok(report)
}

/// Apply whole-box sign replay to nonconstant affine rows whose radius lacks a definite zero,
/// then refresh report counts.
#[inline(never)]
fn refine_affine_box_rows(
    report: &mut crate::CandidateCertificationReport,
    analysis: &ProblemAnalysis<'_>,
    radii: &HashMap<SymbolId, &Real>,
    policy: PredicatePolicy,
) -> Result<(), IntervalBoxError> {
    let mut changed = false;
    for row in &mut report.rows {
        check_work().map_err(IntervalBoxError::WorkDenied)?;
        if let Some(affine) = &analysis.affine_residuals()[row.constraint_index]
            && !affine.is_constant()
        {
            let radius = affine_box_radius(analysis, affine, radii);
            if !radius.definitely_zero() {
                crate::certification::apply_residual_ball(row, &radius, policy);
                changed = true;
            }
        }
    }
    if changed {
        crate::certification::recompute_report_counts(report);
    }
    Ok(())
}

/// Require a certified nonnegative radius for every entry, retaining the last supplied value per
/// symbol.
fn validate_variable_balls(
    variable_balls: &[VariableBall],
) -> Result<HashMap<SymbolId, &Real>, IntervalBoxError> {
    validated_radii(variable_balls, variable_radius_sign)
}

/// Validate every supplied radius in order using the caller's sign proof.
/// The table borrows the final certified radius for each symbol from the
/// original input. Unused and superseded entries still need valid signs.
fn validated_radii(
    variable_balls: &[VariableBall],
    sign: impl Fn(&Real) -> Result<Ordering, PredicateRefinement>,
) -> Result<HashMap<SymbolId, &Real>, IntervalBoxError> {
    check_work().map_err(IntervalBoxError::WorkDenied)?;
    let mut radii = HashMap::new();
    for ball in variable_balls {
        check_work().map_err(IntervalBoxError::WorkDenied)?;
        let symbol = ball.symbol;
        match sign(&ball.radius) {
            Ok(Ordering::Less) => {
                check_work().map_err(IntervalBoxError::WorkDenied)?;
                return Err(IntervalBoxError::NegativeVariableRadius { symbol });
            }
            Ok(Ordering::Equal | Ordering::Greater) => {
                if radii.len() == radii.capacity() && !radii.contains_key(&symbol) {
                    radii.try_reserve(1).map_err(box_storage)?;
                }
                radii.insert(symbol, &ball.radius);
            }
            Err(reason) => {
                check_work().map_err(IntervalBoxError::WorkDenied)?;
                return Err(IntervalBoxError::UnknownVariableRadiusSign { symbol, reason });
            }
        }
    }
    Ok(radii)
}

/// Shared table failures yield to the first work denial, even if the
/// allocator triggered cancellation before returning the failure.
fn box_storage(_: TryReserveError) -> IntervalBoxError {
    match check_work() {
        Err(receipt) => IntervalBoxError::WorkDenied(receipt),
        Ok(()) => IntervalBoxError::StorageUnavailable {
            constraint_index: None,
        },
    }
}

/// Validate all Krawczyk radii using only the certified stages of this policy.
fn validate_krawczyk_variable_balls(
    variable_balls: &[VariableBall],
    policy: PredicatePolicy,
) -> Result<HashMap<SymbolId, &Real>, IntervalBoxError> {
    validated_radii(variable_balls, |radius| {
        certified_ordering(compare_reals(
            radius,
            &Real::zero(),
            policy.certified_only(),
        ))
    })
}

/// One independent coordinate per symbol. Quadratic extraction admits
/// only problem symbols, so every retained term has a column here.
struct SystemColumns {
    /// Number of entries in each dense derivative row.
    width: usize,
    /// Omitted for the consecutive IDs assigned in original problem order.
    remapped: Option<HashMap<SymbolId, usize>>,
}

impl SystemColumns {
    /// Reject aliased coordinates before combining positional affine
    /// coefficients with derivatives addressed by symbol.
    fn new(variables: &[crate::model::Variable]) -> Result<Self, KrawczykSystemError> {
        let width = variables.len();
        if variables
            .iter()
            .enumerate()
            .all(|(i, v)| v.symbol.0 as usize == i)
        {
            return Ok(Self {
                width,
                remapped: None,
            });
        }
        let mut indices = HashMap::new();
        indices
            .try_reserve(width)
            .map_err(|_| KrawczykSystemError::StorageUnavailable)?;
        for (repeated_column, variable) in variables.iter().enumerate() {
            let symbol = variable.symbol;
            if let Some(first_column) = indices.insert(symbol, repeated_column) {
                return Err(KrawczykSystemError::DuplicateSymbol {
                    symbol,
                    first_column,
                    repeated_column,
                });
            }
        }
        Ok(Self {
            width,
            remapped: Some(indices),
        })
    }

    /// Locate a retained term in the same problem order as the affine rows.
    fn index(&self, symbol: SymbolId) -> usize {
        self.remapped
            .as_ref()
            .map_or(symbol.0 as usize, |indices| indices[&symbol])
    }
}

/// Evaluate the gradient in variable-column order at prevalidated bindings, counting square terms
/// twice.
fn quadratic_gradient(
    quadratic: &QuadraticResidual,
    columns: &SystemColumns,
    context: &EvaluationContext,
) -> Result<Vec<Real>, TryReserveError> {
    let mut gradient = zero_power_row(columns.width)?;
    for term in quadratic.linear_terms() {
        let column = columns.index(term.symbol);
        gradient[column] = gradient[column].clone() + term.coefficient.clone();
    }
    for term in quadratic.quadratic_terms() {
        let first_column = columns.index(term.first);
        let second_column = columns.index(term.second);
        let first_value = context
            .bindings()
            .get(&term.first)
            .expect("candidate symbol presence checked before gradient construction");
        let second_value = context
            .bindings()
            .get(&term.second)
            .expect("candidate symbol presence checked before gradient construction");
        if term.first == term.second {
            gradient[first_column] = gradient[first_column].clone()
                + term.coefficient.clone() * Real::from(2) * first_value.clone();
        } else {
            gradient[first_column] =
                gradient[first_column].clone() + term.coefficient.clone() * second_value.clone();
            gradient[second_column] =
                gradient[second_column].clone() + term.coefficient.clone() * first_value.clone();
        }
    }
    Ok(gradient)
}

/// Append each |aᵢⱼ| rᵢ rⱼ to the current bound, treating an omitted radius as
/// zero. A zero starting value gives the remainder alone for Krawczyk.
fn add_quadratic_remainder(
    mut radius: Real,
    quadratic: &QuadraticResidual,
    radius_by_symbol: &HashMap<SymbolId, &Real>,
) -> Real {
    for term in quadratic.quadratic_terms() {
        let first_radius = radius_by_symbol
            .get(&term.first)
            .copied()
            .cloned()
            .unwrap_or_else(Real::zero);
        let second_radius = radius_by_symbol
            .get(&term.second)
            .copied()
            .cloned()
            .unwrap_or_else(Real::zero);
        radius += abs_real(&term.coefficient) * first_radius * second_radius;
    }
    radius
}

/// Bound each gradient component’s variation over the box. A square contributes 2|aᵢᵢ|rᵢ to one
/// column.
fn quadratic_derivative_variation(
    quadratic: &QuadraticResidual,
    columns: &SystemColumns,
    radius_by_symbol: &HashMap<SymbolId, &Real>,
) -> Result<Vec<Real>, TryReserveError> {
    let mut variation = zero_power_row(columns.width)?;
    for term in quadratic.quadratic_terms() {
        let coefficient_abs = abs_real(&term.coefficient);
        let first_column = columns.index(term.first);
        let second_column = columns.index(term.second);
        let first_radius = radius_by_symbol
            .get(&term.first)
            .copied()
            .cloned()
            .unwrap_or_else(Real::zero);
        let second_radius = radius_by_symbol
            .get(&term.second)
            .copied()
            .cloned()
            .unwrap_or_else(Real::zero);
        if term.first == term.second {
            variation[first_column] =
                variation[first_column].clone() + coefficient_abs * Real::from(2) * first_radius;
        } else {
            variation[first_column] =
                variation[first_column].clone() + coefficient_abs.clone() * second_radius;
            variation[second_column] =
                variation[second_column].clone() + coefficient_abs * first_radius;
        }
    }
    Ok(variation)
}

/// Accumulate one coordinate of −C f from a row of the inverse center Jacobian and the residual
/// vector.
fn center_displacement(row: &[Real], values: &[MultivariateQuadraticKrawczykResidual]) -> Real {
    let mut value = Real::zero();
    for (coefficient, residual) in row.iter().zip(values) {
        value -= coefficient.clone() * residual.residual.clone();
    }
    value
}

/// Combine nonnegative remainder radii with the absolute weights of one inverse row.
fn weighted_remainder_radius(
    weights: &[Real],
    values: &[MultivariateQuadraticKrawczykResidual],
) -> Real {
    let mut sum = Real::zero();
    for (weight, value) in weights.iter().zip(values) {
        sum += abs_real(weight) * value.remainder_radius.clone();
    }
    sum
}

/// Bound one infinity-norm row sum of I − C J(X) using the absolute inverse and Jacobian
/// variation. An empty variation row represents a constant gradient.
fn contraction_row_bound(inverse_row: &[Real], derivative_variation: &[Vec<Real>]) -> Real {
    // For g(x) = x - C*f(x), C = J(x0)^-1, the derivative is
    // -C*(J(x)-J(x0)). Its infinity-norm row bound is
    // sum_j sum_k |C_ik| * variation_kj. Multiplying by the variable
    // radii again would bound an image displacement, not a contraction
    // factor that can be compared with one.
    let mut bound = Real::zero();
    for (weight, row_variation) in inverse_row.iter().zip(derivative_variation) {
        if row_variation.is_empty() {
            continue;
        }
        let mut row_sum = Real::zero();
        for variation in row_variation {
            row_sum += variation.clone();
        }
        bound += abs_real(weight) * row_sum;
    }
    bound
}

/// Compare the closed image bound first and the strict derivative bound
/// second under the classifier's certified policy. A proved failure of
/// either test suffices. Otherwise retain both unresolved comparisons.
fn quadratic_krawczyk_bounds_status(
    image_radius: &Real,
    radius: &Real,
    numerator: &Real,
    denominator: &Real,
    policy: PredicatePolicy,
) -> QuadraticKrawczykStatus {
    let compare =
        |left: &Real, right: &Real| certified_ordering(compare_reals(left, right, policy));
    let containment = compare(image_radius, radius);
    let contraction = compare(numerator, denominator);
    match (containment, contraction) {
        (Ok(Ordering::Less | Ordering::Equal), Ok(Ordering::Less)) => {
            QuadraticKrawczykStatus::CertifiedUniqueRoot
        }
        (Ok(Ordering::Greater), _) => QuadraticKrawczykStatus::ImageBoundExceedsRadius,
        (_, Ok(Ordering::Equal | Ordering::Greater)) => {
            QuadraticKrawczykStatus::ContractionBoundAtLeastOne
        }
        _ => QuadraticKrawczykStatus::UndecidedBounds {
            containment: containment.err(),
            contraction: contraction.err(),
        },
    }
}

/// Bound Newton displacement and derivative variation at a fully supplied scalar box.
#[allow(clippy::too_many_arguments)]
fn classify_quadratic_krawczyk_row(
    constraint_index: usize,
    symbol: SymbolId,
    candidate: Real,
    radius: Real,
    residual: Real,
    derivative: Real,
    quadratic_coefficient: &Real,
    policy: PredicatePolicy,
) -> QuadraticKrawczykRow {
    let policy = policy.certified_only();
    let derivative_abs = abs_real(&derivative);
    if compare_reals(&derivative_abs, &Real::zero(), policy).value() == Some(Ordering::Equal) {
        return quadratic_krawczyk_row_with_values(
            constraint_index,
            symbol,
            candidate,
            radius,
            residual,
            derivative,
            QuadraticKrawczykStatus::ZeroDerivative,
        );
    }
    let step = match (-residual.clone() / derivative.clone()).ok() {
        Some(value) => value,
        None => {
            return classify_quadratic_krawczyk_row_policy_fallback(
                constraint_index,
                symbol,
                candidate,
                radius,
                residual,
                derivative,
                quadratic_coefficient,
                policy,
            );
        }
    };
    let step_abs = abs_real(&step);
    let quadratic_abs = abs_real(quadratic_coefficient);

    let contraction_numerator = quadratic_abs.clone() * Real::from(2) * radius.clone();
    let contraction_denominator = derivative_abs;
    let remainder_radius =
        match (contraction_numerator.clone() * radius.clone() / &contraction_denominator).ok() {
            Some(value) => value,
            None => {
                return classify_quadratic_krawczyk_row_policy_fallback(
                    constraint_index,
                    symbol,
                    candidate,
                    radius,
                    residual,
                    derivative,
                    quadratic_coefficient,
                    policy,
                );
            }
        };
    let image_radius = step_abs + remainder_radius.clone();
    let status = quadratic_krawczyk_bounds_status(
        &image_radius,
        &radius,
        &contraction_numerator,
        &contraction_denominator,
        policy,
    );

    QuadraticKrawczykRow {
        constraint_index,
        symbol: Some(symbol),
        candidate: Some(candidate),
        radius: Some(radius),
        residual: Some(residual),
        derivative: Some(derivative),
        step: Some(step),
        remainder_radius: Some(remainder_radius),
        contraction_numerator: Some(contraction_numerator),
        contraction_denominator: Some(contraction_denominator),
        status,
    }
}

/// Retry a failed structural division after proving the derivative sign with the certified policy.
#[allow(clippy::too_many_arguments)]
#[cold]
fn classify_quadratic_krawczyk_row_policy_fallback(
    constraint_index: usize,
    symbol: SymbolId,
    candidate: Real,
    radius: Real,
    residual: Real,
    derivative: Real,
    quadratic_coefficient: &Real,
    policy: PredicatePolicy,
) -> QuadraticKrawczykRow {
    let inverse = match compare_reals(&derivative, &Real::zero(), policy) {
        PredicateOutcome::Decided {
            value: Ordering::Equal,
            ..
        } => Err(QuadraticKrawczykStatus::ZeroDerivative),
        PredicateOutcome::Decided { value, .. } => derivative
            .inverse_ref_assuming_nonzero()
            .map(|reciprocal| (value, reciprocal))
            .map_err(QuadraticKrawczykStatus::ReciprocalFailed),
        PredicateOutcome::Unknown { needed, stage } => Err(
            QuadraticKrawczykStatus::UndecidedDerivative(PredicateRefinement { needed, stage }),
        ),
    };
    let (order, derivative_reciprocal) = match inverse {
        Ok(pair) => pair,
        Err(status) => {
            return quadratic_krawczyk_row_with_values(
                constraint_index,
                symbol,
                candidate,
                radius,
                residual,
                derivative,
                status,
            );
        }
    };
    let derivative_abs = if order == Ordering::Less {
        -derivative.clone()
    } else {
        derivative.clone()
    };
    let step = -residual.clone() * &derivative_reciprocal;
    let step_abs = abs_real(&step);
    let contraction_numerator = abs_real(quadratic_coefficient) * Real::from(2) * radius.clone();
    let remainder_radius =
        contraction_numerator.clone() * radius.clone() * abs_real(&derivative_reciprocal);
    let image_radius = step_abs + remainder_radius.clone();
    let status = quadratic_krawczyk_bounds_status(
        &image_radius,
        &radius,
        &contraction_numerator,
        &derivative_abs,
        policy,
    );

    QuadraticKrawczykRow {
        constraint_index,
        symbol: Some(symbol),
        candidate: Some(candidate),
        radius: Some(radius),
        residual: Some(residual),
        derivative: Some(derivative),
        step: Some(step),
        remainder_radius: Some(remainder_radius),
        contraction_numerator: Some(contraction_numerator),
        contraction_denominator: Some(derivative_abs),
        status,
    }
}

/// Start a source diagnostic with its actual index and no computed geometry.
fn quadratic_krawczyk_empty_row(
    constraint_index: usize,
    status: QuadraticKrawczykStatus,
) -> QuadraticKrawczykRow {
    QuadraticKrawczykRow {
        constraint_index,
        symbol: None,
        candidate: None,
        radius: None,
        residual: None,
        derivative: None,
        step: None,
        remainder_radius: None,
        contraction_numerator: None,
        contraction_denominator: None,
        status,
    }
}

/// Preserve the evaluated point and box inputs when constructing a Newton step fails.
fn quadratic_krawczyk_row_with_values(
    constraint_index: usize,
    symbol: SymbolId,
    candidate: Real,
    radius: Real,
    residual: Real,
    derivative: Real,
    status: QuadraticKrawczykStatus,
) -> QuadraticKrawczykRow {
    QuadraticKrawczykRow {
        constraint_index,
        symbol: Some(symbol),
        candidate: Some(candidate),
        radius: Some(radius),
        residual: Some(residual),
        derivative: Some(derivative),
        step: None,
        remainder_radius: None,
        contraction_numerator: None,
        contraction_denominator: None,
        status,
    }
}

/// Solve the square center system in place, returning the owned displacement vector.
fn solve_exact_linear_system(
    mut matrix: Vec<Vec<Real>>,
    mut rhs: Vec<Real>,
    policy: PredicatePolicy,
) -> Result<Vec<Real>, KrawczykSystemError> {
    gauss_jordan::<true>(&mut matrix, &mut rhs, policy)?;
    Ok(rhs)
}

/// Reduce the square matrix augmented by the identity once. Extract the
/// inverse only after every column has been certified and normalized.
fn invert_exact_matrix(
    mut matrix: Vec<Vec<Real>>,
    policy: PredicatePolicy,
) -> Result<Vec<Vec<Real>>, KrawczykSystemError> {
    let n = matrix.len();
    // Reduce [A | I] once, preserving the same certified pivot rules as a
    // single solve. Repeating the elimination for each column costs O(n^4).
    for (row_index, row) in matrix.iter_mut().enumerate() {
        check_work().map_err(KrawczykSystemError::WorkDenied)?;
        row.try_reserve_exact(n)
            .map_err(|_| KrawczykSystemError::StorageUnavailable)?;
        row.extend((0..n).map(|column| {
            if row_index == column {
                Real::one()
            } else {
                Real::zero()
            }
        }));
    }
    gauss_jordan::<false>(&mut matrix, &mut [], policy)?;
    for row in &mut matrix {
        let mut inverse = reserved_row(n).map_err(|_| KrawczykSystemError::StorageUnavailable)?;
        inverse.extend(row.drain(n..));
        *row = inverse;
    }
    Ok(matrix)
}

// A scalar RHS stays separate for the affine solve; inverse columns live in
// the augmented matrix. The const flag removes dummy-RHS work from inversion.
// Keep this large kernel out of the proof-report callers' instruction streams.
/// Choose the first certified nonzero pivot per column, swap rows, normalize and eliminate. The
/// caller supplies a square matrix with a separate right-hand side or an augmented matrix.
/// Skip an unresolved candidate only during pivot search. An unresolved elimination
/// factor participates in the exact row update. Failure may leave partial reductions.
#[inline(never)]
fn gauss_jordan<const SCALAR_RHS: bool>(
    matrix: &mut [Vec<Real>],
    rhs: &mut [Real],
    policy: PredicatePolicy,
) -> Result<(), KrawczykSystemError> {
    let policy = policy.certified_only();
    let n = matrix.len();
    debug_assert!(!SCALAR_RHS || rhs.len() == n);
    for pivot in 0..n {
        check_work().map_err(KrawczykSystemError::WorkDenied)?;
        let mut first_unknown = None;
        let pivot_row = (pivot..n).find(|&row| {
            match compare_reals(&matrix[row][pivot], &Real::zero(), policy) {
                PredicateOutcome::Decided { value, .. } => value != Ordering::Equal,
                PredicateOutcome::Unknown { needed, stage } => {
                    first_unknown.get_or_insert(KrawczykSystemError::UndecidedPivot {
                        pivot,
                        row,
                        reason: PredicateRefinement { needed, stage },
                    });
                    false
                }
            }
        });
        let Some(pivot_row) = pivot_row else {
            return Err(first_unknown.unwrap_or(KrawczykSystemError::Singular { pivot }));
        };
        let division_failed = |source| KrawczykSystemError::DivisionFailed { pivot, source };
        if pivot_row != pivot {
            matrix.swap(pivot_row, pivot);
            if SCALAR_RHS {
                rhs.swap(pivot_row, pivot);
            }
        }

        let pivot_value = matrix[pivot][pivot].clone();
        match matrix[pivot][pivot].clone() / pivot_value.clone() {
            Ok(normalized_pivot) => {
                matrix[pivot][pivot] = normalized_pivot;
                for value in matrix[pivot].iter_mut().skip(pivot + 1) {
                    *value = (value.clone() / pivot_value.clone()).map_err(division_failed)?;
                }
                if SCALAR_RHS {
                    rhs[pivot] = (rhs[pivot].clone() / pivot_value).map_err(division_failed)?;
                }
            }
            Err(_) => {
                let pivot_reciprocal = pivot_value
                    .inverse_ref_assuming_nonzero()
                    .map_err(division_failed)?;
                for value in matrix[pivot].iter_mut().skip(pivot) {
                    *value = value.clone() * &pivot_reciprocal;
                }
                if SCALAR_RHS {
                    rhs[pivot] = rhs[pivot].clone() * pivot_reciprocal;
                }
            }
        }
        let (above, rest) = matrix.split_at_mut(pivot);
        let (normalized, below) = rest.split_first_mut().expect("pivot is a matrix row");
        let pivot_tail = &normalized[pivot..];
        let pivot_rhs = if SCALAR_RHS {
            rhs[pivot].clone()
        } else {
            Real::zero()
        };

        let targets = above.iter_mut().enumerate().chain((pivot + 1..).zip(below));
        for (row, target) in targets {
            check_work().map_err(KrawczykSystemError::WorkDenied)?;
            let factor = target[pivot].clone();
            if compare_reals(&factor, &Real::zero(), policy).value() == Some(Ordering::Equal) {
                continue;
            }
            for (value, pivot_value) in target.iter_mut().skip(pivot).zip(pivot_tail) {
                *value = value.clone() - factor.clone() * pivot_value.clone();
            }
            if SCALAR_RHS {
                rhs[row] = rhs[row].clone() - factor * pivot_rhs.clone();
            }
        }
    }
    check_work().map_err(KrawczykSystemError::WorkDenied)
}

/// Attach the affine-system dimensions and completed variable steps to the terminal status.
fn affine_krawczyk_report(
    status: AffineKrawczykStatus,
    variable_count: usize,
    equality_rows: usize,
    steps: Vec<AffineKrawczykVariableStep>,
) -> AffineKrawczykReport {
    if let Err(receipt) = check_work() {
        return AffineKrawczykReport::denied(receipt, variable_count, equality_rows);
    }
    AffineKrawczykReport {
        status,
        variable_count,
        equality_rows,
        steps,
    }
}

/// Retain computed residual bounds and completed coordinate checks together with the system
/// dimensions and terminal status.
fn multivariate_quadratic_krawczyk_report(
    status: MultivariateQuadraticKrawczykStatus,
    variable_count: usize,
    equality_rows: usize,
    residuals: Vec<MultivariateQuadraticKrawczykResidual>,
    variables: Vec<MultivariateQuadraticKrawczykVariable>,
) -> MultivariateQuadraticKrawczykReport {
    if let Err(receipt) = check_work() {
        return MultivariateQuadraticKrawczykReport::denied(receipt, variable_count, equality_rows);
    }
    MultivariateQuadraticKrawczykReport {
        status,
        variable_count,
        equality_rows,
        residuals,
        variables,
    }
}

/// Reuse the scalar or its negation for a known structural sign, otherwise retain its exact
/// absolute value.
fn abs_real(value: &Real) -> Real {
    match value.structural_facts().sign {
        Some(RealSign::Negative) => -value.clone(),
        Some(RealSign::Zero | RealSign::Positive) => value.clone(),
        None => value.abs(),
    }
}

/// Independent linear-system identities, nonlinear contraction bounds and singular-pivot cases.
#[cfg(test)]
mod tests {
    use super::*;

    /// Pin the expression tree separately from the sign verdict. Distinct
    /// permutations of this sum are equal in value but structurally distinct.
    /// The extra square has a fixed coordinate and contributes zero.
    #[test]
    fn multivariate_interval_radius_follows_symbol_order() {
        use crate::{Constraint, Expr, Problem, context_from_problem};
        let mut problem = Problem::default();
        let [x, y, z, t, w] = ["x", "y", "z", "t", "w"]
            .map(|name| SymbolId::from(problem.add_variable(name, Real::zero())));
        let var = Expr::anonymous_symbol;
        problem.add_constraint(Constraint::equality(
            "shuffled",
            var(t) + var(x) + var(z) + var(y) + var(w).powi(2),
        ));
        let analysis = problem.analyze();
        let context = context_from_problem(&problem);
        let radii = [
            Real::pi(),
            Real::e(),
            Real::from(2).sqrt().unwrap(),
            Real::from(3).sqrt().unwrap(),
        ];
        let [a, b, c, d] = &radii;
        let expected = a + b + c + d;
        assert_ne!(expected, d + c + b + a);
        for pairs in [
            [(x, a), (z, c), (t, d), (y, b)],
            [(t, d), (y, b), (z, c), (x, a)],
        ] {
            let table = HashMap::from(pairs);
            let radius = multivariate_quadratic_radius(&analysis, 0, &context, &table)
                .unwrap()
                .unwrap();
            assert_eq!(radius, expected);
        }
    }

    /// For 2x + xy + x² at (2, −3), the gradient is (3, 2).
    /// Box radii (1, 2) give the bound 3 + 4 + 2 + 1 = 10.
    /// A canceled term needs no binding for this radius calculation.
    /// Replaying the center can still require the original source bindings.
    #[test]
    fn multivariate_interval_radius_ignores_cancelled_dependencies() {
        use crate::{Constraint, Expr, Problem};
        for extra in [0, 1, 3, 4, 12] {
            let mut p = Problem::default();
            let x = SymbolId::from(p.add_variable("x", Real::from(2)));
            let y = SymbolId::from(p.add_variable("y", Real::from(-3)));
            let var = Expr::anonymous_symbol;
            let mut row = Expr::int(2) * var(x) + var(y) * var(x) + var(x).powi(2);
            for j in 0..extra {
                let z = SymbolId::from(p.add_variable(format!("z{j}"), Real::zero()));
                row = row + (var(z) - var(z));
            }
            p.add_constraint(Constraint::equality("mixed", row));
            let mut context = EvaluationContext::default();
            context.bind(x, Real::from(2));
            context.bind(y, Real::from(-3));
            let analysis = p.analyze();
            assert_eq!(
                analysis.constraints()[0].residual.dependencies.len(),
                extra + 2
            );
            let b = [
                VariableBall {
                    symbol: y,
                    radius: Real::from(2),
                },
                VariableBall {
                    symbol: x,
                    radius: Real::one(),
                },
            ];
            let table = validate_variable_balls(&b).unwrap();
            assert_eq!(
                multivariate_quadratic_radius(&analysis, 0, &context, &table),
                Ok(Some(Real::from(10)))
            );
            #[cfg(feature = "dispatch-trace")]
            for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
                use hyperreal::dispatch_trace;
                let ctx = crate::context_from_problem(&p);
                dispatch_trace::reset();
                let report = dispatch_trace::with_recording(|| {
                    certify_multivariate_quadratic_interval_candidate(&analysis, &ctx, &b, policy)
                })
                .unwrap();
                let trace = dispatch_trace::take_trace();
                assert!(matches!(
                    report.rows[0].status,
                    crate::CertifiedCandidateStatus::MixedBallSigns {
                        certainty: hyperlimit::Certainty::Filtered
                    }
                ));
                for (layer, operation, path, count) in [
                    ("hyperlimit", "compare_reals", "exact-rational", 3),
                    ("real", "add", "same-symbolic-basis", 4),
                    ("real", "constructor", "zero", 4),
                ] {
                    let observed = trace
                        .dispatch
                        .iter()
                        .find(|e| (e.layer, e.operation, e.path) == (layer, operation, path));
                    assert_eq!(observed.map(|e| e.count), Some(count));
                }
            }
        }
    }

    /// Check inverses and scalar solves by exact rational multiplication against the identity and original right-hand side.
    #[test]
    fn joint_inverse_and_scalar_solve_satisfy_independent_rational_identities() {
        use num::{BigInt, BigRational};

        let to_real = |q: &BigRational| {
            Real::new(
                Rational::from_bigint_fraction(q.numer().clone(), q.denom().to_biguint().unwrap())
                    .unwrap(),
            )
        };
        let to_rational = |value: &Real| {
            let q = value.exact_rational_normal_form().unwrap();
            let numerator = BigInt::from(q.numerator().clone());
            BigRational::new(
                if q.is_negative() {
                    -numerator
                } else {
                    numerator
                },
                BigInt::from(q.denominator().clone()),
            )
        };
        for n in [0, 1, 2, 3, 4, 6, 8] {
            for family in 0..4 {
                for seed in 0..7 {
                    let q = (0..n)
                        .map(|i| {
                            (0..n)
                                .map(|j| {
                                    let (numerator, denominator) = match family {
                                        0 => (
                                            ((i * 17 + j * 13 + seed * 7) % 11) as i64 - 5,
                                            1 + (i * 3 + j * 5 + seed) % 7,
                                        ),
                                        1 => (1, i + j + n + seed + 1),
                                        2 => (if i == j { (i + seed + 1) as i64 } else { 0 }, 1),
                                        _ => (
                                            if j == (i + 1) % n {
                                                (i + seed + 1) as i64
                                            } else {
                                                0
                                            },
                                            seed + 1,
                                        ),
                                    };
                                    let mut entry = BigRational::new(
                                        BigInt::from(numerator),
                                        BigInt::from(denominator),
                                    );
                                    if family == 0 && i == j {
                                        entry += BigRational::from_integer(BigInt::from(
                                            6 * n + seed + 1,
                                        ));
                                    }
                                    entry
                                })
                                .collect::<Vec<_>>()
                        })
                        .collect::<Vec<_>>();
                    let matrix = q
                        .iter()
                        .map(|row| row.iter().map(&to_real).collect())
                        .collect::<Vec<_>>();
                    let inverse = invert_exact_matrix(matrix.clone(), PredicatePolicy::STRICT)
                        .unwrap()
                        .iter()
                        .map(|row| row.iter().map(&to_rational).collect::<Vec<_>>())
                        .collect::<Vec<_>>();
                    for i in 0..n {
                        for j in 0..n {
                            let left: BigRational = (0..n).map(|k| &q[i][k] * &inverse[k][j]).sum();
                            let right: BigRational =
                                (0..n).map(|k| &inverse[i][k] * &q[k][j]).sum();
                            let expected =
                                BigRational::from_integer(BigInt::from(u8::from(i == j)));
                            assert_eq!(left, expected, "A*C: n={n}, family={family}, seed={seed}");
                            assert_eq!(right, expected, "C*A: n={n}, family={family}, seed={seed}");
                        }
                    }
                    let rhs = q
                        .iter()
                        .map(|row| {
                            let value: BigRational = row
                                .iter()
                                .enumerate()
                                .map(|(i, entry)| {
                                    entry * BigRational::from_integer(BigInt::from(i + 1))
                                })
                                .sum();
                            to_real(&value)
                        })
                        .collect();
                    let solved =
                        solve_exact_linear_system(matrix, rhs, PredicatePolicy::STRICT).unwrap();
                    for (i, value) in solved.iter().enumerate() {
                        assert_eq!(
                            to_rational(value),
                            BigRational::from_integer(BigInt::from(i + 1))
                        );
                    }
                }
            }
        }
    }

    /// Check algebraic pivots and the index at which a certified elimination fails.
    #[test]
    fn joint_inverse_preserves_algebraic_pivots_and_partial_decisions() {
        let root = Real::from(2).sqrt().unwrap();
        let matrix = vec![
            vec![root.clone(), Real::one()],
            vec![Real::one(), root.clone()],
        ];
        let inverse = invert_exact_matrix(matrix, PredicatePolicy::STRICT).unwrap();
        let expected = [vec![root.clone(), -Real::one()], vec![-Real::one(), root]];
        for (row, wanted) in inverse.iter().zip(&expected) {
            for (value, expected) in row.iter().zip(wanted) {
                assert_eq!(
                    compare_reals(value, expected, PredicatePolicy::STRICT).value(),
                    Some(Ordering::Equal)
                );
            }
        }

        let positive = crate::test_support::exact_normal_positive();
        let inverse = invert_exact_matrix(
            vec![
                vec![Real::zero(), positive],
                vec![Real::one(), Real::zero()],
            ],
            PredicatePolicy::STRICT,
        )
        .unwrap();
        assert_eq!(inverse[0], vec![Real::zero(), Real::one()]);
        assert_eq!(inverse[1][1], Real::zero());
        assert_eq!(
            compare_reals(
                &inverse[1][0],
                &Real::from(2).powi_i64(3000).unwrap(),
                PredicatePolicy::STRICT
            )
            .value(),
            Some(Ordering::Equal)
        );

        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            assert_eq!(
                invert_exact_matrix(vec![vec![Real::zero()]], policy),
                Err(KrawczykSystemError::Singular { pivot: 0 })
            );
            assert_eq!(
                invert_exact_matrix(vec![vec![Real::one(); 2]; 2], policy),
                Err(KrawczykSystemError::Singular { pivot: 1 })
            );
            let unresolved = crate::test_support::terminal_zero();
            assert_eq!(
                invert_exact_matrix(vec![vec![unresolved.clone()]], policy),
                Err(KrawczykSystemError::UndecidedPivot {
                    pivot: 0,
                    row: 0,
                    reason: hyperlimit::PredicateRefinement {
                        needed: hyperlimit::RefinementNeed::RealRefinement,
                        stage: hyperlimit::Escalation::Undecided
                    }
                })
            );
            assert_eq!(
                invert_exact_matrix(
                    vec![
                        vec![Real::one(), Real::zero()],
                        vec![Real::zero(), unresolved]
                    ],
                    policy
                ),
                Err(KrawczykSystemError::UndecidedPivot {
                    pivot: 1,
                    row: 1,
                    reason: hyperlimit::PredicateRefinement {
                        needed: hyperlimit::RefinementNeed::RealRefinement,
                        stage: hyperlimit::Escalation::Undecided
                    }
                })
            );
        }
    }

    /// The second row supplies a unit pivot. The first coefficient must
    /// still enter the elimination even if a terminal could round it to zero.
    #[test]
    fn joint_inverse_skips_an_open_pivot_but_keeps_its_factor() {
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let h = crate::test_support::terminal_zero() + Real::from(2).powi_i64(-2048).unwrap();
            let matrix = vec![
                vec![h.clone(), Real::one()],
                vec![Real::one(), Real::zero()],
            ];
            let inverse = invert_exact_matrix(matrix.clone(), policy).unwrap();
            let solution =
                solve_exact_linear_system(matrix, vec![Real::zero(), Real::one()], policy).unwrap();
            let expected = vec![Real::one(), -h];
            assert_eq!(inverse[1], expected);
            assert_eq!(solution, expected);
        }
    }

    /// Apply the square-system certifier to x(x + a) with the supplied center and radius.
    fn scalar_quadratic_box(
        linear: Real,
        center: Real,
        radius: Real,
    ) -> MultivariateQuadraticKrawczykReport {
        use crate::{Constraint, Expr, Problem, context_from_problem};
        let x = Expr::symbol(SymbolId(0), "x");
        let mut problem = Problem::default();
        problem.add_variable("x", center);
        problem.add_constraint(Constraint::equality(
            "x*(x+a)",
            x.clone().powi(2) + Expr::real(linear) * x,
        ));
        certify_multivariate_quadratic_krawczyk_box(
            &problem.analyze(),
            &context_from_problem(&problem),
            &[VariableBall {
                symbol: SymbolId(0),
                radius,
            }],
            PredicatePolicy::STRICT,
        )
    }

    /// A quarter-width box around zero contains both roots and fails the dimensionless contraction test.
    #[test]
    fn multivariate_krawczyk_rejects_two_roots_in_small_box() {
        let quarter = (Real::one() / Real::from(4)).unwrap();
        // Both 0 and -1/4 are roots in this closed box. Its image is contained,
        // but the derivative operator has norm two, not the radius-weighted 1/2.
        let report = scalar_quadratic_box(quarter.clone(), Real::zero(), quarter);
        assert_eq!(
            report.status(),
            MultivariateQuadraticKrawczykStatus::ContractionBoundAtLeastOne {
                symbol: SymbolId(0)
            },
        );
    }

    /// Compare the enclosing image and strict contraction as the roots and box scale together.
    #[test]
    fn multivariate_krawczyk_contraction_is_dimensionless_across_scales() {
        for numerator in [-64, -16, -4, -1, 1, 4, 16, 64] {
            let a = (Real::from(numerator) / Real::from(4)).unwrap();
            let magnitude = abs_real(&a);
            for center in [Real::zero(), -a.clone()] {
                for radius_numerator in [0, 1, 2, 4, 8] {
                    let radius =
                        (&magnitude * Real::from(radius_numerator) / Real::from(4)).unwrap();
                    let report = scalar_quadratic_box(a.clone(), center.clone(), radius);
                    match radius_numerator {
                        0 | 1 => {
                            assert_eq!(
                                report.status(),
                                MultivariateQuadraticKrawczykStatus::CertifiedUniqueRoot
                            );
                            assert_eq!(report.variables()[0].step, Real::zero());
                            assert_eq!(
                                report.variables()[0].contraction_bound,
                                (Real::from(radius_numerator) / Real::from(2)).unwrap(),
                            );
                        }
                        2 | 4 => assert_eq!(
                            report.status(),
                            MultivariateQuadraticKrawczykStatus::ContractionBoundAtLeastOne {
                                symbol: SymbolId(0)
                            }
                        ),
                        8 => assert_eq!(
                            report.status(),
                            MultivariateQuadraticKrawczykStatus::ImageBoundExceedsRadius {
                                symbol: SymbolId(0)
                            }
                        ),
                        _ => unreachable!(),
                    }
                }
            }
        }
    }

    /// Check both exact contraction row sums and both image radii for a coupled two-variable box.
    #[test]
    fn multivariate_krawczyk_coupled_unequal_radii_match_exact_operator_norm() {
        use crate::{Constraint, Expr, Problem, context_from_problem};
        let x = Expr::symbol(SymbolId(0), "x");
        let y = Expr::symbol(SymbolId(1), "y");
        let mut problem = Problem::default();
        problem.add_variable("x", Real::zero());
        problem.add_variable("y", Real::zero());
        problem.add_constraint(Constraint::equality(
            "2x+y+x^2+2xy",
            Expr::int(2) * x.clone()
                + y.clone()
                + x.clone().powi(2)
                + Expr::int(2) * x.clone() * y.clone(),
        ));
        problem.add_constraint(Constraint::equality(
            "x+3y-3x^2+y^2",
            x.clone() + Expr::int(3) * y.clone() - Expr::int(3) * x.powi(2) + y.powi(2),
        ));
        let fraction = |n, d| Real::new(Rational::fraction(n, d).unwrap());
        let report = certify_multivariate_quadratic_krawczyk_box(
            &problem.analyze(),
            &context_from_problem(&problem),
            &[
                VariableBall {
                    symbol: SymbolId(0),
                    radius: fraction(1, 100),
                },
                VariableBall {
                    symbol: SymbolId(1),
                    radius: fraction(1, 10),
                },
            ],
            PredicatePolicy::STRICT,
        );
        assert_eq!(
            report.status(),
            MultivariateQuadraticKrawczykStatus::CertifiedUniqueRoot
        );
        // C = [[3,-1],[-1,2]]/5, V = [[22,2],[6,20]]/100.
        // These constants are the row sums of |C|*V, without radius scaling.
        assert_eq!(report.variables()[0].contraction_bound, fraction(49, 250));
        assert_eq!(report.variables()[1].contraction_bound, fraction(19, 125));
        assert_eq!(report.variables()[0].image_radius, fraction(83, 25000));
        assert_eq!(report.variables()[1].image_radius, fraction(227, 50000));
    }

    /// Exercise quadratic division and elimination at an algebraic pivot with a certified nonzero sign.
    #[test]
    fn krawczyk_divisions_reuse_policy_certified_nonzero_evidence() {
        let derivative = crate::test_support::exact_normal_positive();
        let half = (Real::from(1) / Real::from(2)).unwrap();
        let half_scaled_derivative = derivative.clone() * &half;

        let row = classify_quadratic_krawczyk_row(
            0,
            SymbolId(0),
            Real::zero(),
            Real::one(),
            -(derivative.clone() * &half),
            derivative.clone(),
            &Real::zero(),
            PredicatePolicy::STRICT,
        );
        assert_eq!(row.status, QuadraticKrawczykStatus::CertifiedUniqueRoot);
        assert_eq!(
            row.step.as_ref().and_then(Real::exact_rational_normal_form),
            half.exact_rational()
        );

        let matrix = vec![vec![derivative.clone()]];
        let rhs = vec![half_scaled_derivative];
        let solution = solve_exact_linear_system(matrix, rhs, PredicatePolicy::STRICT)
            .expect("the policy-certified pivot should normalize exactly");
        assert_eq!(
            solution[0].exact_rational_normal_form(),
            half.exact_rational()
        );

        let unresolved = crate::test_support::terminal_zero();
        let unresolved_row = classify_quadratic_krawczyk_row(
            0,
            SymbolId(0),
            Real::zero(),
            Real::one(),
            unresolved.clone(),
            unresolved.clone(),
            &Real::zero(),
            PredicatePolicy::STRICT,
        );
        assert_eq!(
            unresolved_row.status,
            QuadraticKrawczykStatus::UndecidedDerivative(PredicateRefinement {
                needed: hyperlimit::RefinementNeed::RealRefinement,
                stage: hyperlimit::Escalation::Undecided
            })
        );
        assert_eq!(
            solve_exact_linear_system(
                vec![vec![unresolved]],
                vec![Real::one()],
                PredicatePolicy::STRICT,
            ),
            Err(KrawczykSystemError::UndecidedPivot {
                pivot: 0,
                row: 0,
                reason: hyperlimit::PredicateRefinement {
                    needed: hyperlimit::RefinementNeed::RealRefinement,
                    stage: hyperlimit::Escalation::Undecided
                }
            })
        );
    }
}
