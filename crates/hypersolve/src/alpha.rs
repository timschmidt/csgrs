//! Per-row Newton basin certificates for retained univariate quadratic equalities.
//!
//! At a regular center the test compares eight times the absolute residual times
//! the absolute quadratic coefficient with the squared derivative. A successful
//! bound certifies Newton convergence for that row. Different rows may converge
//! to different roots. All comparisons require certified decisions.

use std::cmp::Ordering;

use hyperlimit::{PredicatePolicy, compare_reals};
use hyperreal::Real;

use crate::analysis::ProblemAnalysis;
use crate::eval::EvaluationContext;
use crate::model::ConstraintKind;
use crate::symbolic::SymbolId;
use crate::work_budget::{BudgetExceeded, check_work};

/// Result of an alpha-theory proof attempt for one quadratic row.
#[derive(Clone, Debug, PartialEq)]
pub struct UnivariateQuadraticAlphaRow {
    /// Source constraint index in the problem.
    pub constraint_index: usize,
    /// Constraint name copied for diagnostics.
    pub name: String,
    /// Solver symbol used by the quadratic form.
    pub symbol: SymbolId,
    /// Exact residual at the supplied center, absent for an unbound symbol.
    pub residual: Option<Real>,
    /// Signed derivative `2*a*x + b` at the supplied center, absent for an unbound symbol.
    pub derivative: Option<Real>,
    /// Exact numerator `|f(x)|*|a|` of the conservative alpha bound.
    pub alpha_numerator: Option<Real>,
    /// Exact denominator `|f'(x)|^2` of the conservative alpha bound.
    pub alpha_denominator: Option<Real>,
    /// Proof status for this row.
    pub status: UnivariateQuadraticAlphaStatus,
}

/// Status for a univariate quadratic alpha proof.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum UnivariateQuadraticAlphaStatus {
    /// The candidate is already an exact simple root of this row.
    ExactSimpleRoot,
    /// The exact sufficient test `8*|f(x)|*|a| <= |f'(x)|^2` succeeded.
    ///
    /// This uses the conservative alpha threshold `1/8`, which is below
    /// Smale's common alpha constant `(13 - 3*sqrt(17))/4`. Keeping the bound
    /// rational avoids introducing a square-root comparison solely for the
    /// certificate threshold.
    CertifiedSmaleAlphaBound,
    /// The candidate is an exact multiple root, so Newton uniqueness from a
    /// nonzero derivative is not available.
    ExactMultipleRoot,
    /// Both the residual and derivative vanish and the quadratic coefficient is zero.
    /// The retained polynomial vanishes everywhere.
    IdenticallyZeroPolynomial,
    /// The derivative is certified zero while the residual is not.
    ZeroDerivative,
    /// Exact replay could not bind the row's symbol.
    UnboundCandidateSymbol {
        /// Missing symbol.
        symbol: SymbolId,
    },
    /// A sign or ordering needed by the proof was not decidable under policy.
    Undecided,
    /// The alpha sufficient condition was exactly checked and failed.
    BoundFailed,
}

impl UnivariateQuadraticAlphaStatus {
    /// Returns whether this status is a proof-producing acceptance.
    pub const fn is_certified(&self) -> bool {
        matches!(self, Self::ExactSimpleRoot | Self::CertifiedSmaleAlphaBound)
    }
}

/// Report for alpha-theory checks over univariate quadratic rows.
#[derive(Clone, Debug, PartialEq)]
pub struct UnivariateQuadraticAlphaReport {
    /// Active equalities with a retained univariate quadratic form in source order.
    rows: Vec<UnivariateQuadraticAlphaRow>,
}

impl UnivariateQuadraticAlphaReport {
    /// Borrow the complete row list. Use its length for the number examined.
    /// The report keeps ownership so a caller cannot discard failed rows.
    ///
    /// ```compile_fail,E0616
    /// fn remove_rows(mut report: hypersolve::UnivariateQuadraticAlphaReport) {
    ///     report.rows.clear();
    /// }
    /// ```
    pub fn rows(&self) -> &[UnivariateQuadraticAlphaRow] {
        &self.rows
    }

    /// Count simple roots and successful alpha bounds in one pass over the examined rows.
    pub fn certified_rows(&self) -> usize {
        self.rows
            .iter()
            .filter(|row| row.status.is_certified())
            .count()
    }

    /// Require a nonempty list and a proof for each examined row.
    /// Different rows may certify different roots of the same variable.
    pub fn all_examined_rows_certified(&self) -> bool {
        !self.rows.is_empty() && self.rows.iter().all(|row| row.status.is_certified())
    }
}

/// Certify univariate quadratic equality rows using an exact alpha
/// sufficient condition.
///
/// For `f(x) = a*x^2 + b*x + c`, Smale-style alpha theory reduces to the exact
/// scalar quantity `alpha = |f(x)|*|a| / |f'(x)|^2` when `f'(x) != 0`. This
/// helper proves the conservative condition `alpha <= 1/8` by checking
/// `8*|f(x)|*|a| <= |f'(x)|^2` with `hyperlimit`'s exact `Real` comparison
/// policy, with approximate terminals disabled. An exact simple root also
/// qualifies. The report skips inactive rows, non-equalities and rows without
/// a retained univariate quadratic form. Check the original system separately.
///
/// An already denied scope stops the call before examination. Cancellation
/// and exhaustion are polled between rows and before publication. An error
/// returns the original receipt and discards all partial results. Polls
/// neither charge arithmetic units nor interrupt individual scalar calls.
pub fn certify_univariate_quadratic_alpha(
    analysis: &ProblemAnalysis<'_>,
    context: &EvaluationContext,
    policy: PredicatePolicy,
) -> Result<UnivariateQuadraticAlphaReport, BudgetExceeded> {
    check_work()?;
    // The cached form count includes inequalities. Reserve it only when
    // every constraint is an equality, so skipped rows never inflate storage.
    let mut rows = if analysis
        .problem()
        .constraints
        .iter()
        .all(|row| row.kind == ConstraintKind::Equality)
    {
        Vec::with_capacity(analysis.facts().univariate_quadratic_form_active_rows)
    } else {
        Vec::new()
    };

    for (constraint_index, constraint) in analysis.problem().constraints.iter().enumerate() {
        check_work()?;
        if !constraint.active || constraint.kind != ConstraintKind::Equality {
            continue;
        }
        let Some(quadratic) = &analysis.univariate_quadratic_residuals()[constraint_index] else {
            continue;
        };
        let Some(candidate) = context.bindings().get(&quadratic.symbol()) else {
            rows.push(UnivariateQuadraticAlphaRow {
                constraint_index,
                name: constraint.name.clone(),
                symbol: quadratic.symbol(),
                residual: None,
                derivative: None,
                alpha_numerator: None,
                alpha_denominator: None,
                status: UnivariateQuadraticAlphaStatus::UnboundCandidateSymbol {
                    symbol: quadratic.symbol(),
                },
            });
            continue;
        };

        let residual = quadratic
            .eval_real(analysis.problem().variables.as_slice(), context.bindings())
            .expect("retained quadratic symbol and candidate binding were checked");
        let derivative = quadratic.quadratic().clone() * Real::from(2) * candidate.clone()
            + quadratic.linear().clone();
        let status_and_bound =
            classify_alpha_bound(&residual, &derivative, quadratic.quadratic(), policy);
        rows.push(UnivariateQuadraticAlphaRow {
            constraint_index,
            name: constraint.name.clone(),
            symbol: quadratic.symbol(),
            residual: Some(residual),
            derivative: Some(derivative),
            alpha_numerator: status_and_bound.alpha_numerator,
            alpha_denominator: status_and_bound.alpha_denominator,
            status: status_and_bound.status,
        });
    }

    check_work()?;
    Ok(UnivariateQuadraticAlphaReport { rows })
}

/// Classification with the two sides of the alpha ratio when available.
struct AlphaBoundClassification {
    /// Decision for this center and coefficient triple.
    status: UnivariateQuadraticAlphaStatus,
    /// Absolute residual times absolute quadratic coefficient when computed.
    alpha_numerator: Option<Real>,
    /// Squared center derivative when computed.
    alpha_denominator: Option<Real>,
}

/// Classify stationary and exact roots before comparing the cross-multiplied alpha bound.
fn classify_alpha_bound(
    residual: &Real,
    derivative: &Real,
    quadratic: &Real,
    policy: PredicatePolicy,
) -> AlphaBoundClassification {
    let residual_abs = residual.abs();
    let derivative_abs = derivative.abs();
    let quadratic_abs = quadratic.abs();

    let policy = policy.certified_only();
    let residual_order = compare_reals(&residual_abs, &Real::zero(), policy).value();
    let derivative_order = compare_reals(&derivative_abs, &Real::zero(), policy).value();

    use UnivariateQuadraticAlphaStatus as Status;
    match (residual_order, derivative_order) {
        (Some(Ordering::Equal), Some(Ordering::Equal)) => {
            let status = match compare_reals(quadratic, &Real::zero(), policy).value() {
                Some(Ordering::Equal) => Status::IdenticallyZeroPolynomial,
                Some(Ordering::Less | Ordering::Greater) => Status::ExactMultipleRoot,
                None => Status::Undecided,
            };
            return alpha_status(status);
        }
        (Some(Ordering::Equal), None) | (None, Some(Ordering::Equal)) => {
            return alpha_status(Status::Undecided);
        }
        (_, Some(Ordering::Equal)) => return alpha_status(Status::ZeroDerivative),
        (Some(Ordering::Equal), _) => {
            return AlphaBoundClassification {
                status: Status::ExactSimpleRoot,
                alpha_numerator: Some(Real::zero()),
                alpha_denominator: Some(derivative_abs.clone() * derivative_abs),
            };
        }
        _ => {}
    }

    let numerator = residual_abs * quadratic_abs;
    let denominator = derivative_abs.clone() * derivative_abs;
    let sufficient_left = numerator.clone() * Real::from(8);
    let status = match compare_reals(&sufficient_left, &denominator, policy).value() {
        // A strict inequality proves the denominator positive because the left side is nonnegative.
        Some(Ordering::Less) => UnivariateQuadraticAlphaStatus::CertifiedSmaleAlphaBound,
        Some(Ordering::Equal) if derivative_order.is_some() => {
            UnivariateQuadraticAlphaStatus::CertifiedSmaleAlphaBound
        }
        Some(Ordering::Greater) => UnivariateQuadraticAlphaStatus::BoundFailed,
        Some(Ordering::Equal) | None => UnivariateQuadraticAlphaStatus::Undecided,
    };
    AlphaBoundClassification {
        status,
        alpha_numerator: Some(numerator),
        alpha_denominator: Some(denominator),
    }
}

/// Return an early decision for which the ratio terms were not formed.
fn alpha_status(status: UnivariateQuadraticAlphaStatus) -> AlphaBoundClassification {
    AlphaBoundClassification {
        status,
        alpha_numerator: None,
        alpha_denominator: None,
    }
}
