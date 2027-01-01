//! Per-row Newton basin certificates for retained univariate quadratic equalities.
//!
//! At a regular center the test compares eight times the absolute residual times
//! the absolute quadratic coefficient with the squared derivative. A successful
//! bound certifies Newton convergence for that row. Different rows may converge
//! to different roots. All comparisons require certified decisions.

use std::cmp::Ordering;

use hyperlimit::{PredicatePolicy, PredicateRefinement, compare_reals};
use hyperreal::Real;

use crate::analysis::ProblemAnalysis;
use crate::classification::certified_ordering;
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
    /// Exact `N = |f(x)|*|a|`. Present for a simple root or a threshold comparison.
    pub alpha_numerator: Option<Real>,
    /// Exact `D = |f'(x)|²`, present alongside the numerator. Its presence
    /// alone does not prove it safe to divide by this value.
    pub alpha_denominator: Option<Real>,
    /// Proof status for this row.
    pub status: UnivariateQuadraticAlphaStatus,
}

/// Status for a univariate quadratic alpha proof.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum UnivariateQuadraticAlphaStatus {
    /// The candidate is already an exact simple root of this row.
    ExactSimpleRoot,
    /// Compared `8N` with `D` after neither point check proved zero.
    /// Strict inequality `8N < D` proves regularity because `N ≥ 0`.
    /// Equality needs a separate proof of a nonzero derivative. A greater
    /// left side rules out this certificate, even if the ratio is undefined.
    /// Failure of this sufficient test does not establish divergence.
    Threshold {
        /// Order of eight times the numerator relative to the squared
        /// derivative, or the outstanding comparison request.
        scaled_order: Result<Ordering, PredicateRefinement>,
        /// Unresolved comparison of the absolute residual with zero.
        /// A strictly successful bound can coexist with this request.
        residual_request: Option<PredicateRefinement>,
        /// Unresolved comparison of the absolute derivative with zero.
        /// Absence here means the derivative was proved nonzero.
        derivative_request: Option<PredicateRefinement>,
    },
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
    /// Both point values vanish. The leading coefficient comparison
    /// could not distinguish a double root from the zero polynomial.
    UndecidedMultiplicity(
        /// Request and stage from comparing the signed leading coefficient with zero.
        PredicateRefinement,
    ),
    /// A root was proved but its derivative might vanish.
    UndecidedDerivative(
        /// Request and stage from comparing the absolute derivative with zero.
        PredicateRefinement,
    ),
    /// The derivative vanishes but the residual might also vanish.
    UndecidedResidual(
        /// Request and stage from comparing the absolute residual with zero.
        PredicateRefinement,
    ),
}

impl UnivariateQuadraticAlphaStatus {
    /// Whether this row proves a simple root at the center or certifies a
    /// Newton basin at the conservative inclusive threshold `1/8`.
    pub const fn is_certified(&self) -> bool {
        matches!(
            self,
            Self::ExactSimpleRoot
                | Self::Threshold {
                    scaled_order: Ok(Ordering::Less),
                    ..
                }
                | Self::Threshold {
                    scaled_order: Ok(Ordering::Equal),
                    derivative_request: None,
                    ..
                }
        )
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
/// For a Newton step `s = -f/f'`, the new residual is `a*s²` and the new
/// derivative has magnitude at least `|f'|*(1 - 2*alpha)`. Thus for
/// `alpha <= 1/8` the next alpha is at most `alpha²/(1 - 2*alpha)²`,
/// at most `2*alpha/9`. Each subsequent step has magnitude at most
/// one sixth of the previous one. The iterates converge and the residual
/// tends to zero. This argument applies to the retained polynomial only.
///
/// An already denied scope stops the call before examination. Cancellation
/// and exhaustion are polled between rows and before publication. An error
/// returns the original receipt and discards all partial results. Polls
/// neither charge arithmetic units nor interrupt individual scalar calls.
/// Report rows, copied names and scalar payloads use ordinary allocation.
/// The work receipt covers cancellation and budget denial only.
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
    let residual_order = certified_ordering(compare_reals(&residual_abs, &Real::zero(), policy));
    let derivative_order =
        certified_ordering(compare_reals(&derivative_abs, &Real::zero(), policy));

    use UnivariateQuadraticAlphaStatus as Status;
    match (residual_order, derivative_order) {
        (Ok(Ordering::Equal), Ok(Ordering::Equal)) => {
            let status = match certified_ordering(compare_reals(quadratic, &Real::zero(), policy)) {
                Ok(Ordering::Equal) => Status::IdenticallyZeroPolynomial,
                Ok(Ordering::Less | Ordering::Greater) => Status::ExactMultipleRoot,
                Err(request) => Status::UndecidedMultiplicity(request),
            };
            return alpha_status(status);
        }
        (Ok(Ordering::Equal), Err(request)) => {
            return alpha_status(Status::UndecidedDerivative(request));
        }
        (Err(request), Ok(Ordering::Equal)) => {
            return alpha_status(Status::UndecidedResidual(request));
        }
        (_, Ok(Ordering::Equal)) => return alpha_status(Status::ZeroDerivative),
        (Ok(Ordering::Equal), _) => {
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
    let status = Status::Threshold {
        scaled_order: certified_ordering(compare_reals(&sufficient_left, &denominator, policy)),
        residual_request: residual_order.err(),
        derivative_request: derivative_order.err(),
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
