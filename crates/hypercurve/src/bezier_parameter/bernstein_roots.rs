//! Bernstein–Descartes isolation on the closed unit interval.
//!
//! A cell with nonzero endpoints has at most as many interior roots
//! (with multiplicity) as sign variations, with an even difference.
//! Zero and one therefore settle the count. A declined cell invalidates
//! the entire attempt, including any already isolated siblings. The caller
//! checks the work scope before trying another algorithm. A denied vector
//! reservation propagates immediately. Root owner allocation also propagates
//! refusal. Scalar internals have separate allocation behavior.

use super::*;
use crate::policy::{require_projection, resolve_certified_value};
use crate::storage::{copy, push, singleton, workspace};
use crate::{CurveCertainty, CurveOutcome};

/// Controls and inherited endpoint evidence for one dyadic restriction.
struct Cell<C> {
    /// Scalar controls or weights against the original power coefficients.
    controls: Vec<C>,
    /// Increasing dyadic bounds in the original parameter.
    bounds: [Real; 2],
    /// Number of subdivisions from the unit interval.
    depth: usize,
    /// Whether each bound is still an original endpoint. Keep selected
    /// brackets strictly inside the unit interval for subsequent comparisons.
    touches: [bool; 2],
    /// Reuse each nonzero bound sign with its own certainty. A qualified
    /// bound matters only while it still belongs to this bracket.
    signs: [CurveOutcome<RealSign>; 2],
}

/// The caller's separation guarantee determines when to defer to Sturm.
#[derive(Clone, Copy)]
enum Isolation {
    /// Distinct rational-polynomial roots eventually separate. A dyadic
    /// hit goes through the ordinary represented-root and deflation path.
    SquareFree,
    /// Multiplicities are unknown. Limit search depth and retain a
    /// represented midpoint only when it accounts for the whole cell.
    General,
}

/// Use positive common scaling to make every initial control integral
/// and every later half subdivision dyadic. The caller guarantees a
/// square-free input. Retain the unscaled polynomial for each selector.
pub(super) fn exact_rational_square_free_bernstein_unit_roots(
    polynomial: &BezierParameterPolynomial,
    policy: &CurveContext,
    trace: &mut BezierRootIsolationTrace2,
) -> CurveResult<Option<Vec<BezierParameter2>>> {
    if polynomial.degree() < 2
        || polynomial
            .coefficients()
            .iter()
            .any(|c| c.exact_rational_ref().is_none())
    {
        return Ok(None);
    }
    let controls = power_to_bernstein_coefficients(polynomial.coefficients(), polynomial.degree())?;
    let mut rationals = require_projection(workspace(controls.len()))?;
    for control in &controls {
        let Some(value) = control.exact_rational_ref() else {
            return Ok(None);
        };
        rationals.push(value);
    }
    let mut scaled = require_projection(workspace(controls.len()))?;
    scaled.extend(HyperRational::clear_common_denominator_slice(&rationals).map(Real::new));
    drop(rationals);
    drop(controls);
    isolate(
        polynomial,
        policy,
        trace,
        scaled,
        |value| real_sign(value, policy),
        subdivide_scalar_bernstein_half,
        Isolation::SquareFree,
    )
}

/// Keep nonrational coefficients in the original basis. Reuse one
/// enclosure per coefficient across all cells. Inconclusive bounds call
/// the policy sign predicate on the weighted expression. The enclosing
/// operation owns any qualification from terminal decisions.
pub(super) fn exact_nonrational_bernstein_unit_roots(
    polynomial: &BezierParameterPolynomial,
    policy: &CurveContext,
    trace: &mut BezierRootIsolationTrace2,
) -> CurveResult<Option<Vec<BezierParameter2>>> {
    let coefficients = polynomial.coefficients();
    if polynomial.degree() < 2
        || coefficients
            .iter()
            .all(|c| c.exact_rational_ref().is_some())
    {
        return Ok(None);
    }
    let controls = power_to_rational_bernstein_basis(polynomial.degree())?;
    let Some(intervals) =
        coefficient_intervals(coefficients, BERNSTEIN_COEFFICIENT_INTERVAL_PRECISION)?
    else {
        return Ok(None);
    };
    isolate(
        polynomial,
        policy,
        trace,
        controls,
        |row| rational_bernstein_basis_sign(coefficients, &intervals, row, policy),
        subdivide_rational_bernstein_half,
        Isolation::General,
    )
}

/// Visit left before right and ignore zero interior controls when
/// counting changes. A boundary root, unknown sign or unresolved depth
/// limit declines the search. Each attempted split charges one refinement,
/// even when a zero at its midpoint forces fallback.
fn isolate<C>(
    polynomial: &BezierParameterPolynomial,
    policy: &CurveContext,
    trace: &mut BezierRootIsolationTrace2,
    controls: Vec<C>,
    sign: impl Fn(&C) -> Option<RealSign>,
    split: impl Fn(Vec<C>) -> CurveResult<(Vec<C>, Vec<C>)>,
    mode: Isolation,
) -> CurveResult<Option<Vec<BezierParameter2>>> {
    let observed_sign = |value: &C| {
        let outcome = resolve_certified_value(policy, |_| sign(value));
        Some(CurveOutcome::new(outcome.value?, outcome.certainty))
    };
    let endpoint = |value: &C| observed_sign(value).filter(|s| s.value != RealSign::Zero);
    let Some(first) = endpoint(&controls[0]) else {
        return Ok(None);
    };
    let Some(last) = endpoint(&controls[controls.len() - 1]) else {
        return Ok(None);
    };
    let mut pending = require_projection(singleton(Cell {
        controls,
        bounds: [Real::zero(), Real::one()],
        depth: 0,
        touches: [true, true],
        signs: [first, last],
    }))?;
    let mut isolated = Vec::new();
    while let Some(Cell {
        controls,
        bounds: [start, end],
        depth,
        touches,
        signs: [first, last],
    }) = pending.pop()
    {
        if work_budget::exhaustion().is_some() {
            return Ok(None);
        }
        trace.maximum_depth = trace.maximum_depth.max(depth);
        // Ancestor and sibling decisions still qualify the complete result.
        // Only signs of this restricted net prove local multiplicity.
        let mut certified = !policy.is_edge_preview()
            && first.certainty == CurveCertainty::Certified
            && last.certainty == CurveCertainty::Certified;
        let mut previous = first.value;
        let mut variations = 0;
        for control in &controls[1..controls.len() - 1] {
            let Some(current) = observed_sign(control) else {
                return Ok(None);
            };
            certified &= current.certainty == CurveCertainty::Certified;
            if current.value != RealSign::Zero {
                variations += usize::from(previous != current.value);
                previous = current.value;
            }
        }
        variations += usize::from(previous != last.value);
        trace.interval_root_counts += 1;
        if variations == 0 {
            continue;
        }
        if variations == 1 && touches == [false, false] {
            let Classification::Decided(interval) =
                BezierParameterInterval::try_new_with_policy(start, end, policy)?
            else {
                return Ok(None);
            };
            let equation = require_projection(polynomial.copy_for_root())?;
            let parameter = if certified {
                BezierAlgebraicParameter2::from_certified_simple_singleton(equation, interval)?
            } else {
                // Preserve the provisional selection without seeding a
                // simplicity proof for strict replay or chart transport.
                BezierAlgebraicParameter2::retain_singleton(equation, interval, None)?
            };
            require_projection(push(&mut isolated, BezierParameter2::Algebraic(parameter)))?;
            continue;
        }
        if matches!(mode, Isolation::General) && depth >= 64 {
            return Ok(None);
        }
        if work_budget::consume(WorkKind::RootRefinement, 1).is_err() {
            return Ok(None);
        }
        let midpoint = Real::average_pair(&start, &end);
        let (left, right) = split(controls)?;
        let Some(middle) = observed_sign(&left[left.len() - 1]) else {
            return Ok(None);
        };
        if middle.value == RealSign::Zero {
            // Check the power basis under the same observation. A qualified
            // zero cannot be replayed by the certified-only Sturm fallback.
            if matches!(mode, Isolation::SquareFree)
                || variations != 1
                || real_sign(&polynomial.evaluate(&midpoint), policy) != Some(RealSign::Zero)
            {
                return Ok(None);
            }
            trace.bisections += 1;
            require_projection(push(&mut isolated, BezierParameter2::Exact(midpoint)))?;
            continue;
        }
        trace.bisections += 1;
        // Reuse the popped slot for the sibling. Only the left child can grow the stack.
        pending.push(Cell {
            controls: right,
            bounds: [midpoint.clone(), end],
            depth: depth + 1,
            touches: [false, touches[1]],
            signs: [middle.clone(), last],
        });
        require_projection(push(
            &mut pending,
            Cell {
                controls: left,
                bounds: [start, midpoint],
                depth: depth + 1,
                touches: [touches[0], false],
                signs: [first, middle],
            },
        ))?;
    }
    Ok(Some(isolated))
}

/// Split a nonempty net at one half. Each de Casteljau level shortens
/// the active prefix by one. Its untouched suffix already holds the
/// right child in increasing parameter order. Copy only the first
/// control of each level into the left child, including the midpoint.
fn subdivide<C>(
    mut controls: Vec<C>,
    duplicate: impl Fn(&C) -> CurveResult<C>,
    average: impl Fn(&mut C, &C),
) -> CurveResult<(Vec<C>, Vec<C>)> {
    if controls.is_empty() {
        return Err(CurveError::InvalidBezierPolynomial);
    }
    let mut left = require_projection(workspace(controls.len()))?;
    left.push(duplicate(&controls[0])?);
    for live in (1..controls.len()).rev() {
        for i in 0..live {
            let (first, rest) = controls[i..].split_first_mut().unwrap();
            average(first, &rest[0]);
        }
        left.push(duplicate(&controls[0])?);
    }
    Ok((left, controls))
}

/// Average scalar controls directly, preserving the exact dyadic scale.
pub(super) fn subdivide_scalar_bernstein_half(
    controls: Vec<Real>,
) -> CurveResult<(Vec<Real>, Vec<Real>)> {
    subdivide(
        controls,
        |v| Ok(v.clone()),
        |v, w| *v = Real::average_pair(v, w),
    )
}

/// Average equal-width coefficient rows in place. Refusal to copy
/// any left row discards both partially constructed children.
pub(super) fn subdivide_rational_bernstein_half(
    controls: RationalBernsteinBasis,
) -> CurveResult<(RationalBernsteinBasis, RationalBernsteinBasis)> {
    subdivide(
        controls,
        |row| require_projection(copy(row)),
        |row, next| {
            debug_assert_eq!(row.len(), next.len());
            for (v, w) in row.iter_mut().zip(next) {
                *v = HyperRational::average_pair(v, w);
            }
        },
    )
}

#[cfg(test)]
mod tests;
