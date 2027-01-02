//! Closed-interval deflation and Sturm isolation of the residual polynomial.
//!
//! A removed scalar root is still a boundary for every subsequent pass.
//! Move singleton brackets off those boundaries before publishing them.
//! Each exact midpoint restarts the search with a smaller polynomial.
//! Store no partial result if the partition or a child cannot be retained.
//!
//! Each attempted Sturm split charges one root refinement, including a
//! midpoint hit that produces no children. There is no fixed depth limit
//! here. Chain construction and scalar arithmetic have separate costs.
//! A split count alone cannot bound coefficient growth or memory.

use super::*;
use crate::policy::decided_after_work;
use crate::storage::{push, reserve_for_append, workspace};

/// Deflate represented endpoints and interior roots, then order distinct
/// parameters on the closed interval. Only the unit chart can reuse the
/// unit Bernstein basis. A decline permits fallback while work is available.
/// A represented root may precede a failed later pass. Drop the
/// entire collection if growth, ordering or deflation is refused.
/// The caller supplies increasing bounds and a nonzero polynomial.
/// Return one parameter per distinct root, regardless of multiplicity.
/// An empty list is valid when the residual has no roots in the chart.
pub(super) fn isolate_roots_in_interval(
    mut coefficients: Vec<Real>,
    lower: &Real,
    upper: &Real,
    allow_unit_bernstein: bool,
    mut trace: BezierRootIsolationTrace2,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierRootIsolationResult2>> {
    let mut represented = Vec::new();
    for endpoint in [lower.clone(), upper.clone()] {
        let previous_len = coefficients.len();
        coefficients = decided!(deflate_repeated(coefficients, &endpoint, policy), Ok);
        if coefficients.len() != previous_len {
            decided!(
                push(&mut represented, BezierParameter2::Exact(endpoint)),
                Ok
            );
        }
    }

    loop {
        let polynomial = match BezierParameterPolynomial::try_new_power_basis_with_policy(
            coefficients,
            policy,
        ) {
            Ok(Classification::Decided(polynomial)) => polynomial,
            Err(CurveError::InvalidBezierPolynomial) => break,
            Ok(Classification::Uncertain(reason)) => {
                return Ok(Classification::Uncertain(reason));
            }
            Err(error) => return Err(error),
        };
        let mut has_interior_represented_root = false;
        for parameter in &represented {
            if decided!(interior_boundary(parameter, lower, upper, policy), Ok).is_some() {
                has_interior_represented_root = true;
                break;
            }
        }
        if allow_unit_bernstein
            && !has_interior_represented_root
            && let Some(mut algebraic) =
                exact_nonrational_bernstein_unit_roots(&polynomial, policy, &mut trace)?
        {
            decided!(reserve_for_append(&mut represented, algebraic.len()), Ok);
            represented.append(&mut algebraic);
            break;
        }
        decided!(crate::policy::decided_after_work(()), Ok);
        let bernstein_search = if !allow_unit_bernstein && !has_interior_represented_root {
            exact_nonrational_bernstein_interval_roots(
                &polynomial,
                lower,
                upper,
                policy,
                &mut trace,
            )?
        } else {
            None
        };
        let search = match bernstein_search {
            Some(search) => Classification::Decided(search),
            None => {
                search_interval_roots(&polynomial, &represented, lower, upper, policy, &mut trace)?
            }
        };
        match search {
            Classification::Decided(RootSearch::Isolated(mut algebraic)) => {
                decided!(reserve_for_append(&mut represented, algebraic.len()), Ok);
                represented.append(&mut algebraic);
                break;
            }
            Classification::Decided(RootSearch::RepresentedRoot(root)) => {
                decided!(
                    push(&mut represented, BezierParameter2::Exact(root.clone())),
                    Ok
                );
                coefficients = polynomial.coefficients;
                let previous_len = coefficients.len();
                coefficients = decided!(deflate_repeated(coefficients, &root, policy), Ok);
                // Restart only after removing at least one factor.
                if coefficients.len() == previous_len {
                    return Err(CurveError::InvalidBezierAlgebraicParameter);
                }
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }

    ordered_root_isolation_result(represented, trace, policy)
}

/// One open subinterval of a residual polynomial. Both bounds are
/// certified non-roots. Their variation difference counts distinct
/// roots even if the residual polynomial has repeated factors.
struct SturmCell {
    /// Left bound in the original parameter chart.
    start: Real,
    /// Right bound in the same chart, strictly above the left.
    end: Real,
    /// Variations of the shared Sturm chain at the left bound.
    start_variations: usize,
    /// Variations at the right bound, at most the left count.
    end_variations: usize,
    /// Bisections from the initial partition, independent of work spent on other cells.
    depth: usize,
    /// The left bound is still a domain endpoint or a removed root.
    touches_start: bool,
    /// The right bound is still a domain endpoint or a removed root.
    touches_end: bool,
}

/// Preserve a missing order as uncertainty. Otherwise a removed root
/// might be discarded as exterior or accepted in the wrong partition.
fn boundary_order(left: &Real, right: &Real, policy: &CurveContext) -> Classification<Ordering> {
    crate::policy::classification_after_work(compare_reals(left, right, policy).map_or(
        Classification::Uncertain(UncertaintyReason::Ordering),
        Classification::Decided,
    ))
}

/// A previously removed root splits the domain only if strictly interior.
/// During deflation the list contains only exact parameters. Algebraic
/// selections join it once, after the last successful pass.
fn interior_boundary<'a>(
    parameter: &'a BezierParameter2,
    lower: &Real,
    upper: &Real,
    policy: &CurveContext,
) -> Classification<Option<&'a Real>> {
    let root = parameter
        .scalar()
        .expect("deflated roots have scalar witnesses");
    let interior = decided!(boundary_order(root, lower, policy)) == Ordering::Greater
        && decided!(boundary_order(root, upper, policy)) == Ordering::Less;
    Classification::Decided(interior.then_some(root))
}

/// Sort borrowed boundaries and evaluate each distinct one exactly
/// once in increasing order. Adjacent cells share the count at their
/// common bound. Reverse the stack for left-to-right depth-first search.
/// Both rows have fixed capacity. Further splits can require more slots.
fn initial_cells(
    sequence: &UnivariateSturmSequence,
    represented: &[BezierParameter2],
    lower: &Real,
    upper: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<Vec<SturmCell>>> {
    let mut boundaries = decided!(workspace(represented.len().saturating_add(2)), Ok);
    boundaries.push(lower);
    for parameter in represented {
        let Some(root) = decided!(interior_boundary(parameter, lower, upper, policy), Ok) else {
            continue;
        };
        let mut insert_at = boundaries.len();
        for (i, &boundary) in boundaries.iter().enumerate() {
            if decided!(boundary_order(boundary, root, policy), Ok) == Ordering::Greater {
                insert_at = i;
                break;
            }
        }
        if insert_at == 0
            || decided!(boundary_order(boundaries[insert_at - 1], root, policy), Ok)
                != Ordering::Equal
        {
            boundaries.insert(insert_at, root);
        }
    }
    boundaries.push(upper);
    let mut pending = decided!(workspace(boundaries.len() - 1), Ok);
    let mut start_variations = decided!(sign_variations_at(sequence, lower, policy)?, Ok);
    for pair in boundaries.windows(2) {
        let end_variations = decided!(sign_variations_at(sequence, pair[1], policy)?, Ok);
        pending.push(SturmCell {
            start: pair[0].clone(),
            end: pair[1].clone(),
            start_variations,
            end_variations,
            depth: 0,
            touches_start: true,
            touches_end: true,
        });
        start_variations = end_variations;
    }
    pending.reverse();
    Ok(decided_after_work(pending))
}

/// Partition a residual polynomial at previously removed roots. Reuse
/// Sturm variations and the same sequence in certified singleton brackets.
/// A represented root interrupts the pass for deflation. Invalid counts,
/// refused refinement or uncertain predicates stop the search.
fn search_interval_roots(
    polynomial: &BezierParameterPolynomial,
    represented_roots: &[BezierParameter2],
    domain_start: &Real,
    domain_end: &Real,
    policy: &CurveContext,
    trace: &mut BezierRootIsolationTrace2,
) -> CurveResult<Classification<RootSearch>> {
    let sequence = decided!(
        shared_sturm_sequence(polynomial.coefficients(), policy)?,
        Ok
    );
    let rational_root_denominator_bound = decided!(rational_root_denominator_bound(polynomial), Ok);
    trace.sturm_sequence_builds += 1;
    let mut pending = decided!(
        initial_cells(
            &sequence,
            represented_roots,
            domain_start,
            domain_end,
            policy
        )?,
        Ok
    );
    let mut isolated = Vec::new();
    while let Some(SturmCell {
        start,
        end,
        start_variations,
        end_variations,
        depth,
        touches_start,
        touches_end,
    }) = pending.pop()
    {
        decided!(decided_after_work(()), Ok);
        trace.maximum_depth = trace.maximum_depth.max(depth);
        let count = start_variations
            .checked_sub(end_variations)
            .ok_or(CurveError::InvalidBezierAlgebraicParameter)?;
        trace.interval_root_counts += 1;
        if count == 0 {
            continue;
        }
        if count == 1 && !touches_start && !touches_end {
            let interval = decided!(
                BezierParameterInterval::try_new_with_policy(start, end, policy)?,
                Ok
            );
            // `count == 1` above was proved with the cached Sturm sequence.
            // Reusing that certificate avoids rebuilding the identical
            // sequence solely to construct the carrier.
            let parameter =
                BezierAlgebraicParameter2::from_certified_singleton_with_sturm_sequence(
                    decided!(polynomial.copy_for_root(), Ok),
                    interval,
                    Arc::clone(&sequence),
                )?;
            match parameter.represented_exact_point_during_isolation(
                policy,
                rational_root_denominator_bound.as_ref(),
                &sequence,
                Some(trace),
            )? {
                Classification::Decided(Some(root)) => {
                    return Ok(Classification::Decided(RootSearch::RepresentedRoot(root)));
                }
                Classification::Decided(None) => {
                    decided!(
                        push(&mut isolated, BezierParameter2::Algebraic(parameter)),
                        Ok
                    );
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
            continue;
        }
        if work_budget::consume(WorkKind::RootRefinement, 1).is_err() {
            return Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
        }
        let midpoint = Real::average_pair(&start, &end);
        let midpoint_variations = match sturm_point_evidence(&sequence, &midpoint, policy)? {
            Classification::Decided(SturmPointEvidence::Root) => {
                return Ok(Classification::Decided(RootSearch::RepresentedRoot(
                    midpoint,
                )));
            }
            Classification::Decided(SturmPointEvidence::NonRoot(variations)) => variations,
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        if midpoint_variations < end_variations || midpoint_variations > start_variations {
            return Err(CurveError::InvalidBezierAlgebraicParameter);
        }
        // The midpoint is a certified non-root and its two variation counts
        // partition the parent's roots. Carry original boundary ownership,
        // discard certified-empty children, and keep refining every live
        // interval without an arbitrary dyadic-depth cutoff.
        trace.bisections += 1;
        if midpoint_variations != end_variations {
            // Popping the parent made room for the first child.
            pending.push(SturmCell {
                start: midpoint.clone(),
                end,
                start_variations: midpoint_variations,
                end_variations,
                depth: depth + 1,
                touches_start: false,
                touches_end,
            });
        } else {
            trace.interval_root_counts += 1;
        }
        if start_variations != midpoint_variations {
            decided!(
                push(
                    &mut pending,
                    SturmCell {
                        start,
                        end: midpoint,
                        start_variations,
                        end_variations: midpoint_variations,
                        depth: depth + 1,
                        touches_start,
                        touches_end: false,
                    }
                ),
                Ok
            );
        } else {
            trace.interval_root_counts += 1;
        }
    }
    Ok(decided_after_work(RootSearch::Isolated(isolated)))
}

#[cfg(test)]
mod tests;
