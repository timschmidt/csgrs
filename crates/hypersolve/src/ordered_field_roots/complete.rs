//! Distinct-root isolation using the shared ordered-field Sturm authority.

use super::*;
use crate::root_sign::{PreparedSturmChain, field_polynomial_sign};

/// Pending subinterval of the current deflated polynomial.
struct Node {
    /// Left subdivision endpoint.
    lower: Real,
    /// Right subdivision endpoint.
    upper: Real,
    /// Distinct interior roots certified by the prepared chain or subtraction from the parent count.
    count: usize,
    /// Subdivisions already made since the interval first held one root.
    refinements: usize,
    /// Subdivisions since the segment between retained boundaries was created.
    depth: usize,
    /// The left endpoint must be excluded before publishing an original-equation selector.
    lower_is_removed_root: bool,
    /// The right endpoint must be excluded before publishing an original-equation selector.
    upper_is_removed_root: bool,
}

/// Removes all multiplicities of a certified root from the temporary counting polynomial.
/// The caller retains the original equation for subsequent selected-field construction.
fn deflate<C, F: OrderedFieldPolynomialContext<C>>(
    mut polynomial: Vec<C>,
    root: &Real,
    field: &mut F,
) -> Result<Vec<C>, F::Error> {
    let embedded = field.constant(root)?;
    loop {
        polynomial = linear_quotient(&polynomial, &embedded, field)?;
        if polynomial.len() <= 1
            || field_polynomial_sign(&polynomial, root, field)? != Ordering::Equal
        {
            return Ok(polynomial);
        }
    }
}

/// Isolates every distinct root in a closed finite represented interval.
///
/// The lower bound must be strictly below the upper bound, as in the
/// Bernstein entry point. Reversed and zero-width ranges are invalid.
///
/// This complete route uses authoritative ordered-field signs and the shared
/// Sturm root count. Repeated, reducible and nonmonic equations are admitted;
/// no polynomial degree or dyadic subdivision-depth cap is imposed. Termination
/// assumes that the caller's exact field decisions complete. A configured
/// remainder-chain limit can still return `CompleteFallbackRequired`.
/// A refused solver buffer returns the field's storage error. No partial
/// partition escapes, even after a restart or a successful earlier segment.
/// Failed field copies also propagate, including during deflation and chain reuse.
///
/// `refinement_steps` requests additional subdivisions after a singleton is
/// found. Every subdivision consumes one shared root-refinement unit. These
/// units do not bound coefficient growth, arithmetic, memory or elapsed time.
/// Poll on entry, after range and degree checks, at each subdivision
/// and before reporting. A stop yields `BudgetExhausted` with no roots.
/// Errors from field callbacks propagate directly.
/// Endpoint and discovered midpoint
/// roots are emitted once; all other intervals exclude them, including at
/// interval boundaries. Thus the caller can select each nonpoint interval
/// using its original equation, without discarding multiplicities or guards.
pub fn isolate_ordered_field_polynomial_roots_complete<C, F>(
    polynomial: Vec<C>,
    lower: &Real,
    upper: &Real,
    refinement_steps: usize,
    field: &mut F,
) -> Result<OrderedFieldRootIsolationReport, F::Error>
where
    F: OrderedFieldPolynomialContext<C>,
{
    isolate(polynomial, lower, upper, refinement_steps, None, field)
}

/// Runs the same complete Sturm algorithm with a local subdivision-depth limit.
///
/// The configured depth applies to separation and requested refinement in each
/// segment between discovered exact roots, as for native algebraic fibers.
/// Discovering an exact root creates new segments; this depth limit is not a
/// bound on total subdivisions or on arithmetic, coefficient size or memory.
/// Shared work accounting remains active across all segments and nested calls.
/// Reaching the depth limit returns `BudgetExhausted` without partial output;
/// a later larger-limit retry remains valid. The unrestricted entry point keeps
/// the same field errors, including a refused chain, stack or output row.
pub fn isolate_ordered_field_polynomial_roots_complete_with_config<C, F>(
    polynomial: Vec<C>,
    lower: &Real,
    upper: &Real,
    config: OrderedFieldRootIsolationConfig,
    field: &mut F,
) -> Result<OrderedFieldRootIsolationReport, F::Error>
where
    F: OrderedFieldPolynomialContext<C>,
{
    isolate(
        polynomial,
        lower,
        upper,
        config.refinement_steps,
        Some(config.max_subdivision_depth),
        field,
    )
}

/// Counts roots between known boundaries, restarting with a quotient when a split finds a root.
/// Both entry points share this traversal and its operation-wide refinement accounting.
fn isolate<C, F>(
    mut polynomial: Vec<C>,
    lower: &Real,
    upper: &Real,
    refinement_steps: usize,
    depth_limit: Option<usize>,
    field: &mut F,
) -> Result<OrderedFieldRootIsolationReport, F::Error>
where
    F: OrderedFieldPolynomialContext<C>,
{
    use OrderedFieldRootIsolationStatus as Status;
    if crate::work_budget::exhaustion().is_some() {
        return Ok(report(Status::BudgetExhausted, Vec::new(), 0));
    }
    let width = field.constant(&(upper - lower))?;
    if field.sign(&width)? != Ordering::Greater {
        return Ok(report(Status::InvalidInterval, Vec::new(), 0));
    }
    // Range validation can itself stop the shared scope. Do not start
    // coefficient preparation or deflation after that denial.
    if crate::work_budget::exhaustion().is_some() {
        return Ok(report(Status::BudgetExhausted, Vec::new(), 0));
    }
    if polynomial.is_empty() {
        polynomial.try_reserve(1).map_err(F::storage_error)?;
        polynomial.push(field.constant(&Real::zero())?);
    }
    trim_polynomial(&mut polynomial, field)?;
    if crate::work_budget::exhaustion().is_some() {
        return Ok(report(Status::BudgetExhausted, Vec::new(), 0));
    }
    if polynomial.len() == 1 {
        let status = if field.sign(&polynomial[0])? == Ordering::Equal {
            Status::IdenticallyZero
        } else {
            Status::Isolated
        };
        return Ok(report(status, Vec::new(), 0));
    }
    let mut boundaries = reserved_row(2).map_err(F::storage_error)?;
    for value in [lower, upper] {
        let exact_root = field_polynomial_sign(&polynomial, value, field)? == Ordering::Equal;
        if exact_root {
            polynomial = deflate(polynomial, value, field)?;
        }
        boundaries.push(Boundary {
            value: value.clone(),
            exact_root,
        });
    }
    let mut steps = 0_usize;
    'restart: loop {
        let Some(chain) = PreparedSturmChain::new(&polynomial, field)? else {
            return Ok(report(Status::CompleteFallbackRequired, Vec::new(), steps));
        };
        // Discovering a represented root restarts with its exact quotient.
        // Boundaries remain ordered by certified dyadic subdivision, so no
        // approximate scalar comparison is needed to order the result.
        let mut intervals = Vec::new();
        for segment in 0..boundaries.len() - 1 {
            let lower = &boundaries[segment];
            let upper = &boundaries[segment + 1];
            if lower.exact_root {
                intervals.try_reserve(1).map_err(F::storage_error)?;
                intervals.push(exact_interval(&lower.value));
            }
            let Some(count) = chain.count(&lower.value, &upper.value, field)? else {
                return Ok(report(Status::CompleteFallbackRequired, Vec::new(), steps));
            };
            let mut stack = array_row([Node {
                lower: lower.value.clone(),
                upper: upper.value.clone(),
                count,
                refinements: 0,
                depth: 0,
                lower_is_removed_root: lower.exact_root,
                upper_is_removed_root: upper.exact_root,
            }])
            .map_err(F::storage_error)?;
            while let Some(node) = stack.pop() {
                if node.count == 0 {
                    continue;
                }
                if node.count == 1
                    && node.refinements >= refinement_steps
                    && !node.lower_is_removed_root
                    && !node.upper_is_removed_root
                {
                    intervals.try_reserve(1).map_err(F::storage_error)?;
                    intervals.push(IsolatedRootInterval {
                        lower: node.lower,
                        upper: node.upper,
                        exact_root: None,
                        distinct_root_count: 1,
                    });
                    continue;
                }
                if depth_limit.is_some_and(|limit| node.depth >= limit) {
                    return Ok(report(Status::BudgetExhausted, Vec::new(), steps));
                }
                if crate::work_budget::consume(crate::work_budget::WorkKind::RootRefinement, 1)
                    .is_err()
                {
                    return Ok(report(Status::BudgetExhausted, Vec::new(), steps));
                }
                let Some(middle) = midpoint(&node.lower, &node.upper) else {
                    return Ok(report(Status::CompleteFallbackRequired, Vec::new(), steps));
                };
                steps = steps.saturating_add(1);
                if field_polynomial_sign(&polynomial, &middle, field)? == Ordering::Equal {
                    polynomial = deflate(polynomial, &middle, field)?;
                    boundaries.try_reserve(1).map_err(F::storage_error)?;
                    boundaries.insert(
                        segment + 1,
                        Boundary {
                            value: middle,
                            exact_root: true,
                        },
                    );
                    continue 'restart;
                }
                let Some(left_count) = chain.count(&node.lower, &middle, field)? else {
                    return Ok(report(Status::CompleteFallbackRequired, Vec::new(), steps));
                };
                let Some(right_count) = node.count.checked_sub(left_count) else {
                    return Ok(report(Status::CompleteFallbackRequired, Vec::new(), steps));
                };
                let refinements = if node.count == 1 {
                    node.refinements.saturating_add(1)
                } else {
                    0
                };
                stack.try_reserve(2).map_err(F::storage_error)?;
                stack.push(Node {
                    lower: middle.clone(),
                    upper: node.upper,
                    count: right_count,
                    refinements,
                    depth: node.depth.saturating_add(1),
                    lower_is_removed_root: false,
                    upper_is_removed_root: node.upper_is_removed_root,
                });
                stack.push(Node {
                    lower: node.lower,
                    upper: middle,
                    count: left_count,
                    refinements,
                    depth: node.depth.saturating_add(1),
                    lower_is_removed_root: node.lower_is_removed_root,
                    upper_is_removed_root: false,
                });
            }
        }
        let last = boundaries
            .last()
            .expect("both interval endpoints are retained");
        if last.exact_root {
            intervals.try_reserve(1).map_err(F::storage_error)?;
            intervals.push(exact_interval(&last.value));
        }
        return Ok(report(Status::Isolated, intervals, steps));
    }
}
