//! Isolate distinct roots on one selected sheet. Bernstein and Sturm use
//! the same specialization. Only a completed pass may export intervals.

use super::*;
use crate::integer_interpolation::collect_row;
use crate::sparse_rows::push;

/// Work from the current attempt retained even when no roots can be published.
#[derive(Default)]
struct Progress {
    /// Length of the last completed chain, zero before the first Sturm pass.
    sequence_length: usize,
    /// Completed fiber cuts reported by Bernstein and subsequent Sturm passes.
    subdivisions: usize,
}

/// Terminal geometric or depth outcome before the final work check.
enum Outcome {
    /// Every point on the requested interval satisfies the equation.
    Vanishing,
    /// The next required bisection would exceed the depth cap.
    DepthLimit(
        /// Which separation or refinement exhausted the configured depth.
        &'static str,
    ),
    /// All distinct roots in traversal order. An empty vector certifies no roots.
    Complete(
        /// Point witnesses and isolators for the original, undeflated fiber.
        Vec<IsolatedRootInterval>,
    ),
}

/// A dyadic interval between successive represented roots or domain endpoints.
struct Node {
    /// Left bound, with its variation count in the current chain.
    lower: Real,
    /// Right bound, with its variation count in the current chain.
    upper: Real,
    /// Signed variations after omitting zeros at the left bound.
    lower_variations: usize,
    /// Signed variations after omitting zeros at the right bound.
    upper_variations: usize,
    /// Bisections from the current partition's starting interval.
    depth: usize,
}

/// Admit bounds before specializing. Retain work evidence, but discard
/// even complete intervals if cancellation arrived during their export.
pub(super) fn isolate(
    polynomial: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    field: &mut LocalAlgebraicField,
    lower: &Real,
    upper: &Real,
    config: AlgebraicFiberRootIsolationConfig,
) -> AlgebraicFiberRootIsolationReport {
    use AlgebraicFiberRootIsolationStatus as Status;
    let mut progress = Progress::default();
    let result = progress.run(polynomial, retained_parameter, field, lower, upper, config);
    let (status, intervals, message) = match result.and_then(|outcome| {
        check_work()?;
        Ok(outcome)
    }) {
        Ok(Outcome::Vanishing) => (
            Status::IdenticallyZeroFiber,
            Vec::new(),
            Some("every specialized fiber coefficient vanishes at the retained root"),
        ),
        Ok(Outcome::DepthLimit(reason)) => (Status::DepthLimit, Vec::new(), Some(reason)),
        Ok(Outcome::Complete(intervals)) => (
            if intervals.is_empty() {
                Status::NoRoots
            } else {
                Status::Isolated
            },
            intervals,
            None,
        ),
        Err(LocalFieldError::InvalidInterval) => (
            Status::InvalidInterval,
            Vec::new(),
            Some("fiber root isolation requires lower < upper"),
        ),
        Err(error) => {
            return fiber_root_isolation_error_report_with_progress(
                error,
                progress.sequence_length,
                progress.subdivisions,
                field,
            );
        }
    };
    AlgebraicFiberRootIsolationReport {
        status,
        intervals,
        sturm_sequence_length: progress.sequence_length,
        subdivision_steps: progress.subdivisions,
        retained_refinement_steps: field.refinement_steps,
        certainty: field.certainty,
        message,
    }
}

impl Progress {
    /// Try division-free isolation once. Retain the original polynomial
    /// for a Sturm restart if variation counts cannot separate all roots.
    fn run(
        &mut self,
        polynomial: &BivariatePolynomial,
        retained_parameter: CurveResultantParameter,
        field: &mut LocalAlgebraicField,
        lower: &Real,
        upper: &Real,
        config: AlgebraicFiberRootIsolationConfig,
    ) -> Result<Outcome, LocalFieldError> {
        if field.compare(lower, upper)? != Ordering::Less {
            return Err(LocalFieldError::InvalidInterval);
        }
        let mut fiber = local_fiber_polynomial(polynomial, retained_parameter, field)?;
        if local_polynomial_is_zero(&fiber, field)? {
            return Ok(Outcome::Vanishing);
        }
        if let Some(intervals) = isolate_local_polynomial_roots_bernstein(
            &fiber,
            lower,
            upper,
            config,
            field,
            &mut self.subdivisions,
        )? {
            return Ok(Outcome::Complete(intervals));
        }
        check_work()?;
        let mut boundaries = reserved_row(2)?;
        for endpoint in [lower, upper] {
            let (deflated, had_root) = deflate_local_polynomial_at_point(fiber, endpoint, field)?;
            fiber = deflated;
            boundaries.push(Boundary {
                value: endpoint.clone(),
                exact_root: had_root,
            });
        }
        let mut intervals = Vec::new();
        loop {
            check_work()?;
            intervals.clear();
            if fiber.len() == 1 {
                intervals.try_reserve(boundaries.iter().filter(|b| b.exact_root).count())?;
                intervals.extend(
                    boundaries
                        .iter()
                        .filter(|b| b.exact_root)
                        .map(|b| exact_interval(&b.value)),
                );
                return Ok(Outcome::Complete(intervals));
            }
            let sequence = local_sturm_sequence(fiber, field)?;
            self.sequence_length = sequence.len();
            let mut variations = reserved_row(boundaries.len())?;
            for boundary in &boundaries {
                variations.push(boundary_variations(&sequence, &boundary.value, field)?);
            }
            // Reverse only the initial stack order. The left child and
            // all its descendants finish before the next partition.
            let mut stack =
                collect_row(boundaries.windows(2).zip(variations.windows(2)).rev().map(
                    |(bounds, signs)| Node {
                        lower: bounds[0].value.clone(),
                        upper: bounds[1].value.clone(),
                        lower_variations: signs[0],
                        upper_variations: signs[1],
                        depth: 0,
                    },
                ))?;
            let mut next_boundary = 0;
            let mut split_root = None;
            while let Some(mut node) = stack.pop() {
                check_work()?;
                if node.depth == 0 {
                    if boundaries[next_boundary].exact_root {
                        push(&mut intervals, exact_interval(&node.lower))?;
                    }
                    next_boundary += 1;
                }
                let count = node
                    .lower_variations
                    .checked_sub(node.upper_variations)
                    .ok_or(LocalFieldError::Undecided)?;
                if count == 0 {
                    continue;
                }
                let mut refinements = 0;
                loop {
                    // Deflated roots are no longer in this chain. A
                    // singleton for the original fiber must exclude them.
                    if count == 1
                        && refinements >= config.refinement_steps
                        && !(boundaries[next_boundary - 1].exact_root
                            && node.lower == boundaries[next_boundary - 1].value)
                        && !(boundaries[next_boundary].exact_root
                            && node.upper == boundaries[next_boundary].value)
                    {
                        push(
                            &mut intervals,
                            IsolatedRootInterval {
                                lower: node.lower,
                                upper: node.upper,
                                exact_root: None,
                                distinct_root_count: 1,
                            },
                        )?;
                        break;
                    }
                    if node.depth >= config.max_subdivision_depth {
                        return Ok(Outcome::DepthLimit(if count == 1 {
                            "selected fiber root refinement exceeded its depth limit"
                        } else {
                            "selected fiber root separation exceeded its depth limit"
                        }));
                    }
                    crate::work_budget::consume(crate::work_budget::WorkKind::RootRefinement, 1)?;
                    let midpoint = ((&node.lower + &node.upper) / Real::from(2_u8))
                        .map_err(|_| LocalFieldError::Undecided)?;
                    self.subdivisions = self.subdivisions.saturating_add(1);
                    if local_polynomial_sign_at(&sequence[0], &midpoint, field)? == Ordering::Equal
                    {
                        split_root = Some(midpoint);
                        break;
                    }
                    let middle = boundary_variations(&sequence, &midpoint, field)?;
                    let left = node
                        .lower_variations
                        .checked_sub(middle)
                        .ok_or(LocalFieldError::Undecided)?;
                    let right = middle
                        .checked_sub(node.upper_variations)
                        .ok_or(LocalFieldError::Undecided)?;
                    node.depth += 1;
                    if count == 1 {
                        if left == 1 {
                            node.upper = midpoint;
                            node.upper_variations = middle;
                        } else {
                            node.lower = midpoint;
                            node.lower_variations = middle;
                        }
                        refinements += 1;
                        continue;
                    }
                    // Both nonnegative differences sum to the parent
                    // count. The popped parent already freed one slot.
                    if left > 0 && right > 0 {
                        stack.try_reserve(2)?;
                    }
                    if right > 0 {
                        stack.push(Node {
                            lower: midpoint.clone(),
                            upper: node.upper,
                            lower_variations: middle,
                            upper_variations: node.upper_variations,
                            depth: node.depth,
                        });
                    }
                    if left > 0 {
                        stack.push(Node {
                            lower: node.lower,
                            upper: midpoint,
                            lower_variations: node.lower_variations,
                            upper_variations: middle,
                            depth: node.depth,
                        });
                    }
                    break;
                }
                if split_root.is_some() {
                    break;
                }
            }
            let Some(root) = split_root else {
                if let Some(last) = boundaries.last().filter(|b| b.exact_root) {
                    push(&mut intervals, exact_interval(&last.value))?;
                }
                return Ok(Outcome::Complete(intervals));
            };
            // The first row is the unchanged source. Consume it rather
            // than copying all its residues for destructive deflation.
            let source = sequence
                .into_iter()
                .next()
                .ok_or(LocalFieldError::Undecided)?;
            let (deflated, had_root) = deflate_local_polynomial_at_point(source, &root, field)?;
            if !had_root {
                return Err(LocalFieldError::Undecided);
            }
            fiber = deflated;
            // The split point is strictly interior to this partition.
            // Its two neighbors stay put on the next traversal.
            boundaries.try_reserve(1)?;
            boundaries.insert(
                next_boundary,
                Boundary {
                    value: root,
                    exact_root: true,
                },
            );
        }
    }
}

/// Every partition boundary must be a nonroot of the deflated polynomial.
fn boundary_variations(
    sequence: &[LocalPolynomial],
    point: &Real,
    field: &mut LocalAlgebraicField,
) -> Result<usize, LocalFieldError> {
    local_sturm_boundary_variations(sequence, point, field)?.ok_or(LocalFieldError::Undecided)
}
