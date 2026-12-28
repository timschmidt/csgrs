//! Numerical proposal iteration, exact modified-Newton seeds and solver-local history.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};

use hyperreal::Real;

use crate::diagnostics::{
    ConvergenceReason, ProposalEngineKind, ProposalEnginePrecision, ProposalEngineReport,
    ProposalPreprocessingReport, SolveReport,
};
use crate::direct::{
    equality_substitution_classes, find_equality_substitutions, solve_direct_affine_equalities,
    solve_direct_univariate_quadratic_equalities,
};
use crate::eval::{
    DenseEstimateError, EvalError, ResidualEvaluation, check_projection, context_from_problem,
    dense_estimate, weighted_dense_residuals,
};
use crate::jacobian::proposal_jacobian;
use crate::linalg::{
    DenseLinearBackend, LinearBackend, LinearSolveError, LinearSolveReport, dot, finite_arithmetic,
    mat_vec,
};
use crate::model::{Problem, Variable, VariableId};
use crate::real_interval::strict_compare_reals;
use crate::symbolic::SymbolId;

/// Iteration limits, numerical stopping thresholds and proposal-engine selection.
#[derive(Clone, Debug)]
pub struct SolverConfig {
    /// Maximum number of dense proposal iterations after preprocessing.
    pub max_iterations: usize,
    /// Stop when the Euclidean norm of the projected weighted residuals is at most this threshold.
    pub residual_tolerance: Real,
    /// Stop before applying a proposed step whose projected norm is at most this threshold.
    pub step_tolerance: Real,
    /// Normal-equation damping, dogleg trust radius or BFGS step-length limit, depending on the engine.
    pub damping: Real,
    /// Numerical engine used to propose coordinates. Damped least squares,
    /// Levenberg–Marquardt, modified Newton and the equality-SQP relaxation
    /// share a damped normal step. Powell hybrid and dogleg use the dogleg
    /// trust-region step. BFGS maintains a dense inverse Hessian across steps.
    pub proposal_engine: ProposalEngineKind,
    /// Dragged-parameter proposal weights for
    /// [`ProposalEngineKind::ModifiedNewtonLeastSquares`].
    ///
    /// These rows model the SolveSpace-style "prefer this edited parameter
    /// target" behavior as lossy proposal-only soft rows. They never become
    /// exact proof obligations; final acceptance still requires exact residual
    /// replay.
    pub dragged_parameters: Vec<DraggedParameterWeight>,
}

impl Default for SolverConfig {
    /// Use 32 iterations, binary64-derived tolerances of 1e-9 and damping of 1e-6.
    fn default() -> Self {
        Self {
            max_iterations: 32,
            residual_tolerance: real_from_dense_solver_f64(1.0e-9),
            step_tolerance: real_from_dense_solver_f64(1.0e-9),
            damping: real_from_dense_solver_f64(1.0e-6),
            proposal_engine: ProposalEngineKind::DampedLeastSquares,
            dragged_parameters: Vec::new(),
        }
    }
}

/// Proposal-only weight pulling one variable toward a dragged target.
///
/// The row added to the dense modified-Newton proposal is
/// `weight * (variable - target)`. It is intentionally not inserted into the
/// exact [`Problem`]: this mirrors SolveSpace-style interactive dragging while
/// preserving the exact-decision rule that approximate proposal aids are not topology or
/// feasibility evidence.
#[derive(Clone, Debug, PartialEq)]
pub struct DraggedParameterWeight {
    /// Variable to bias during proposal generation.
    pub variable: VariableId,
    /// Desired proposal target value.
    pub target: Real,
    /// Strictly positive proposal weight.
    pub weight: Real,
}

/// Owned starting problem and numerical proposal configuration.
#[derive(Clone, Debug)]
pub struct SolverState {
    /// Variable values provide the initial point for iteration.
    pub problem: Problem,
    /// Engine, stopping conditions and optional drag targets.
    pub config: SolverConfig,
}

/// Preserve a scalar stop across expression evaluation, weighted rows and Jacobian fallback.
fn evaluation_stop(error: EvalError) -> ConvergenceReason {
    if error.is_cancelled() {
        ConvergenceReason::Cancelled
    } else {
        ConvergenceReason::EvaluationFailed
    }
}

/// Run the configured numerical engine from the supplied state. The convergence
/// reason describes the proposal loop. Exact feasibility requires candidate replay.
/// If an active weighted residual cannot be projected, the report retains the
/// evaluated exact rows and stops before testing convergence or solving a step.
///
/// An observed scalar stop during a required projection returns
/// [`ConvergenceReason::Cancelled`], including cached controls and active
/// drag requests. Keep the flag set until return and clear it before retrying.
/// These checks do not interrupt every exact preprocessing or linear algebra step.
///
/// Fixed values participate in residuals. Only free coordinates enter the
/// linear solve, rank hints, step norm and BFGS history. If all coordinates
/// are fixed, a residual above tolerance gives a zero-length step.
/// Coordinate updates compare the trial value with the original inclusive bounds.
/// A clipped coordinate retains the exact endpoint, which must have a finite
/// binary64 estimate for further iteration. Unresolved bound comparisons stop
/// the update with the last evaluated residuals. Bounds apply to updates, so
/// an initial point that meets the numerical stopping test still needs validation.
pub fn solve_damped_least_squares(mut state: SolverState) -> SolveReport {
    let backend = DenseLinearBackend;
    let mut last_residuals = Vec::new();
    let mut linear_reports = Vec::new();
    let proposal_engine = proposal_engine_report(state.config.proposal_engine);
    let mut preprocessing = {
        let rows = dragged_parameter_dense_rows(&state.problem, &state.config);
        if rows.cancelled {
            return SolveReport {
                reason: ConvergenceReason::Cancelled,
                iterations: 0,
                proposal_engine,
                residuals: last_residuals,
                linear_reports,
                preprocessing: ProposalPreprocessingReport {
                    requested: true,
                    completed: false,
                    dragged_parameter_weights: rows.residuals.len(),
                    invalid_dragged_parameter_weights: rows.invalid_count,
                    ..ProposalPreprocessingReport::not_requested()
                },
            };
        }
        proposal_preprocessing_report(&state.problem, &state.config, &rows)
    };
    let mut seeded_symbols =
        apply_modified_newton_affine_seeds(&mut state.problem, &state.config, &mut preprocessing);
    apply_modified_newton_quadratic_seeds(
        &mut state.problem,
        &state.config,
        &mut preprocessing,
        &mut seeded_symbols,
    );
    apply_modified_newton_substitution_seeds(
        &mut state.problem,
        &state.config,
        &mut preprocessing,
        &mut seeded_symbols,
    );
    if !proposal_engine.supported {
        return SolveReport {
            reason: ConvergenceReason::UnsupportedProposalEngine,
            iterations: 0,
            proposal_engine,
            residuals: last_residuals,
            linear_reports,
            preprocessing,
        };
    }
    let controls = [
        &state.config.residual_tolerance,
        &state.config.step_tolerance,
        &state.config.damping,
    ]
    .map(|value| dense_estimate(value, &[]));
    let [Ok(residual_tolerance), Ok(step_tolerance), Ok(damping)] = controls else {
        return SolveReport {
            reason: if controls.contains(&Err(DenseEstimateError::Cancelled)) {
                ConvergenceReason::Cancelled
            } else {
                ConvergenceReason::EvaluationFailed
            },
            iterations: 0,
            proposal_engine,
            residuals: last_residuals,
            linear_reports,
            preprocessing,
        };
    };
    let free_count = state.problem.variables.iter().filter(|v| !v.fixed).count();
    let mut bfgs = BfgsHistory::default();

    for iteration in 0..state.config.max_iterations {
        let analysis = state.problem.analyze();
        let context = context_from_problem(&state.problem);
        let residuals = match analysis.evaluate_residuals(&context) {
            Ok(value) => value,
            Err(error) => {
                return SolveReport {
                    reason: evaluation_stop(error),
                    iterations: iteration,
                    proposal_engine,
                    residuals: last_residuals,
                    linear_reports,
                    preprocessing,
                };
            }
        };
        let dragged_rows = dragged_parameter_dense_rows(&state.problem, &state.config);
        let numeric = match dragged_rows.joined_residuals(&residuals) {
            Ok(value) => value,
            Err(error) => {
                return SolveReport {
                    reason: evaluation_stop(error),
                    iterations: iteration,
                    proposal_engine,
                    residuals,
                    linear_reports,
                    preprocessing,
                };
            }
        };
        let norm = numeric.iter().copied().fold(0.0, f64::hypot);
        last_residuals = residuals;
        if norm <= residual_tolerance {
            return SolveReport {
                reason: ConvergenceReason::Converged,
                iterations: iteration,
                proposal_engine,
                residuals: last_residuals,
                linear_reports,
                preprocessing,
            };
        }

        let mut jacobian = match proposal_jacobian(&analysis, &context) {
            Ok(value) => value,
            Err(error) => {
                return SolveReport {
                    reason: evaluation_stop(error),
                    iterations: iteration,
                    proposal_engine,
                    residuals: last_residuals,
                    linear_reports,
                    preprocessing,
                };
            }
        };
        jacobian.extend(dragged_rows.jacobian);
        // Compact constraint and drag rows together in the same free-variable
        // order used to apply the step and record the realized BFGS displacement.
        if free_count != state.problem.variables.len() {
            for row in &mut jacobian {
                let mut dest = 0;
                for (src, variable) in state.problem.variables.iter().enumerate() {
                    if !variable.fixed {
                        row[dest] = row[src];
                        dest += 1;
                    }
                }
                row.truncate(free_count);
            }
        }
        let step_result = match state.config.proposal_engine {
            ProposalEngineKind::PowellHybrid | ProposalEngineKind::Dogleg => {
                backend.solve_dogleg(&jacobian, &numeric, damping)
            }
            ProposalEngineKind::Bfgs => bfgs.propose(&backend, &jacobian, &numeric, damping),
            ProposalEngineKind::DampedLeastSquares
            | ProposalEngineKind::LevenbergMarquardt
            | ProposalEngineKind::ModifiedNewtonLeastSquares
            | ProposalEngineKind::Sqp => backend.solve_damped_normal(&jacobian, &numeric, damping),
        };
        let (step, linear_report) = match step_result {
            Ok(result) => result,
            Err(error) => {
                return SolveReport {
                    reason: match error {
                        LinearSolveError::NonFiniteInput => ConvergenceReason::NonFiniteLinearInput,
                        LinearSolveError::NonFiniteArithmetic => {
                            ConvergenceReason::NonFiniteLinearArithmetic
                        }
                        LinearSolveError::Singular | LinearSolveError::DimensionMismatch => {
                            ConvergenceReason::LinearSolveFailed
                        }
                    },
                    iterations: iteration,
                    proposal_engine,
                    residuals: last_residuals,
                    linear_reports,
                    preprocessing,
                };
            }
        };
        linear_reports.push(linear_report);
        let step_norm = step.iter().copied().fold(0.0, f64::hypot);
        if step_norm <= step_tolerance {
            return SolveReport {
                reason: ConvergenceReason::StepTooSmall,
                iterations: iteration,
                proposal_engine,
                residuals: last_residuals,
                linear_reports,
                preprocessing,
            };
        }
        for (i, (variable, delta)) in state
            .problem
            .variables
            .iter_mut()
            .filter(|v| !v.fixed)
            .zip(step)
            .enumerate()
        {
            if let Err(reason) =
                apply_dense_displacement(variable, delta, bfgs.displacement.get_mut(i))
            {
                return SolveReport {
                    reason,
                    iterations: iteration,
                    proposal_engine,
                    residuals: last_residuals,
                    linear_reports,
                    preprocessing,
                };
            }
        }
    }

    SolveReport {
        reason: ConvergenceReason::MaxIterations,
        iterations: state.config.max_iterations,
        proposal_engine,
        residuals: last_residuals,
        linear_reports,
        preprocessing,
    }
}

/// Record the requested engine and the precision of its available proposal adapter.
fn proposal_engine_report(requested: ProposalEngineKind) -> ProposalEngineReport {
    if requested.is_implemented() {
        ProposalEngineReport {
            requested,
            used: Some(requested),
            precision: ProposalEnginePrecision::LossyF64,
            supported: true,
        }
    } else {
        ProposalEngineReport {
            requested,
            used: None,
            precision: ProposalEnginePrecision::Unsupported,
            supported: false,
        }
    }
}

/// Count substitution, affine and quadratic candidates on the initial model. A failed
/// inspection retains the counts completed before it.
fn proposal_preprocessing_report(
    problem: &Problem,
    config: &SolverConfig,
    dragged_rows: &DraggedParameterDenseRows,
) -> ProposalPreprocessingReport {
    let requested = config.proposal_engine;
    if requested != ProposalEngineKind::ModifiedNewtonLeastSquares {
        return ProposalPreprocessingReport::not_requested();
    }
    let analysis = problem.analyze();
    let substitutions = match find_equality_substitutions(&analysis) {
        Ok(substitutions) => substitutions.len(),
        Err(_) => {
            return ProposalPreprocessingReport {
                requested: true,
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
                dragged_parameter_weights: dragged_rows.residuals.len(),
                invalid_dragged_parameter_weights: dragged_rows.invalid_count,
                completed: false,
            };
        }
    };
    let affine_soluble = match solve_direct_affine_equalities(&analysis) {
        Ok(solutions) => solutions.len(),
        Err(_) => {
            return ProposalPreprocessingReport {
                requested: true,
                equality_substitutions: substitutions,
                substitution_seed_classes: 0,
                rejected_substitution_seed_classes: 0,
                substitution_seed_assignments: 0,
                affine_soluble_alone_rows: 0,
                quadratic_soluble_alone_rows: 0,
                affine_seed_assignments: 0,
                rejected_affine_seed_assignments: 0,
                quadratic_seed_assignments: 0,
                rejected_quadratic_seed_assignments: 0,
                dragged_parameter_weights: dragged_rows.residuals.len(),
                invalid_dragged_parameter_weights: dragged_rows.invalid_count,
                completed: false,
            };
        }
    };
    let quadratic_soluble = match solve_direct_univariate_quadratic_equalities(&analysis) {
        Ok(solutions) => solutions.len(),
        Err(_) => {
            return ProposalPreprocessingReport {
                requested: true,
                equality_substitutions: substitutions,
                substitution_seed_classes: 0,
                rejected_substitution_seed_classes: 0,
                substitution_seed_assignments: 0,
                affine_soluble_alone_rows: affine_soluble,
                quadratic_soluble_alone_rows: 0,
                affine_seed_assignments: 0,
                rejected_affine_seed_assignments: 0,
                quadratic_seed_assignments: 0,
                rejected_quadratic_seed_assignments: 0,
                dragged_parameter_weights: dragged_rows.residuals.len(),
                invalid_dragged_parameter_weights: dragged_rows.invalid_count,
                completed: false,
            };
        }
    };
    ProposalPreprocessingReport {
        requested: true,
        equality_substitutions: substitutions,
        substitution_seed_classes: 0,
        rejected_substitution_seed_classes: 0,
        substitution_seed_assignments: 0,
        affine_soluble_alone_rows: affine_soluble,
        quadratic_soluble_alone_rows: quadratic_soluble,
        affine_seed_assignments: 0,
        rejected_affine_seed_assignments: 0,
        quadratic_seed_assignments: 0,
        rejected_quadratic_seed_assignments: 0,
        dragged_parameter_weights: dragged_rows.residuals.len(),
        invalid_dragged_parameter_weights: dragged_rows.invalid_count,
        completed: true,
    }
}

/// Assign direct affine roots to free variables with certified admissible bounds and
/// remember their symbols for later seed stages.
fn apply_modified_newton_affine_seeds(
    problem: &mut Problem,
    config: &SolverConfig,
    preprocessing: &mut ProposalPreprocessingReport,
) -> BTreeSet<SymbolId> {
    let mut seeded = BTreeSet::new();
    if config.proposal_engine != ProposalEngineKind::ModifiedNewtonLeastSquares {
        return seeded;
    }
    let solutions = {
        let analysis = problem.analyze();
        solve_direct_affine_equalities(&analysis)
    };
    let Ok(solutions) = solutions else {
        return seeded;
    };
    for solution in solutions {
        let Some(variable_index) = problem
            .variables
            .iter()
            .position(|variable| variable.symbol == solution.symbol)
        else {
            preprocessing.rejected_affine_seed_assignments += 1;
            continue;
        };
        let variable = &mut problem.variables[variable_index];
        if variable.fixed
            || value_within_bounds(
                &solution.value,
                variable.lower.as_ref(),
                variable.upper.as_ref(),
            ) != Some(true)
        {
            preprocessing.rejected_affine_seed_assignments += 1;
            continue;
        }
        variable.value = solution.value;
        seeded.insert(solution.symbol);
        preprocessing.affine_seed_assignments += 1;
    }
    seeded
}

/// Apply a uniquely admitted quadratic root only to an unseeded free variable. Record
/// skipped candidates in the preprocessing report.
fn apply_modified_newton_quadratic_seeds(
    problem: &mut Problem,
    config: &SolverConfig,
    preprocessing: &mut ProposalPreprocessingReport,
    seeded_symbols: &mut BTreeSet<SymbolId>,
) {
    if config.proposal_engine != ProposalEngineKind::ModifiedNewtonLeastSquares {
        return;
    }
    let solutions = {
        let analysis = problem.analyze();
        solve_direct_univariate_quadratic_equalities(&analysis)
    };
    let Ok(solutions) = solutions else {
        return;
    };
    for solution in solutions {
        if seeded_symbols.contains(&solution.symbol) {
            preprocessing.rejected_quadratic_seed_assignments += 1;
            continue;
        }
        let Some(variable_index) = problem
            .variables
            .iter()
            .position(|variable| variable.symbol == solution.symbol)
        else {
            preprocessing.rejected_quadratic_seed_assignments += 1;
            continue;
        };
        let variable = &mut problem.variables[variable_index];
        let Some(root) = branch_safe_quadratic_seed_root(&solution.roots, variable) else {
            preprocessing.rejected_quadratic_seed_assignments += 1;
            continue;
        };
        variable.value = root;
        seeded_symbols.insert(solution.symbol);
        preprocessing.quadratic_seed_assignments += 1;
    }
}

/// Select an exact quadratic soluble-alone seed only when bounds choose a branch.
///
/// SolveSpace-style preprocessing can use "soluble alone" equations to improve
/// the starting point before Newton iteration, but the exact EGC boundary still
/// treats this as proposal construction rather than proof. A univariate
/// quadratic with two real roots is branch-ambiguous unless the retained exact
/// variable bounds admit exactly one root. This helper therefore accepts the
/// unique admissible root, rejects fixed variables, and rejects both
/// zero-admissible and multi-admissible cases without consulting primitive
/// floating order. Candidate acceptance remains exact residual replay after the
/// proposal step.
fn branch_safe_quadratic_seed_root(roots: &[Real], variable: &Variable) -> Option<Real> {
    if variable.fixed {
        return None;
    }
    let mut selected = None;
    for root in roots {
        if value_within_bounds(root, variable.lower.as_ref(), variable.upper.as_ref())? {
            if selected.is_some() {
                return None;
            }
            selected = Some(root);
        }
    }
    selected.cloned()
}

/// Seed each nontrivial equality class atomically. Fixed and previously seeded
/// members already establish their offsets through the representative proof.
/// Retain their expressions and cancellation signals, check every member's
/// bounds, then install any missing free coordinates. A rejected class leaves
/// the proposal and its earlier seeds intact.
fn apply_modified_newton_substitution_seeds(
    problem: &mut Problem,
    config: &SolverConfig,
    preprocessing: &mut ProposalPreprocessingReport,
    seeded_symbols: &mut BTreeSet<SymbolId>,
) {
    if config.proposal_engine != ProposalEngineKind::ModifiedNewtonLeastSquares {
        return;
    }
    let classes = {
        let analysis = problem.analyze();
        let Ok(substitutions) = find_equality_substitutions(&analysis) else {
            return;
        };
        let Ok(classes) = equality_substitution_classes(&substitutions) else {
            return;
        };
        classes
    };
    let symbol_to_variable = problem
        .variables
        .iter()
        .enumerate()
        .map(|(index, variable)| (variable.symbol, index))
        .collect::<BTreeMap<_, _>>();

    for class in classes.into_components() {
        if class.members.len() < 2 {
            continue;
        }
        let Some(representative_value) =
            substitution_representative_seed(problem, &symbol_to_variable, &class, seeded_symbols)
        else {
            preprocessing.rejected_substitution_seed_classes += 1;
            continue;
        };
        let mut proposed = Vec::new();
        let mut rejected = false;
        for member in &class.members {
            let Some(&variable_index) = symbol_to_variable.get(&member.symbol) else {
                rejected = true;
                break;
            };
            let variable = &problem.variables[variable_index];
            let value = if variable.fixed || seeded_symbols.contains(&member.symbol) {
                variable.value.clone()
            } else {
                representative_value.clone() + member.offset_from_representative.clone()
            };
            if value_within_bounds(&value, variable.lower.as_ref(), variable.upper.as_ref())
                != Some(true)
            {
                rejected = true;
                break;
            }
            proposed.push((variable_index, member.symbol, value));
        }
        if rejected {
            preprocessing.rejected_substitution_seed_classes += 1;
            continue;
        }
        for (variable_index, symbol, value) in proposed {
            if problem.variables[variable_index].fixed {
                continue;
            }
            problem.variables[variable_index].value = value;
            seeded_symbols.insert(symbol);
            preprocessing.substitution_seed_assignments += 1;
        }
        preprocessing.substitution_seed_classes += 1;
    }
}

/// Pick the exact representative value used to seed one substitution class.
///
/// Each anchor implies `representative = value - offset`. Keep the first
/// implied value and require every other anchor to agree structurally or
/// by strict comparison. Both disagreement and undecided equality stop the
/// seed. Only unanchored classes can fall back from the current representative
/// to the intersection of translated bounds. Residual replay still determines
/// feasibility of the resulting proposal.
fn substitution_representative_seed(
    problem: &Problem,
    symbol_to_variable: &BTreeMap<SymbolId, usize>,
    class: &crate::direct::EqualitySubstitutionClass,
    seeded_symbols: &BTreeSet<SymbolId>,
) -> Option<Real> {
    let mut anchored: Option<Real> = None;
    for member in &class.members {
        let variable = problem
            .variables
            .get(*symbol_to_variable.get(&member.symbol)?)?;
        if seeded_symbols.contains(&member.symbol) || variable.fixed {
            let representative_value =
                variable.value.clone() - member.offset_from_representative.clone();
            if let Some(existing) = &anchored {
                if existing != &representative_value
                    && strict_compare_reals(existing, &representative_value)
                        != Some(Ordering::Equal)
                {
                    return None;
                }
            } else {
                anchored = Some(representative_value);
            }
        }
    }
    if anchored.is_some() {
        return anchored;
    }
    let representative = class
        .members
        .iter()
        .find(|member| member.symbol == class.representative)?;
    let variable = problem
        .variables
        .get(*symbol_to_variable.get(&representative.symbol)?)?;
    let current_representative_value =
        variable.value.clone() - representative.offset_from_representative.clone();
    if substitution_class_candidate_feasible(
        &current_representative_value,
        problem,
        symbol_to_variable,
        class,
    ) {
        return Some(current_representative_value);
    }
    substitution_representative_bound_seed(problem, symbol_to_variable, class)
}

/// Choose an exact representative value from retained member bounds.
///
/// An unanchored substitution class such as `x = y + c` is still branch-free,
/// but arbitrary initial coordinates can put every member outside its retained
/// bounds. Following the exact-geometric-computation model, this helper constructs only a
/// proposal seed: it intersects the exact representative-space bounds induced
/// by every class member and returns an exact endpoint when the intersection
/// is nonempty. The later residual replay remains the proof boundary.
fn substitution_representative_bound_seed(
    problem: &Problem,
    symbol_to_variable: &BTreeMap<SymbolId, usize>,
    class: &crate::direct::EqualitySubstitutionClass,
) -> Option<Real> {
    let mut lower: Option<Real> = None;
    let mut upper: Option<Real> = None;
    for member in &class.members {
        let variable = problem
            .variables
            .get(*symbol_to_variable.get(&member.symbol)?)?;
        if variable.fixed {
            return None;
        }
        if let Some(member_lower) = &variable.lower {
            let representative_lower =
                member_lower.clone() - member.offset_from_representative.clone();
            lower = Some(match lower {
                Some(existing) => max_exact_bound(existing, representative_lower)?,
                None => representative_lower,
            });
        }
        if let Some(member_upper) = &variable.upper {
            let representative_upper =
                member_upper.clone() - member.offset_from_representative.clone();
            upper = Some(match upper {
                Some(existing) => min_exact_bound(existing, representative_upper)?,
                None => representative_upper,
            });
        }
    }
    if let (Some(lower), Some(upper)) = (&lower, &upper)
        && matches!(
            strict_compare_reals(lower, upper),
            Some(Ordering::Greater) | None
        )
    {
        return None;
    }
    lower.or(upper)
}

/// Test whether a proposed unanchored representative yields an admissible free value
/// for every known member.
fn substitution_class_candidate_feasible(
    representative_value: &Real,
    problem: &Problem,
    symbol_to_variable: &BTreeMap<SymbolId, usize>,
    class: &crate::direct::EqualitySubstitutionClass,
) -> bool {
    class.members.iter().all(|member| {
        let Some(variable) = symbol_to_variable
            .get(&member.symbol)
            .and_then(|index| problem.variables.get(*index))
        else {
            return false;
        };
        if variable.fixed {
            return false;
        }
        let value = representative_value.clone() + member.offset_from_representative.clone();
        value_within_bounds(&value, variable.lower.as_ref(), variable.upper.as_ref()) == Some(true)
    })
}

/// Choose the larger retained exact lower bound, preferring the left at equality. An
/// undecided comparison declines the seed.
fn max_exact_bound(left: Real, right: Real) -> Option<Real> {
    match strict_compare_reals(&left, &right)? {
        Ordering::Less => Some(right),
        Ordering::Equal | Ordering::Greater => Some(left),
    }
}

/// Choose the smaller retained exact upper bound, preferring the left at equality. An
/// undecided comparison declines the seed.
fn min_exact_bound(left: Real, right: Real) -> Option<Real> {
    match strict_compare_reals(&left, &right)? {
        Ordering::Greater => Some(right),
        Ordering::Equal | Ordering::Less => Some(left),
    }
}

/// Prove closed-bound membership. Either side can exclude the value even
/// when the other side is undecided. Both sides must admit it for inclusion.
fn value_within_bounds(value: &Real, lower: Option<&Real>, upper: Option<&Real>) -> Option<bool> {
    let mut admitted = Some(true);
    for (bound, excluded) in [(lower, Ordering::Less), (upper, Ordering::Greater)] {
        if let Some(bound) = bound {
            match strict_compare_reals(value, bound) {
                Some(order) if order == excluded => return Some(false),
                Some(_) => {}
                None => admitted = None,
            }
        }
    }
    admitted
}

/// Additional numerical rows for accepted drag requests and counts for the preprocessing report.
#[derive(Clone, Debug, Default)]
struct DraggedParameterDenseRows {
    /// Stop immediately if a requested drag projection was cancelled.
    cancelled: bool,
    /// Binary64 projection of each exact weighted displacement, absent on overflow.
    residuals: Vec<Option<f64>>,
    /// One row per accepted request with its weight in the dragged coordinate column.
    jacobian: Vec<Vec<f64>>,
    /// Number of requests omitted because the variable, weight or projection was inapplicable.
    invalid_count: usize,
}

impl DraggedParameterDenseRows {
    /// Append all accepted drag residuals to the hard rows, failing if a required projection is missing.
    fn joined_residuals(&self, constraints: &[ResidualEvaluation]) -> Result<Vec<f64>, EvalError> {
        if self.cancelled {
            return Err(EvalError::Cancelled);
        }
        let mut values = weighted_dense_residuals(constraints)?;
        for estimate in &self.residuals {
            values.push(estimate.ok_or(EvalError::DenseSolverEstimateUnavailable(
                "weighted drag residual is not f64-estimable",
            ))?);
        }
        Ok(values)
    }
}

/// Build modified-Newton soft rows for free variables with a certified positive weight
/// and a positive binary64 weight estimate. Retain missing residual projections for the
/// convergence check.
/// A stop on an applicable drag retains the completed prefix for diagnostics
/// and prevents use of the partial rows for a solve.
fn dragged_parameter_dense_rows(
    problem: &Problem,
    config: &SolverConfig,
) -> DraggedParameterDenseRows {
    if config.proposal_engine != ProposalEngineKind::ModifiedNewtonLeastSquares {
        return DraggedParameterDenseRows::default();
    }
    let mut rows = DraggedParameterDenseRows::default();
    for dragged in &config.dragged_parameters {
        let Some(variable) = problem.variables.get(dragged.variable.0 as usize) else {
            rows.invalid_count += 1;
            continue;
        };
        if variable.fixed {
            rows.invalid_count += 1;
            continue;
        }
        if check_projection(&dragged.weight).is_err() {
            rows.cancelled = true;
            break;
        }
        let positive =
            strict_compare_reals(&dragged.weight, &Real::zero()) == Some(Ordering::Greater);
        if !positive {
            if check_projection(&dragged.weight).is_err() {
                rows.cancelled = true;
                break;
            }
            rows.invalid_count += 1;
            continue;
        }
        let weight = match dense_estimate(&dragged.weight, &[]) {
            Ok(weight) if weight > 0.0 => weight,
            Err(DenseEstimateError::Cancelled) => {
                rows.cancelled = true;
                break;
            }
            _ => {
                rows.invalid_count += 1;
                continue;
            }
        };
        let mut row = vec![0.0; problem.variables.len()];
        row[dragged.variable.0 as usize] = weight;
        let residual = (&variable.value - &dragged.target) * &dragged.weight;
        match dense_estimate(
            &residual,
            &[&variable.value, &dragged.target, &dragged.weight],
        ) {
            Ok(estimate) => rows.residuals.push(Some(estimate)),
            Err(DenseEstimateError::Unavailable) => rows.residuals.push(None),
            Err(DenseEstimateError::Cancelled) => {
                rows.cancelled = true;
                break;
            }
        }
        rows.jacobian.push(row);
    }
    rows
}

/// Clip the rounded trial coordinate to the original inclusive bounds. Keep a
/// selected endpoint exactly and project the realized displacement for the secant update.
/// Inconsistent or undecided bounds fail before the new coordinate is stored.
/// A zero step at a provably admissible coordinate preserves the exact value.
/// The caller supplies only free variables in the reduced step order.
fn apply_dense_displacement(
    variable: &mut Variable,
    delta: f64,
    secant_displacement: Option<&mut f64>,
) -> Result<(), ConvergenceReason> {
    use ConvergenceReason::{EvaluationFailed, NonFiniteLinearArithmetic};
    if delta == 0.0
        && value_within_bounds(
            &variable.value,
            variable.lower.as_ref(),
            variable.upper.as_ref(),
        ) == Some(true)
    {
        if let Some(slot) = secant_displacement {
            *slot = 0.0;
        }
        return Ok(());
    }
    let projection_failure = |error| match error {
        DenseEstimateError::Cancelled => ConvergenceReason::Cancelled,
        DenseEstimateError::Unavailable => EvaluationFailed,
    };
    let current = dense_estimate(&variable.value, &[]).map_err(projection_failure)?;
    let rounded = current + delta;
    let bounded = variable.lower.is_some() || variable.upper.is_some();
    let mut next = match Real::try_from(rounded) {
        Ok(value) => value,
        Err(_) if bounded => {
            // A finite sum outside binary64 can still clip to a representable bound.
            let current = Real::try_from(current).map_err(|_| NonFiniteLinearArithmetic)?;
            current + Real::try_from(delta).map_err(|_| NonFiniteLinearArithmetic)?
        }
        Err(_) => return Err(NonFiniteLinearArithmetic),
    };
    let lower = variable.lower.as_ref();
    let upper = variable.upper.as_ref();
    let above_lower = value_within_bounds(&next, lower, None);
    let below_upper = value_within_bounds(&next, None, upper);
    if (above_lower, below_upper) != (Some(true), Some(true)) {
        let endpoint = match (above_lower, below_upper) {
            (Some(false), _) => lower,
            (_, Some(false)) => upper,
            _ => None,
        }
        .ok_or(EvaluationFailed)?;
        // The chosen endpoint must also satisfy the opposite bound.
        if value_within_bounds(endpoint, lower, upper) != Some(true) {
            return Err(EvaluationFailed);
        }
        dense_estimate(endpoint, &[]).map_err(projection_failure)?;
        next = endpoint.clone();
    } else if !rounded.is_finite() {
        return Err(NonFiniteLinearArithmetic);
    }
    if let Some(slot) = secant_displacement {
        *slot = dense_estimate(&(&next - &variable.value), &[&next, &variable.value]).map_err(
            |error| match error {
                DenseEstimateError::Cancelled => ConvergenceReason::Cancelled,
                DenseEstimateError::Unavailable => NonFiniteLinearArithmetic,
            },
        )?;
    }
    variable.value = next;
    Ok(())
}

/// Binary64 secant history for the BFGS engine. Other engines leave all buffers empty.
#[derive(Default)]
struct BfgsHistory {
    /// Symmetric approximation to the inverse Hessian, initialized to the identity.
    inverse_hessian: Vec<Vec<f64>>,
    /// Last weighted residual gradient, consumed by the next secant update.
    previous_gradient: Option<Vec<f64>>,
    /// Realized displacement of the free coordinates after clipping to bounds.
    displacement: Vec<f64>,
}

impl BfgsHistory {
    /// Update from the accepted secant pair, then request a norm-limited direction.
    fn propose(
        &mut self,
        backend: &DenseLinearBackend,
        jacobian: &[Vec<f64>],
        residuals: &[f64],
        limit: f64,
    ) -> Result<(Vec<f64>, LinearSolveReport), LinearSolveError> {
        let gradient = dense_gradient(jacobian, residuals);
        if let Some(previous) = &self.previous_gradient {
            let change: Vec<_> = gradient
                .iter()
                .zip(previous)
                .map(|(new, old)| new - old)
                .collect();
            update_inverse_hessian_bfgs(&mut self.inverse_hessian, &self.displacement, &change)?;
        } else {
            let width = gradient.len();
            self.inverse_hessian = identity_matrix(width);
            self.displacement.resize(width, 0.0);
        }
        let direction = backend.solve_bfgs_direction(&self.inverse_hessian, &gradient, limit)?;
        self.previous_gradient = Some(gradient);
        Ok(direction)
    }
}

/// Accumulate Jᵀr in free-variable order for the current weighted constraint and drag rows.
fn dense_gradient(jacobian: &[Vec<f64>], residuals: &[f64]) -> Vec<f64> {
    let width = jacobian.first().map(Vec::len).unwrap_or(0);
    let mut gradient = vec![0.0; width];
    for (row, residual) in jacobian.iter().zip(residuals) {
        for column in 0..width {
            gradient[column] += row[column] * residual;
        }
    }
    gradient
}

/// Initialize the inverse-Hessian approximation with unit diagonal and zero off-diagonal entries.
fn identity_matrix(width: usize) -> Vec<Vec<f64>> {
    let mut matrix = vec![vec![0.0; width]; width];
    for (index, row) in matrix.iter_mut().enumerate() {
        row[index] = 1.0;
    }
    matrix
}

/// Apply the inverse BFGS rank-two update to a symmetric matrix.
/// With v = s/(yᵀs), the new matrix is (I−vyᵀ)H(I−yvᵀ) + vsᵀ.
/// Curvature at or below the engine's epsilon threshold skips the update.
/// Nonfinite arithmetic stops the proposal before this private history is reused.
fn update_inverse_hessian_bfgs(
    h: &mut [Vec<f64>],
    s: &[f64],
    y: &[f64],
) -> Result<(), LinearSolveError> {
    let curvature = finite_arithmetic(dot(y, s))?;
    if curvature <= f64::EPSILON {
        return Ok(());
    }
    let hy = mat_vec(h, y);
    let yhy = finite_arithmetic(dot(y, &hy))?;
    let v: Vec<_> = s.iter().map(|x| x / curvature).collect();
    for i in 0..h.len() {
        for j in 0..=i {
            let entry =
                finite_arithmetic(h[i][j] + v[i] * (s[j] + yhy * v[j] - hy[j]) - hy[i] * v[j])?;
            h[i][j] = entry;
            h[j][i] = entry;
        }
    }
    Ok(())
}

/// Convert the finite binary64 literals used for default options to their exact dyadic values.
fn real_from_dense_solver_f64(value: f64) -> Real {
    Real::try_from(value).expect("solver defaults are finite dyadic dense-solver values")
}

/// The clipped endpoint and the starting coordinate round to the same binary64.
/// BFGS must receive their actual displacement when it forms the next secant pair.
#[test]
fn clipped_secant_uses_the_difference_of_exact_coordinates() {
    let gap = Real::from(2).powi_i64(-60).unwrap();
    let endpoint = Real::one() - &gap;
    let mut variable = Variable::new(VariableId(0), "x", Real::one() + &gap)
        .with_bounds(Some(endpoint.clone()), None);
    let mut secant = 0.0;
    apply_dense_displacement(&mut variable, -1.0, Some(&mut secant)).unwrap();
    assert_eq!(variable.value, endpoint);
    assert_eq!(secant, -2.0_f64.powi(-59));
}

/// Reject a stopped current coordinate or clipped endpoint before publishing
/// either the updated scalar or the corresponding BFGS displacement.
#[test]
fn interrupted_displacement_preserves_coordinate_and_secant() {
    use std::sync::{Arc, atomic::AtomicBool};
    let stop = Arc::new(AtomicBool::new(true));
    for clip in [false, true] {
        let mut variable = Variable::new(VariableId(0), "x", Real::one());
        if clip {
            let mut lower = Real::zero();
            lower.abort(stop.clone());
            variable.lower = Some(lower);
        } else {
            variable.value.abort(stop.clone());
        }
        let mut secant = 3.0;
        let result = apply_dense_displacement(&mut variable, -2.0, Some(&mut secant));
        assert_eq!(result, Err(ConvergenceReason::Cancelled));
        assert_eq!(variable.value, Real::one());
        assert_eq!(secant, 3.0);
    }
}

/// A prior free seed retains its own expression and stop flag. Unproved
/// anchor agreement must leave the offset member and seed set untouched.
#[test]
fn substitution_preserves_prior_seed_and_requires_anchor_proof() {
    use crate::{Constraint, Expr};
    use std::sync::{Arc, atomic::AtomicBool};

    let a = Real::from(2).sqrt().unwrap();
    let b = Real::from(3).sqrt().unwrap();
    let s = Real::one().sin();
    let c = Real::one().cos();
    for (left, mut right) in [
        (&a + &b, &b + &a),
        (Real::one(), &s * &s + &c * &c),
        (a.clone(), b.clone()),
    ] {
        let stop = Arc::new(AtomicBool::new(false));
        right.abort(stop.clone());
        let agrees = strict_compare_reals(&left, &right) == Some(Ordering::Equal);
        let mut problem = Problem::default();
        problem.add_variable("x", left.clone());
        problem.add_variable("y", right.clone());
        problem.add_variable("z", Real::from(19));
        problem.variables[0].fixed = true;
        let x = Expr::anonymous_symbol(SymbolId(0));
        let y = Expr::anonymous_symbol(SymbolId(1));
        let z = Expr::anonymous_symbol(SymbolId(2));
        problem.add_constraint(Constraint::equality("xy", x - y.clone()));
        problem.add_constraint(Constraint::equality("zy", z - y - Expr::int(1)));

        let mut seeded = BTreeSet::from([SymbolId(1)]);
        let mut report = ProposalPreprocessingReport::not_requested();
        apply_modified_newton_substitution_seeds(
            &mut problem,
            &SolverConfig {
                proposal_engine: ProposalEngineKind::ModifiedNewtonLeastSquares,
                ..Default::default()
            },
            &mut report,
            &mut seeded,
        );
        assert_eq!(problem.variables[0].value, left);
        let prior = &problem.variables[1].value;
        assert_eq!(prior, &right);
        assert!(Arc::ptr_eq(prior.abort_signal().unwrap(), &stop));
        assert_eq!(report.substitution_seed_classes, usize::from(agrees));
        assert_eq!(
            report.rejected_substitution_seed_classes,
            usize::from(!agrees)
        );
        assert_eq!(
            report.substitution_seed_assignments,
            if agrees { 2 } else { 0 }
        );
        if agrees {
            assert_eq!(problem.variables[2].value, left + Real::one());
            assert_eq!(seeded, BTreeSet::from([SymbolId(1), SymbolId(2)]));
        } else {
            assert_eq!(problem.variables[2].value, Real::from(19));
            assert_eq!(seeded, BTreeSet::from([SymbolId(1)]));
        }
    }
}
