//! Linear-solver adapter boundary for `hypersolve`.
//!
//! The problem model, residual expressions, and structural sparsity facts live
//! in exact `hyperreal::Real` space. This module is the named dense `f64`
//! adapter used by the current iterative solver. Keeping that boundary explicit
//! follows the exact-geometric-computation separation: approximate numerical
//! methods may be selected as adapters, but exact structure and combinatorial
//! facts must not be silently replaced by primitive-float predicates.

/// Reason the dense adapter could not return a usable numerical direction.
#[derive(Clone, Debug, PartialEq)]
pub enum LinearSolveError {
    /// The pivot or dogleg interpolation failed the adapter’s numerical acceptance test.
    Singular,
    /// Matrix dimensions and vector lengths do not describe the requested system.
    DimensionMismatch,
    /// An input coefficient, residual, or numerical option was NaN or infinite.
    NonFiniteInput,
    /// Finite inputs produced non-finite arithmetic in the proposal adapter.
    NonFiniteArithmetic,
}

/// Numerical adapter that produced a linear solve step.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LinearAdapterKind {
    /// Dense primitive-float normal-equation adapter.
    ///
    /// This is a lossy numerical edge. It is suitable for iteration steps and
    /// diagnostics, not for exact topology or symbolic rank decisions.
    DenseF64NormalEquations,
    /// Dense primitive-float BFGS direction adapter.
    ///
    /// This is a lossy quasi-Newton proposal edge, not an exact Hessian or
    /// convexity certificate.
    DenseF64BfgsDirection,
}

/// Precision boundary crossed by a linear-solver adapter.
///
/// Solver iterations may use approximate numerical adapters, but that adapter
/// status must remain visible to callers rather than becoming an implicit
/// backend mode. This mirrors the exact-geometric-computation separation
/// between exact symbolic/geometric structure and approximate numerical stages;
/// see the exact-geometric-computation model.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LinearAdapterPrecision {
    /// The adapter lowered exact residual/Jacobian data to primitive `f64`.
    LossyF64,
}

impl LinearAdapterKind {
    /// Return the precision boundary implied by this adapter.
    pub const fn precision(self) -> LinearAdapterPrecision {
        match self {
            Self::DenseF64NormalEquations | Self::DenseF64BfgsDirection => {
                LinearAdapterPrecision::LossyF64
            }
        }
    }

    /// Return whether this adapter crosses a lossy primitive-float boundary.
    pub const fn is_lossy(self) -> bool {
        matches!(self.precision(), LinearAdapterPrecision::LossyF64)
    }
}

/// Diagnostics returned by a linear-solver adapter.
///
/// These values describe the approximate adapter route, not a proof of exact
/// rank or feasibility. The pivot metadata exposes the Gaussian-elimination
/// choices needed to diagnose numerical stability. Exact or mixed backends
/// should add their own adapter variants rather than hiding
/// exact/approximate status behind the same report.
#[derive(Clone, Debug)]
pub struct LinearSolveReport {
    /// Adapter route used to compute the step.
    pub adapter: LinearAdapterKind,
    /// Whether the result crossed a lossy primitive-float boundary.
    pub lossy: bool,
    /// Solved system width. Normal steps pivot in the assembled numerical system.
    /// The BFGS direction reports gradient length and performs no rank test.
    pub rank_hint: Option<usize>,
    /// Supplied diagonal damping, trust radius or step limit for the selected route.
    pub damping: f64,
    /// Number of successful elimination pivots.
    pub pivot_count: usize,
    /// Number of row swaps performed during elimination.
    pub row_swaps: usize,
    /// Smallest absolute pivot accepted by the dense adapter.
    pub min_abs_pivot: Option<f64>,
    /// Largest absolute pivot accepted by the dense adapter.
    pub max_abs_pivot: Option<f64>,
}

impl LinearSolveReport {
    /// Return the precision boundary crossed by the adapter that produced this
    /// report.
    pub const fn precision(&self) -> LinearAdapterPrecision {
        self.adapter.precision()
    }

    /// Return whether this report came from a lossy primitive-float adapter.
    pub const fn is_lossy(&self) -> bool {
        self.adapter.is_lossy() || self.lossy
    }
}

/// Construct a numerical proposal direction and its adapter diagnostics.
pub trait LinearBackend {
    /// Solve a damped normal system through an explicit f64 adapter.
    ///
    /// Structural-dispatch note: a future hyperreal/hyperlattice backend should
    /// carry row sparsity, rank hints, scaling, and exact-rational denominator
    /// facts into the solve so dense primitive Gaussian elimination is only one
    /// selectable edge strategy.
    fn solve_damped_normal(
        &self,
        jacobian: &[Vec<f64>],
        residuals: &[f64],
        damping: f64,
    ) -> Result<(Vec<f64>, LinearSolveReport), LinearSolveError>;

    /// Solve one dense trust-region dogleg proposal step through `f64`.
    ///
    /// Select a Gauss–Newton step inside the radius, or a point on the
    /// steepest-descent and Gauss–Newton dogleg. Exact candidate replay
    /// establishes feasibility separately.
    fn solve_dogleg(
        &self,
        jacobian: &[Vec<f64>],
        residuals: &[f64],
        trust_radius: f64,
    ) -> Result<(Vec<f64>, LinearSolveReport), LinearSolveError>;

    /// Compute one dense BFGS proposal direction through `f64`.
    ///
    /// Multiply the supplied inverse-Hessian approximation by the negative
    /// gradient and clip its norm to the step limit (floored at binary64
    /// epsilon). The nonlinear solver owns the secant history and update.
    fn solve_bfgs_direction(
        &self,
        inverse_hessian: &[Vec<f64>],
        gradient: &[f64],
        step_limit: f64,
    ) -> Result<(Vec<f64>, LinearSolveReport), LinearSolveError>;
}

/// Stateless binary64 implementation of the three dense proposal operations.
#[derive(Clone, Debug, Default)]
pub struct DenseLinearBackend;

impl LinearBackend for DenseLinearBackend {
    /// Solve the dense damped normal equations in binary64 and report pivot diagnostics. Input shapes and finite arithmetic are checked before returning a proposal.
    fn solve_damped_normal(
        &self,
        jacobian: &[Vec<f64>],
        residuals: &[f64],
        damping: f64,
    ) -> Result<(Vec<f64>, LinearSolveReport), LinearSolveError> {
        if jacobian.len() != residuals.len() {
            return Err(LinearSolveError::DimensionMismatch);
        }
        let Some(width) = jacobian.first().map(Vec::len) else {
            check_finite_input(jacobian, residuals, damping)?;
            return Ok((
                Vec::new(),
                LinearSolveReport {
                    adapter: LinearAdapterKind::DenseF64NormalEquations,
                    lossy: true,
                    rank_hint: Some(0),
                    damping,
                    pivot_count: 0,
                    row_swaps: 0,
                    min_abs_pivot: None,
                    max_abs_pivot: None,
                },
            ));
        };
        if jacobian.iter().any(|row| row.len() != width) {
            return Err(LinearSolveError::DimensionMismatch);
        }
        check_finite_input(jacobian, residuals, damping)?;

        let mut normal = vec![vec![0.0; width]; width];
        let mut rhs = vec![0.0; width];
        for (row, residual) in jacobian.iter().zip(residuals) {
            for i in 0..width {
                rhs[i] -= row[i] * residual;
                for j in 0..width {
                    normal[i][j] += row[i] * row[j];
                }
            }
        }
        for (i, row) in normal.iter_mut().enumerate() {
            row[i] += damping;
        }

        let (step, diagnostics) = solve_dense(normal, rhs)?;
        Ok((
            step,
            LinearSolveReport {
                adapter: LinearAdapterKind::DenseF64NormalEquations,
                lossy: true,
                rank_hint: Some(width),
                damping,
                pivot_count: diagnostics.pivot_count,
                row_swaps: diagnostics.row_swaps,
                min_abs_pivot: diagnostics.min_abs_pivot,
                max_abs_pivot: diagnostics.max_abs_pivot,
            },
        ))
    }

    /// Solve the undamped normal system and follow the dogleg up to the
    /// supplied radius, floored at binary64 epsilon. The report keeps the
    /// supplied radius. An unusable pivot or degenerate interpolation gives
    /// [`LinearSolveError::Singular`]. A nonfinite input or arithmetic
    /// result has its own diagnostic. The step is a numerical proposal.
    fn solve_dogleg(
        &self,
        jacobian: &[Vec<f64>],
        residuals: &[f64],
        trust_radius: f64,
    ) -> Result<(Vec<f64>, LinearSolveReport), LinearSolveError> {
        if jacobian.len() != residuals.len() {
            return Err(LinearSolveError::DimensionMismatch);
        }
        let Some(width) = jacobian.first().map(Vec::len) else {
            check_finite_input(jacobian, residuals, trust_radius)?;
            return Ok((
                Vec::new(),
                LinearSolveReport {
                    adapter: LinearAdapterKind::DenseF64NormalEquations,
                    lossy: true,
                    rank_hint: Some(0),
                    damping: trust_radius,
                    pivot_count: 0,
                    row_swaps: 0,
                    min_abs_pivot: None,
                    max_abs_pivot: None,
                },
            ));
        };
        if jacobian.iter().any(|row| row.len() != width) {
            return Err(LinearSolveError::DimensionMismatch);
        }
        check_finite_input(jacobian, residuals, trust_radius)?;

        let (normal, gradient) = normal_matrix_and_gradient(jacobian, residuals);
        let rhs = gradient.iter().map(|value| -*value).collect::<Vec<_>>();
        let (gauss_newton, diagnostics) = solve_dense(normal.clone(), rhs)?;
        let radius = trust_radius.max(f64::EPSILON);
        let step = dogleg_step(&normal, &gradient, &gauss_newton, radius)?;
        Ok((
            step,
            LinearSolveReport {
                adapter: LinearAdapterKind::DenseF64NormalEquations,
                lossy: true,
                rank_hint: Some(width),
                damping: trust_radius,
                pivot_count: diagnostics.pivot_count,
                row_swaps: diagnostics.row_swaps,
                min_abs_pivot: diagnostics.min_abs_pivot,
                max_abs_pivot: diagnostics.max_abs_pivot,
            },
        ))
    }

    /// Multiply the supplied square inverse-Hessian estimate by the negative gradient and clip the binary64 direction to the floored step limit.
    fn solve_bfgs_direction(
        &self,
        inverse_hessian: &[Vec<f64>],
        gradient: &[f64],
        step_limit: f64,
    ) -> Result<(Vec<f64>, LinearSolveReport), LinearSolveError> {
        if inverse_hessian.len() != gradient.len()
            || inverse_hessian
                .iter()
                .any(|row| row.len() != gradient.len())
        {
            return Err(LinearSolveError::DimensionMismatch);
        }
        check_finite_input(inverse_hessian, gradient, step_limit)?;
        let mut step = mat_vec(inverse_hessian, gradient)
            .into_iter()
            .map(|value| -value)
            .collect::<Vec<_>>();
        let step_norm = finite_arithmetic(norm2(&step))?;
        let limit = step_limit.max(f64::EPSILON);
        if step_norm > limit {
            step = scaled(&step, limit / step_norm);
        }
        Ok((
            step,
            LinearSolveReport {
                adapter: LinearAdapterKind::DenseF64BfgsDirection,
                lossy: true,
                rank_hint: Some(gradient.len()),
                damping: step_limit,
                pivot_count: 0,
                row_swaps: 0,
                min_abs_pivot: None,
                max_abs_pivot: None,
            },
        ))
    }
}

/// Validate caller-supplied scalars and entries after shape checks and before arithmetic.
fn check_finite_input(
    matrix: &[Vec<f64>],
    vector: &[f64],
    parameter: f64,
) -> Result<(), LinearSolveError> {
    if !parameter.is_finite()
        || !matrix
            .iter()
            .flatten()
            .chain(vector)
            .all(|value| value.is_finite())
    {
        return Err(LinearSolveError::NonFiniteInput);
    }
    Ok(())
}

/// Reject a nonfinite intermediate produced by the dense proposal arithmetic.
pub(crate) fn finite_arithmetic(value: f64) -> Result<f64, LinearSolveError> {
    if value.is_finite() {
        Ok(value)
    } else {
        Err(LinearSolveError::NonFiniteArithmetic)
    }
}

/// Return the computed vector only if every component is finite.
fn finite_vector(values: Vec<f64>) -> Result<Vec<f64>, LinearSolveError> {
    for &value in &values {
        finite_arithmetic(value)?;
    }
    Ok(values)
}

/// Accumulate JᵀJ and Jᵀr from aligned, equal-width rows in input order.
fn normal_matrix_and_gradient(
    jacobian: &[Vec<f64>],
    residuals: &[f64],
) -> (Vec<Vec<f64>>, Vec<f64>) {
    let width = jacobian.first().map(Vec::len).unwrap_or(0);
    let mut normal = vec![vec![0.0; width]; width];
    let mut gradient = vec![0.0; width];
    for (row, residual) in jacobian.iter().zip(residuals) {
        for i in 0..width {
            gradient[i] += row[i] * residual;
            for j in 0..width {
                normal[i][j] += row[i] * row[j];
            }
        }
    }
    (normal, gradient)
}

/// Select the Gauss–Newton, scaled-gradient or interpolated dogleg direction within the
/// numerical trust radius. Reject nonfinite intermediates and degenerate interpolation.
fn dogleg_step(
    normal: &[Vec<f64>],
    gradient: &[f64],
    gauss_newton: &[f64],
    trust_radius: f64,
) -> Result<Vec<f64>, LinearSolveError> {
    if finite_arithmetic(norm2(gauss_newton))? <= trust_radius {
        return Ok(gauss_newton.to_vec());
    }
    let gradient_norm_sq = finite_arithmetic(dot(gradient, gradient))?;
    // The Newton point is outside the radius. A small positive squared
    // length still defines a direction. Epsilon measures spacing at one
    // and has no relation to the units of this least-squares objective.
    if gradient_norm_sq == 0.0 {
        return Err(LinearSolveError::Singular);
    }
    let normal_gradient = mat_vec(normal, gradient);
    let curvature = finite_arithmetic(dot(gradient, &normal_gradient))?;
    if curvature <= 0.0 {
        return finite_vector(scaled(
            gradient,
            finite_arithmetic(-trust_radius / gradient_norm_sq.sqrt())?,
        ));
    }
    let alpha = finite_arithmetic(gradient_norm_sq / curvature)?;
    let cauchy = scaled(gradient, -alpha);
    let cauchy_norm = finite_arithmetic(norm2(&cauchy))?;
    if cauchy_norm >= trust_radius {
        return Ok(scaled(&cauchy, trust_radius / cauchy_norm));
    }
    let segment = gauss_newton
        .iter()
        .zip(&cauchy)
        .map(|(gn, sd)| gn - sd)
        .collect::<Vec<_>>();
    let a = finite_arithmetic(dot(&segment, &segment))?;
    let b = finite_arithmetic(2.0 * dot(&cauchy, &segment))?;
    let c = finite_arithmetic(dot(&cauchy, &cauchy) - trust_radius * trust_radius)?;
    let discriminant = finite_arithmetic(b * b - 4.0 * a * c)?;
    if a == 0.0 || discriminant < 0.0 {
        return Err(LinearSolveError::Singular);
    }
    let tau = finite_arithmetic(
        finite_arithmetic(-b + discriminant.sqrt())? / finite_arithmetic(2.0 * a)?,
    )?;
    finite_vector(
        cauchy
            .iter()
            .zip(segment)
            .map(|(sd, direction)| sd + tau * direction)
            .collect(),
    )
}

/// Multiply a dense matrix by a vector in column order, using their shared prefix.
pub(crate) fn mat_vec(matrix: &[Vec<f64>], vector: &[f64]) -> Vec<f64> {
    matrix
        .iter()
        .map(|row| row.iter().zip(vector).map(|(a, x)| a * x).sum())
        .collect()
}

/// Accumulate the binary64 dot product over the shared vector length.
pub(crate) fn dot(left: &[f64], right: &[f64]) -> f64 {
    left.iter()
        .zip(right)
        .map(|(left, right)| left * right)
        .sum()
}

/// Use the square root of the sum of binary64 squares for the linear adapter’s checked
/// norm. Squaring can overflow before the square root.
fn norm2(vector: &[f64]) -> f64 {
    dot(vector, vector).sqrt()
}

/// Allocate a vector of the componentwise binary64 products with the scale.
fn scaled(vector: &[f64], scale: f64) -> Vec<f64> {
    vector.iter().map(|value| value * scale).collect()
}

/// Elimination statistics for a successful dense solve.
#[derive(Clone, Debug, Default, PartialEq)]
struct DensePivotDiagnostics {
    /// Accepted pivots so far.
    pivot_count: usize,
    /// Row exchanges performed to bring pivots to the diagonal.
    row_swaps: usize,
    /// Smallest accepted absolute pivot, absent before the first pivot.
    min_abs_pivot: Option<f64>,
    /// Largest accepted absolute pivot, absent before the first pivot.
    max_abs_pivot: Option<f64>,
}

impl DensePivotDiagnostics {
    /// Count one accepted pivot, its row exchange and its pre-normalization magnitude.
    fn record_pivot(&mut self, abs_pivot: f64, swapped: bool) {
        self.pivot_count += 1;
        if swapped {
            self.row_swaps += 1;
        }
        self.min_abs_pivot = Some(
            self.min_abs_pivot
                .map_or(abs_pivot, |current| current.min(abs_pivot)),
        );
        self.max_abs_pivot = Some(
            self.max_abs_pivot
                .map_or(abs_pivot, |current| current.max(abs_pivot)),
        );
    }
}

/// Solve a square system by Gauss–Jordan elimination with largest-magnitude column
/// pivots. Reject pivots at or below binary64 epsilon and nonfinite arithmetic.
fn solve_dense(
    mut matrix: Vec<Vec<f64>>,
    mut rhs: Vec<f64>,
) -> Result<(Vec<f64>, DensePivotDiagnostics), LinearSolveError> {
    let n = rhs.len();
    let mut diagnostics = DensePivotDiagnostics::default();
    for &value in matrix.iter().flatten().chain(&rhs) {
        finite_arithmetic(value)?;
    }
    for pivot in 0..n {
        let mut best = pivot;
        let mut best_abs = matrix[pivot][pivot].abs();
        for (row, values) in matrix.iter().enumerate().skip(pivot + 1) {
            let candidate = values[pivot].abs();
            if candidate > best_abs {
                best = row;
                best_abs = candidate;
            }
        }
        if best_abs <= f64::EPSILON {
            return Err(LinearSolveError::Singular);
        }
        diagnostics.record_pivot(best_abs, best != pivot);
        if best != pivot {
            matrix.swap(best, pivot);
            rhs.swap(best, pivot);
        }
        let pivot_value = matrix[pivot][pivot];
        for value in matrix[pivot].iter_mut().skip(pivot) {
            *value = finite_arithmetic(*value / pivot_value)?;
        }
        let pivot_tail = matrix[pivot][pivot..].to_vec();
        rhs[pivot] = finite_arithmetic(rhs[pivot] / pivot_value)?;
        for row in 0..n {
            if row == pivot {
                continue;
            }
            let factor = matrix[row][pivot];
            if factor == 0.0 {
                continue;
            }
            for (value, pivot_value) in matrix[row].iter_mut().skip(pivot).zip(&pivot_tail) {
                *value = finite_arithmetic(*value - factor * pivot_value)?;
            }
            rhs[row] = finite_arithmetic(rhs[row] - factor * rhs[pivot])?;
        }
    }
    Ok((rhs, diagnostics))
}
