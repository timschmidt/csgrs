//! Global collocation of planar points by a nonperiodic NURBS with fixed control weights.
//! The dense weighted basis matrix has one row per parameter and one column per
//! control. The two coordinate solves share elimination and replay their residuals.
//! Uniform fits can reuse the rational matrix across data sets. For n points, its
//! storage alone is quadratic in n. The solver work budget covers charged operations
//! and cancellation and does not bound the size of this matrix or its scalar expressions.

use hypersolve::{BareissError, PredicateCertainty, solve_dense_linear_system_bareiss_multi_rhs};
use std::cmp::Ordering;
use std::sync::{Mutex, OnceLock};
use triomphe::Arc;

use crate::policy::resolve_certified_operation;
use crate::storage;
use crate::{
    CurveContext, CurveError, CurveFamily2, CurveOperation2, CurveOutcome, ExactCurveError,
    ExactCurveResult, NurbsCurve2, Point2, Real, UncertaintyReason,
};

/// Binary precision exponent supplied to the dense pivot and residual predicates.
const INTERPOLATION_SOLVE_PRECISION: i32 = -128;
/// FIFO capacity in systems, independent of the number of coefficients per system.
const MAX_RETAINED_UNIFORM_INTERPOLATION_SYSTEMS: usize = 8;

/// Process-wide cache of unit-weight systems on uniform rational parameters. Coordinates
/// appear only in the right-hand sides and therefore do not participate in this key.
static UNIFORM_INTERPOLATION_SYSTEMS: OnceLock<Mutex<Vec<Arc<InterpolationSystem>>>> =
    OnceLock::new();

/// Choose the positive increment between successive interpolation parameters.
#[derive(Clone, Copy)]
enum DistanceParameterization {
    /// Use the Euclidean distance between adjacent data points.
    ChordLength,
    /// Use the square root of that distance.
    Centripetal,
}

/// A single shared owner keeps all four vectors alive. Only the degree
/// and number of uniformly spaced samples determine their contents.
struct InterpolationSystem {
    /// Spline degree used for the averaged knots and basis recurrence.
    degree: usize,
    /// Number of data points, basis functions and equations.
    point_count: usize,
    /// Unit weights of the uniform polynomial fit.
    control_weights: Vec<Real>,
    /// Clamped knot vector averaged from the uniform parameters on [0, 1].
    knots: Vec<Real>,
    /// Weighted basis evaluations, indexed first by sample then by control.
    coefficient_matrix: Vec<Vec<Real>>,
    /// Nonzero row sums multiplying the corresponding affine data coordinates.
    denominators: Vec<Real>,
}

impl NurbsCurve2 {
    /// Globally interpolates exact points at exact, strictly increasing parameters.
    ///
    /// A clamped knot vector is derived by the standard averaging construction.
    /// Unit control weights produce a polynomial B-spline represented by the
    /// NURBS carrier. Supply more points than the positive degree and one strictly
    /// increasing parameter per point. A singular system or undecidable residual
    /// fails the fit. An enclosing [`crate::evaluate_under`] reports terminal use.
    ///
    /// All interpolation constructors assemble or reuse a dense square matrix
    /// with one row per sample. Its entries alone require quadratic storage.
    /// Refused matrix, control or cache storage blocks the fit with
    /// [`UncertaintyReason::StorageUnavailable`]. A new attempt can reuse a
    /// completed uniform system. Scalar operations can require additional
    /// storage outside those checks.
    /// An active solver work denial or cancellation returns an interpolation
    /// blocker with reason [`UncertaintyReason::BudgetExhausted`].
    pub fn interpolate_global(
        degree: usize,
        data_points: Vec<Point2>,
        parameters: Vec<Real>,
    ) -> crate::ExactCurveResult<NurbsCurve2> {
        Self::interpolate_global_with_policy(
            degree,
            data_points,
            parameters,
            &crate::policy::principal_context(),
        )
        .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::interpolate_global`] under an explicit predicate policy.
    pub(crate) fn interpolate_global_with_policy(
        degree: usize,
        data_points: Vec<Point2>,
        parameters: Vec<Real>,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<NurbsCurve2>> {
        resolve_interpolation(policy, |attempt| {
            let knots = averaged_interpolation_knots(degree, &data_points, &parameters, attempt)?;
            interpolate_with_inputs(
                degree,
                data_points,
                parameters,
                unit_weights(knots.len() - degree - 1)?,
                knots,
                attempt,
            )
        })
    }

    /// Globally interpolates exact points at uniformly spaced exact parameters.
    ///
    /// Uses unit weights and parameters from zero to one inclusive. Fits of the
    /// same degree and size can share a rational collocation matrix. Each fit
    /// solves and replays its own coordinates under the active predicate policy.
    /// Degree, storage and work constraints follow [`Self::interpolate_global`].
    pub fn interpolate_uniform(
        degree: usize,
        data_points: Vec<Point2>,
    ) -> crate::ExactCurveResult<NurbsCurve2> {
        Self::interpolate_uniform_with_policy(
            degree,
            data_points,
            &crate::policy::principal_context(),
        )
        .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::interpolate_uniform`] under an explicit predicate policy.
    pub(crate) fn interpolate_uniform_with_policy(
        degree: usize,
        data_points: Vec<Point2>,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<NurbsCurve2>> {
        resolve_interpolation(policy, |attempt| {
            let system = uniform_interpolation_system(degree, &data_points, attempt)?;
            interpolate_with_precomputed_system(
                degree,
                data_points,
                storage::proof_slots(storage::copy(&system.control_weights))
                    .map_err(blocked_interpolation)?,
                storage::proof_slots(storage::copy(&system.knots))
                    .map_err(blocked_interpolation)?,
                &system.coefficient_matrix,
                &system.denominators,
                attempt,
            )
        })
    }

    /// Globally interpolates using exact Euclidean chord-length parameters.
    /// Adjacent points must be provably separated. Normalize cumulative chord
    /// lengths to [0, 1], then use the fit described by [`Self::interpolate_global`].
    pub fn interpolate_chord_length(
        degree: usize,
        data_points: Vec<Point2>,
    ) -> crate::ExactCurveResult<NurbsCurve2> {
        Self::interpolate_chord_length_with_policy(
            degree,
            data_points,
            &crate::policy::principal_context(),
        )
        .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::interpolate_chord_length`] under an explicit predicate policy.
    pub(crate) fn interpolate_chord_length_with_policy(
        degree: usize,
        data_points: Vec<Point2>,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<NurbsCurve2>> {
        resolve_interpolation(policy, |attempt| {
            interpolate_distance_parameterized(
                degree,
                data_points,
                DistanceParameterization::ChordLength,
                attempt,
            )
        })
    }

    /// Globally interpolates using exact centripetal parameters.
    /// Normalize cumulative square roots of successive Euclidean chord lengths
    /// to [0, 1] and fit as in [`Self::interpolate_global`]. A zero increment is
    /// invalid and an undecidable sign blocks the fit.
    pub fn interpolate_centripetal(
        degree: usize,
        data_points: Vec<Point2>,
    ) -> crate::ExactCurveResult<NurbsCurve2> {
        Self::interpolate_centripetal_with_policy(
            degree,
            data_points,
            &crate::policy::principal_context(),
        )
        .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::interpolate_centripetal`] under an explicit predicate policy.
    pub(crate) fn interpolate_centripetal_with_policy(
        degree: usize,
        data_points: Vec<Point2>,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<NurbsCurve2>> {
        resolve_interpolation(policy, |attempt| {
            interpolate_distance_parameterized(
                degree,
                data_points,
                DistanceParameterization::Centripetal,
                attempt,
            )
        })
    }

    /// Interpolates with explicit exact parameters, control weights, and knots.
    ///
    /// The fixed control weights make this a linear homogeneous interpolation
    /// problem. Every solved coordinate is replayed against the coefficient
    /// matrix by `hypersolve`. Those rows are the exact homogenized authored
    /// point constraints. The row denominators must be nonzero and each residual
    /// must be accepted under the active policy. Terminal decisions qualify the
    /// enclosing observation. Storage and work constraints follow
    /// [`Self::interpolate_global`].
    ///
    /// Supply one parameter and weight per point, more points than the positive
    /// degree, and a nondecreasing knot vector of length points + degree + 1.
    /// The first and last parameters must match the active knot-domain endpoints.
    /// Rows use the right-hand span at interior knots and the final span at
    /// the upper endpoint. At a discontinuity, replay the authored sample with
    /// [`Self::point_at_side`] and [`crate::CurveParameterSide2::Right`].
    /// Unsided evaluation there requires equal limits.
    pub fn interpolate_with_parameters_and_knots(
        degree: usize,
        data_points: Vec<Point2>,
        parameters: Vec<Real>,
        control_weights: Vec<Real>,
        knots: Vec<Real>,
    ) -> crate::ExactCurveResult<NurbsCurve2> {
        Self::interpolate_with_parameters_and_knots_with_policy(
            degree,
            data_points,
            parameters,
            control_weights,
            knots,
            &crate::policy::principal_context(),
        )
        .map(crate::CurveOutcome::into_value)
    }

    /// [`Self::interpolate_with_parameters_and_knots`] under an explicit predicate policy.
    pub(crate) fn interpolate_with_parameters_and_knots_with_policy(
        degree: usize,
        data_points: Vec<Point2>,
        parameters: Vec<Real>,
        control_weights: Vec<Real>,
        knots: Vec<Real>,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveOutcome<NurbsCurve2>> {
        resolve_interpolation(policy, |attempt| {
            interpolate_with_inputs(
                degree,
                data_points,
                parameters,
                control_weights,
                knots,
                attempt,
            )
        })
    }
}

/// Attribute an active solver denial to interpolation, including cancellation detected
/// while waiting to reuse or publish a uniform system.
fn check_interpolation_work() -> ExactCurveResult<()> {
    ExactCurveError::decided_for(
        CurveOperation2::Interpolation,
        CurveFamily2::Nurbs,
        crate::policy::decided_after_work(()),
    )
}

/// Admit a complete interpolation buffer before writing the first entry.
/// Check for work denial between rows of a large collocation matrix.
fn interpolation_workspace<T>(count: usize) -> ExactCurveResult<Vec<T>> {
    check_interpolation_work()?;
    storage::proof_slots(storage::workspace(count)).map_err(blocked_interpolation)
}

/// Give each control weight one for a polynomial fit on the NURBS carrier.
fn unit_weights(count: usize) -> ExactCurveResult<Vec<Real>> {
    let mut weights = interpolation_workspace(count)?;
    weights.resize(count, Real::one());
    Ok(weights)
}

/// Observe the whole fit under its caller’s policy. A denied solve cannot publish a
/// curve or be reported as an ordinary geometric or pivot failure.
fn resolve_interpolation(
    policy: &CurveContext,
    evaluate: impl FnOnce(&CurveContext) -> ExactCurveResult<NurbsCurve2>,
) -> ExactCurveResult<CurveOutcome<NurbsCurve2>> {
    check_interpolation_work()?;
    let result = resolve_certified_operation(policy, evaluate);
    check_interpolation_work()?;
    result
}

/// Validate the authored chart, assemble its weighted basis rows, and solve both coordinates.
fn interpolate_with_inputs(
    degree: usize,
    data_points: Vec<Point2>,
    parameters: Vec<Real>,
    control_weights: Vec<Real>,
    knots: Vec<Real>,
    policy: &CurveContext,
) -> ExactCurveResult<NurbsCurve2> {
    validate_interpolation_inputs(
        degree,
        &data_points,
        &parameters,
        &control_weights,
        &knots,
        policy,
    )?;
    let coefficient_matrix = build_interpolation_coefficient_matrix(
        degree,
        data_points.len(),
        &parameters,
        &control_weights,
        &knots,
        policy,
    )?;
    let denominators = interpolation_denominators(&coefficient_matrix, policy)?;
    interpolate_with_precomputed_system(
        degree,
        data_points,
        control_weights,
        knots,
        &coefficient_matrix,
        &denominators,
        policy,
    )
}

/// Materialize one dense row per sample in its authored parameter order.
fn build_interpolation_coefficient_matrix(
    degree: usize,
    point_count: usize,
    parameters: &[Real],
    control_weights: &[Real],
    knots: &[Real],
    policy: &CurveContext,
) -> ExactCurveResult<Vec<Vec<Real>>> {
    let mut rows = interpolation_workspace(point_count)?;
    let mut workspace = BasisWorkspace {
        basis: interpolation_workspace(degree + 1)?,
        left: interpolation_workspace(degree + 1)?,
        right: interpolation_workspace(degree + 1)?,
    };
    for parameter in parameters {
        rows.push(workspace.weighted_basis_row(
            degree,
            knots,
            control_weights,
            parameter,
            policy,
        )?);
    }
    Ok(rows)
}

/// Sum each homogeneous weight row and require a nonzero denominator at the sample.
fn interpolation_denominators(
    coefficient_matrix: &[Vec<Real>],
    policy: &CurveContext,
) -> ExactCurveResult<Vec<Real>> {
    let mut denominators = interpolation_workspace(coefficient_matrix.len())?;
    for row in coefficient_matrix {
        let denominator = row.iter().fold(Real::zero(), |sum, value| sum + value);
        certify_interpolation_denominator(&denominator, policy)?;
        denominators.push(denominator);
    }
    Ok(denominators)
}

/// Scale the two right-hand sides by the row denominators. Use the replayed affine
/// solutions as the control net and apply ordinary NURBS admission to the result.
/// Reuse the consumed sample vector. A refusal at any point drops both the
/// completed prefix and the remaining samples before a curve can escape.
fn interpolate_with_precomputed_system(
    degree: usize,
    data_points: Vec<Point2>,
    control_weights: Vec<Real>,
    knots: Vec<Real>,
    coefficient_matrix: &[Vec<Real>],
    denominators: &[Real],
    policy: &CurveContext,
) -> ExactCurveResult<NurbsCurve2> {
    debug_assert_eq!(data_points.len(), coefficient_matrix.len());
    debug_assert_eq!(data_points.len(), denominators.len());
    let mut rhs_x = interpolation_workspace(data_points.len())?;
    let mut rhs_y = interpolation_workspace(data_points.len())?;
    for (point, denominator) in data_points.iter().zip(denominators) {
        rhs_x.push(point.x() * denominator);
        rhs_y.push(point.y() * denominator);
    }
    check_interpolation_work()?;
    let [x_solution, y_solution] =
        solve_interpolation_coordinates_bareiss(coefficient_matrix, &[rhs_x, rhs_y], policy)?;
    let mut control_points = data_points;
    debug_assert_eq!(control_points.len(), x_solution.len());
    debug_assert_eq!(control_points.len(), y_solution.len());
    for (point, (x, y)) in control_points
        .iter_mut()
        .zip(x_solution.into_iter().zip(y_solution))
    {
        *point = Point2::try_new(x, y).map_err(|cause| {
            ExactCurveError::invalid(CurveOperation2::Interpolation, CurveFamily2::Nurbs, cause)
        })?;
    }
    let curve = NurbsCurve2::try_new_raw(degree, control_points, control_weights, knots, policy)
        .map_err(remap_interpolation_error)?;
    Ok(curve)
}

/// Reuse or build the uniformly spaced rational coefficient system. Build outside the
/// mutex, then reuse a racing winner or evict the oldest of eight entries.
fn uniform_interpolation_system(
    degree: usize,
    data_points: &[Point2],
    policy: &CurveContext,
) -> ExactCurveResult<Arc<InterpolationSystem>> {
    let point_count = data_points.len();
    let systems = UNIFORM_INTERPOLATION_SYSTEMS.get_or_init(|| Mutex::new(Vec::new()));
    if let Some(system) = systems
        .lock()
        .expect("uniform interpolation system cache mutex poisoned")
        .iter()
        .find(|system| system.degree == degree && system.point_count == point_count)
    {
        check_interpolation_work()?;
        return Ok(Arc::clone(system));
    }

    let parameters = uniform_interpolation_parameters(point_count)?;
    let knots = averaged_interpolation_knots(degree, data_points, &parameters, policy)?;
    let control_weights = unit_weights(knots.len() - degree - 1)?;
    validate_interpolation_inputs(
        degree,
        data_points,
        &parameters,
        &control_weights,
        &knots,
        policy,
    )?;
    let coefficient_matrix = build_interpolation_coefficient_matrix(
        degree,
        point_count,
        &parameters,
        &control_weights,
        &knots,
        policy,
    )?;
    let denominators = interpolation_denominators(&coefficient_matrix, policy)?;
    let system = storage::proof_owner(InterpolationSystem {
        degree,
        point_count,
        control_weights,
        knots,
        coefficient_matrix,
        denominators,
    })
    .map_err(blocked_interpolation)?;

    let mut systems = systems
        .lock()
        .expect("uniform interpolation system cache mutex poisoned");
    check_interpolation_work()?;
    if let Some(retained) = systems
        .iter()
        .find(|retained| retained.degree == degree && retained.point_count == point_count)
    {
        return Ok(Arc::clone(retained));
    }
    if systems.len() == MAX_RETAINED_UNIFORM_INTERPOLATION_SYSTEMS {
        let _ = systems.remove(0);
    } else {
        storage::proof_slots(storage::reserve_for_append(&mut systems, 1))
            .map_err(blocked_interpolation)?;
        check_interpolation_work()?;
    }
    systems.push(Arc::clone(&system));
    Ok(system)
}

/// Solve both columns with shared fraction-free elimination and its available fallback.
/// Observe terminal use and reject any failed residual row before returning controls.
fn solve_interpolation_coordinates_bareiss(
    coefficient_matrix: &[Vec<Real>],
    right_hand_sides: &[Vec<Real>; 2],
    policy: &CurveContext,
) -> ExactCurveResult<[Vec<Real>; 2]> {
    let evidence = solve_dense_linear_system_bareiss_multi_rhs(
        coefficient_matrix,
        right_hand_sides,
        INTERPOLATION_SOLVE_PRECISION,
        policy.predicate_policy(),
    )
    .map_err(interpolation_solve_error)?;
    if evidence.certainty == PredicateCertainty::Approximate {
        policy.observe_approximate_512();
    }
    for replay in &evidence.residual_replays {
        if !replay.accepted {
            let row = replay
                .rows
                .iter()
                .find(|row| !matches!(row.sign, hyperreal::RealSign::Zero))
                .map_or(0, |row| row.row_index);
            return Err(ExactCurveError::invalid(
                CurveOperation2::Interpolation,
                CurveFamily2::Nurbs,
                CurveError::InconsistentNurbsInterpolationSolution { row },
            ));
        }
    }
    Ok(evidence
        .solutions
        .try_into()
        .expect("two right-hand sides were supplied"))
}

/// Construct a unit-weight fit with averaged knots at the normalized distance parameters.
fn interpolate_distance_parameterized(
    degree: usize,
    data_points: Vec<Point2>,
    parameterization: DistanceParameterization,
    policy: &CurveContext,
) -> ExactCurveResult<NurbsCurve2> {
    let parameters = distance_interpolation_parameters(&data_points, parameterization, policy)?;
    let knots = averaged_interpolation_knots(degree, &data_points, &parameters, policy)?;
    interpolate_with_inputs(
        degree,
        data_points,
        parameters,
        unit_weights(knots.len() - degree - 1)?,
        knots,
        policy,
    )
}

/// Accumulate strictly positive chord or square-root-chord increments and normalize
/// by their sum. The first and last samples have parameters zero and one.
fn distance_interpolation_parameters(
    data_points: &[Point2],
    parameterization: DistanceParameterization,
    policy: &CurveContext,
) -> ExactCurveResult<Vec<Real>> {
    if data_points.len() < 2 {
        return Err(invalid_interpolation());
    }
    let mut increments = interpolation_workspace(data_points.len() - 1)?;
    for pair in data_points.windows(2) {
        let chord = pair[0].distance_squared(&pair[1]).sqrt().map_err(|cause| {
            ExactCurveError::invalid(
                CurveOperation2::Interpolation,
                CurveFamily2::Nurbs,
                cause.into(),
            )
        })?;
        let increment = match parameterization {
            DistanceParameterization::ChordLength => chord,
            DistanceParameterization::Centripetal => chord.sqrt().map_err(|cause| {
                ExactCurveError::invalid(
                    CurveOperation2::Interpolation,
                    CurveFamily2::Nurbs,
                    cause.into(),
                )
            })?,
        };
        match crate::classify::compare_reals(&Real::zero(), &increment, policy) {
            Some(Ordering::Less) => increments.push(increment),
            Some(_) => return Err(invalid_interpolation()),
            None => return Err(blocked_interpolation(UncertaintyReason::RealSign)),
        }
    }
    let total = increments
        .iter()
        .fold(Real::zero(), |sum, increment| sum + increment);
    let mut parameters = interpolation_workspace(data_points.len())?;
    parameters.push(Real::zero());
    let mut cumulative = Real::zero();
    for increment in increments.iter().take(increments.len() - 1) {
        cumulative += increment;
        parameters.push((cumulative.clone() / total.clone()).map_err(|cause| {
            ExactCurveError::invalid(
                CurveOperation2::Interpolation,
                CurveFamily2::Nurbs,
                cause.into(),
            )
        })?);
    }
    parameters.push(Real::one());
    Ok(parameters)
}

/// Require a signed nonzero row sum. Distinguish a zero denominator from an unresolved sign.
fn certify_interpolation_denominator(
    denominator: &Real,
    policy: &CurveContext,
) -> ExactCurveResult<()> {
    match crate::classify::compare_reals(denominator, &Real::zero(), policy) {
        Some(Ordering::Less | Ordering::Greater) => Ok(()),
        Some(Ordering::Equal) => Err(ExactCurveError::invalid(
            CurveOperation2::Interpolation,
            CurveFamily2::Nurbs,
            CurveError::ZeroNurbsDenominator,
        )),
        None => Err(blocked_interpolation(UncertaintyReason::RealSign)),
    }
}

/// Clamp both ends degree + 1 times. Each internal knot is the mean of degree
/// consecutive parameters, beginning with the second parameter.
fn averaged_interpolation_knots(
    degree: usize,
    data_points: &[Point2],
    parameters: &[Real],
    policy: &CurveContext,
) -> ExactCurveResult<Vec<Real>> {
    if degree < 1 || data_points.len() != parameters.len() || data_points.len() <= degree {
        return Err(invalid_interpolation());
    }
    validate_parameters(parameters, policy)?;
    let mut knots = interpolation_workspace(data_points.len() + degree + 1)?;
    knots.extend(std::iter::repeat_n(parameters[0].clone(), degree + 1));
    let divisor = interpolation_usize_real(degree)?;
    for first in 1..data_points.len() - degree {
        let sum = parameters[first..first + degree]
            .iter()
            .fold(Real::zero(), |sum, parameter| sum + parameter);
        knots.push((sum / divisor.clone()).map_err(|_| {
            ExactCurveError::invalid(
                CurveOperation2::Interpolation,
                CurveFamily2::Nurbs,
                CurveError::UnsupportedNurbsInterpolationDivision { index: first },
            )
        })?);
    }
    knots.extend(std::iter::repeat_n(
        parameters[parameters.len() - 1].clone(),
        degree + 1,
    ));
    Ok(knots)
}

/// Return the exact fractions i/(n−1) in increasing order for at least two samples.
fn uniform_interpolation_parameters(point_count: usize) -> ExactCurveResult<Vec<Real>> {
    if point_count < 2 {
        return Err(invalid_interpolation());
    }
    let denominator = interpolation_usize_real(point_count - 1)?;
    let mut parameters = interpolation_workspace(point_count)?;
    for index in 0..point_count {
        parameters.push(
            (interpolation_usize_real(index)? / denominator.clone()).map_err(|_| {
                ExactCurveError::invalid(
                    CurveOperation2::Interpolation,
                    CurveFamily2::Nurbs,
                    CurveError::UnsupportedNurbsInterpolationDivision { index },
                )
            })?,
        );
    }
    Ok(parameters)
}

/// Embed a count exactly through the scalar’s unsigned 64-bit conversion.
fn interpolation_usize_real(value: usize) -> ExactCurveResult<Real> {
    u64::try_from(value)
        .map(Real::from)
        .map_err(|_| invalid_interpolation())
}

/// Check dimensions, strict parameter order, nondecreasing knots and agreement
/// of the first and last parameters with the active knot-domain endpoints.
fn validate_interpolation_inputs(
    degree: usize,
    data_points: &[Point2],
    parameters: &[Real],
    control_weights: &[Real],
    knots: &[Real],
    policy: &CurveContext,
) -> ExactCurveResult<()> {
    let point_count = data_points.len();
    if degree < 1
        || point_count <= degree
        || parameters.len() != point_count
        || control_weights.len() != point_count
        || knots.len() != point_count + degree + 1
    {
        return Err(invalid_interpolation());
    }
    validate_parameters(parameters, policy)?;
    for pair in knots.windows(2) {
        match crate::classify::compare_reals(&pair[0], &pair[1], policy) {
            Some(Ordering::Less | Ordering::Equal) => {}
            Some(Ordering::Greater) => return Err(invalid_interpolation()),
            None => return Err(blocked_interpolation(UncertaintyReason::Ordering)),
        }
    }
    match (
        crate::classify::compare_reals(&parameters[0], &knots[degree], policy),
        crate::classify::compare_reals(&parameters[point_count - 1], &knots[point_count], policy),
    ) {
        (Some(Ordering::Equal), Some(Ordering::Equal)) => Ok(()),
        (Some(_), Some(_)) => Err(invalid_interpolation()),
        _ => Err(blocked_interpolation(UncertaintyReason::Ordering)),
    }
}

/// Require at least two parameters and prove strict increase between neighbors.
fn validate_parameters(parameters: &[Real], policy: &CurveContext) -> ExactCurveResult<()> {
    if parameters.len() < 2 {
        return Err(invalid_interpolation());
    }
    for pair in parameters.windows(2) {
        match crate::classify::compare_reals(&pair[0], &pair[1], policy) {
            Some(Ordering::Less) => {}
            Some(_) => return Err(invalid_interpolation()),
            None => return Err(blocked_interpolation(UncertaintyReason::Ordering)),
        }
    }
    Ok(())
}

/// Reusable rows for the triangular basis recurrence. Each has space
/// for degree + 1 entries, including index zero for the distance tables.
struct BasisWorkspace {
    /// Values at the previous order, overwritten from left to right.
    basis: Vec<Real>,
    /// Parameter minus successive knots to the left of the selected span.
    left: Vec<Real>,
    /// Successive knots to the right of the selected span minus the parameter.
    right: Vec<Real>,
}

impl BasisWorkspace {
    /// Evaluate the degree + 1 active basis functions by the triangular B-spline
    /// recurrence, multiply by the corresponding weights and pad other columns with zero.
    fn weighted_basis_row(
        &mut self,
        degree: usize,
        knots: &[Real],
        control_weights: &[Real],
        parameter: &Real,
        policy: &CurveContext,
    ) -> ExactCurveResult<Vec<Real>> {
        let control_count = control_weights.len();
        let span = interpolation_span(degree, control_count, knots, parameter, policy)?;
        let Self { basis, left, right } = self;
        basis.clear();
        left.clear();
        right.clear();
        basis.push(Real::one());
        left.push(Real::zero());
        right.push(Real::zero());
        for order in 1..=degree {
            left.push(parameter - &knots[span + 1 - order]);
            right.push(&knots[span + order] - parameter);
            basis.push(Real::zero());
            let mut saved = Real::zero();
            for index in 0..order {
                let denominator = &right[index + 1] + &left[order - index];
                let term = (basis[index].clone() / denominator).map_err(|_| {
                    ExactCurveError::invalid(
                        CurveOperation2::Interpolation,
                        CurveFamily2::Nurbs,
                        CurveError::UnsupportedNurbsInterpolationDivision { index: order },
                    )
                })?;
                basis[index] = &saved + &right[index + 1] * &term;
                saved = &left[order - index] * term;
            }
            basis[order] = saved;
        }
        let mut row = interpolation_workspace(control_count)?;
        row.resize(control_count, Real::zero());
        let first_control = span - degree;
        for (local_index, value) in basis.drain(..).enumerate() {
            let control_index = first_control + local_index;
            row[control_index] = value * &control_weights[control_index];
        }
        Ok(row)
    }
}

/// Find the left-closed, right-open span containing the parameter. Assign the active
/// upper endpoint to the final span so a clamped final sample uses its left limit.
fn interpolation_span(
    degree: usize,
    control_count: usize,
    knots: &[Real],
    parameter: &Real,
    policy: &CurveContext,
) -> ExactCurveResult<usize> {
    let last_control = control_count - 1;
    match crate::classify::compare_reals(parameter, &knots[control_count], policy) {
        Some(Ordering::Equal) => return Ok(last_control),
        Some(_) => {}
        None => return Err(blocked_interpolation(UncertaintyReason::Ordering)),
    }
    for span in degree..=last_control {
        match (
            crate::classify::compare_reals(&knots[span], parameter, policy),
            crate::classify::compare_reals(parameter, &knots[span + 1], policy),
        ) {
            (Some(Ordering::Less | Ordering::Equal), Some(Ordering::Less)) => return Ok(span),
            (Some(_), Some(_)) => {}
            _ => return Err(blocked_interpolation(UncertaintyReason::Ordering)),
        }
    }
    Err(invalid_interpolation())
}

/// Keep the index for singularity and unsupported division. An undecided
/// pivot blocks on its sign. A refused determinant workspace blocks on
/// storage even when the caller can still afford more refinement.
fn interpolation_solve_error(error: BareissError) -> ExactCurveError {
    match error {
        BareissError::StorageUnavailable => {
            blocked_interpolation(UncertaintyReason::StorageUnavailable)
        }
        BareissError::WorkDenied(_) => blocked_interpolation(UncertaintyReason::BudgetExhausted),
        BareissError::DimensionMismatch => invalid_interpolation(),
        BareissError::UndecidedPivot { .. } => blocked_interpolation(UncertaintyReason::RealSign),
        BareissError::Singular { pivot } => ExactCurveError::invalid(
            CurveOperation2::Interpolation,
            CurveFamily2::Nurbs,
            CurveError::SingularNurbsInterpolation { pivot },
        ),
        BareissError::UnsupportedDivision { pivot } => ExactCurveError::invalid(
            CurveOperation2::Interpolation,
            CurveFamily2::Nurbs,
            CurveError::UnsupportedNurbsInterpolationDivision { index: pivot },
        ),
        BareissError::UnsupportedSolutionDivision { column } => ExactCurveError::invalid(
            CurveOperation2::Interpolation,
            CurveFamily2::Nurbs,
            CurveError::UnsupportedNurbsInterpolationDivision { index: column },
        ),
        BareissError::UnknownResidual => blocked_interpolation(UncertaintyReason::Predicate),
    }
}

/// Keep the construction cause or blocker reason and identify interpolation as the caller.
fn remap_interpolation_error(error: ExactCurveError) -> ExactCurveError {
    match error {
        ExactCurveError::Invalid { cause, .. } => {
            ExactCurveError::invalid(CurveOperation2::Interpolation, CurveFamily2::Nurbs, cause)
        }
        ExactCurveError::Blocked(blocker) => ExactCurveError::blocked(
            CurveOperation2::Interpolation,
            CurveFamily2::Nurbs,
            blocker.reason(),
        ),
    }
}

/// Report inconsistent input dimensions or invalid knot or parameter ordering.
fn invalid_interpolation() -> ExactCurveError {
    ExactCurveError::invalid(
        CurveOperation2::Interpolation,
        CurveFamily2::Nurbs,
        CurveError::InvalidNurbsInterpolation,
    )
}

/// Identify an unresolved interpolation predicate with its original uncertainty reason.
fn blocked_interpolation(reason: UncertaintyReason) -> ExactCurveError {
    ExactCurveError::blocked(CurveOperation2::Interpolation, CurveFamily2::Nurbs, reason)
}

/// Collocation storage, cancellation, uniform reuse and replay against independent data.
#[cfg(test)]
mod tests {
    use super::*;

    use crate::test_support::{certified, check_rational_dispatch, point, ratio, scalar as r};

    /// Cancellation arriving after the fit starts must outrank its computed curve.
    #[test]
    fn cancellation_before_interpolation_returns_prevents_success() {
        use hypersolve::work_budget::{
            CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
        };
        let line = NurbsCurve2::interpolate_uniform(1, vec![point(0, 0), point(1, 0)]).unwrap();
        let cancellation = CancellationToken::new();
        let report = with_cancellable_budget(WorkBudget::ZERO, &cancellation, || {
            let result = resolve_interpolation(&CurveContext::STRICT, |_| {
                cancellation.cancel();
                Ok(line)
            });
            assert!(matches!(result, Err(ExactCurveError::Blocked(b))
                if b.operation() == CurveOperation2::Interpolation
                    && b.family() == Some(CurveFamily2::Nurbs)
                    && b.reason() == UncertaintyReason::BudgetExhausted));
        });
        assert_eq!(report.result.unwrap_err().kind(), WorkKind::Cancellation);
    }

    /// Reuse a rational matrix for two distinct control solves and replay the second fit.
    #[test]
    fn uniform_system_cache_is_exact_and_independent_of_data_coordinates() {
        let first_points = vec![point(0, 0), point(1, 4), point(4, 3), point(6, 0)];
        let second_points = vec![point(-2, 7), point(0, 1), point(5, -3), point(9, 2)];
        let first_system =
            uniform_interpolation_system(3, &first_points, &CurveContext::STRICT).unwrap();
        let second_system =
            uniform_interpolation_system(3, &second_points, &CurveContext::STRICT).unwrap();
        assert!(Arc::ptr_eq(&first_system, &second_system));
        assert!(
            first_system
                .coefficient_matrix
                .iter()
                .flatten()
                .all(|value| value.exact_rational_ref().is_some())
        );

        let curve = NurbsCurve2::interpolate_uniform_with_policy(
            3,
            second_points.clone(),
            &CurveContext::STRICT,
        )
        .unwrap()
        .into_value();
        let parameters = uniform_interpolation_parameters(second_points.len()).unwrap();
        for (parameter, expected) in parameters.iter().zip(second_points) {
            let actual = curve
                .point_at_with_policy(parameter, &CurveContext::STRICT)
                .unwrap()
                .into_value();
            assert_eq!(actual, expected);
        }
    }

    /// Start with fixed weights 1,3,1 and an authored midpoint (2,3).
    /// Its homogeneous weight is 2, so the middle control must be
    /// (2,4). Deny each matrix row, the row sums, both right-hand
    /// sides and every solved point. A retry must recover the net.
    #[test]
    fn fixed_system_storage_and_replay() {
        use crate::storage::{interrupt_workspace_for, refuse_workspace_for};

        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let fit = || {
                NurbsCurve2::interpolate_with_parameters_and_knots_with_policy(
                    2,
                    vec![point(0, 0), point(2, 3), point(4, 0)],
                    vec![r(0), ratio(1, 2), r(1)],
                    vec![r(1), r(3), r(1)],
                    [0, 0, 0, 1, 1, 1].map(r).to_vec(),
                    &policy,
                )
            };
            let failure = blocked_interpolation(UncertaintyReason::StorageUnavailable);
            assert_eq!(
                refuse_workspace_for::<Vec<Real>, _>(3, fit).unwrap_err(),
                failure
            );
            // Three scratch vectors, three rows, denominators, x and y.
            for skip in 0..9 {
                assert_eq!(
                    interrupt_workspace_for::<Real, _>(3, skip, None, fit).unwrap_err(),
                    failure
                );
            }
            for skip in 0..3 {
                assert_eq!(Point2::refuse_storage(skip, fit).unwrap_err(), failure);
            }
            let curve = certified(check_rational_dispatch((0, 89), fit).unwrap());
            assert_eq!(
                curve.affine_control_points().unwrap().unwrap(),
                [point(0, 0), point(2, 4), point(4, 0)]
            );
            assert!(curve.weights().eq(&[r(1), r(3), r(1)]));
            let reversed = curve.reversed().unwrap();
            assert_eq!(reversed.point_at(&ratio(1, 2)).unwrap(), point(2, 3));
            assert_eq!(reversed.reversed().unwrap(), curve);
        }
    }

    /// An owner refused or cancelled after assembling all uniform
    /// rows must leave the key cold. A subsequent cache hit can still
    /// fail to copy weights or knots without losing the retained fit.
    #[test]
    fn uniform_system_publication_and_retry() {
        use crate::storage::{interrupt_owner, refuse_workspace_for};
        use hypersolve::work_budget::{
            CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
        };
        for (n, policy) in [
            (3, CurveContext::STRICT),
            (4, CurveContext::APPROXIMATE_512),
        ] {
            let points = (0..n).map(|x| point(x, 2 * x)).collect::<Vec<_>>();
            let fit = || NurbsCurve2::interpolate_uniform_with_policy(1, points.clone(), &policy);
            let failure = blocked_interpolation(UncertaintyReason::StorageUnavailable);
            let token = CancellationToken::new();
            let stopped = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
                let result = interrupt_owner::<InterpolationSystem, _>(0, Some(token.clone()), fit);
                assert_eq!(
                    result.unwrap_err(),
                    blocked_interpolation(UncertaintyReason::BudgetExhausted)
                );
            });
            assert_eq!(stopped.result.unwrap_err().kind(), WorkKind::Cancellation);
            assert_eq!(
                interrupt_owner::<InterpolationSystem, _>(0, None, fit).unwrap_err(),
                failure
            );
            assert_eq!(
                refuse_workspace_for::<Vec<Real>, _>(points.len(), fit).unwrap_err(),
                failure
            );
            let curve = certified(fit().unwrap());
            assert_eq!(curve.affine_control_points().unwrap().unwrap(), points);
            for len in [points.len(), points.len() + 2] {
                assert_eq!(
                    refuse_workspace_for::<Real, _>(len, fit).unwrap_err(),
                    failure
                );
                assert_eq!(certified(fit().unwrap()), curve);
            }
        }
    }

    /// A line with two equal unit chords fits at 0, 1/2 and 1 under
    /// either distance convention. A failed increment, parameter,
    /// averaged knot or weight row must allow the same exact fit.
    #[test]
    fn parameter_and_knot_storage() {
        use crate::storage::{interrupt_workspace_for, refuse_workspace_for};
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let points = vec![point(0, 0), point(1, 0), point(2, 0)];
            let failure = blocked_interpolation(UncertaintyReason::StorageUnavailable);
            for fit in [
                NurbsCurve2::interpolate_chord_length_with_policy,
                NurbsCurve2::interpolate_centripetal_with_policy,
            ] {
                let run = || fit(2, points.clone(), &policy);
                for (len, skip) in [(2, 0), (3, 0), (6, 0), (3, 1)] {
                    assert_eq!(
                        interrupt_workspace_for::<Real, _>(len, skip, None, run).unwrap_err(),
                        failure
                    );
                }
                let curve = certified(check_rational_dispatch((0, 89), run).unwrap());
                assert_eq!(curve.affine_control_points().unwrap().unwrap(), points);
            }
            let global = || {
                NurbsCurve2::interpolate_global_with_policy(
                    2,
                    points.clone(),
                    vec![r(0), ratio(1, 2), r(1)],
                    &policy,
                )
            };
            for len in [6, 3] {
                assert_eq!(
                    refuse_workspace_for::<Real, _>(len, global).unwrap_err(),
                    failure
                );
            }
            let curve = certified(check_rational_dispatch((0, 89), global).unwrap());
            assert_eq!(
                curve.point_at(&ratio(1, 4)).unwrap(),
                Point2::new(ratio(1, 2), r(0))
            );
        }
    }
}
