//! Match projected roots to an ordered bivariate system, then consume the
//! paired selectors in contact and normal-side tests. A second proof may
//! resolve geometric uncertainty. Resource refusals must survive replay.

use super::*;
use crate::policy::{
    classification_after_work, decided_after_work, optional_predicate, optional_specialization,
};
use crate::storage::{copy, copy_bivariate, workspace};

/// Check retries of sign, remainder and cofactor proofs on selected roots.
#[cfg(test)]
mod budget_tests;

/// Build the squared contact equations and unsquared side selectors for two nonzero
/// normal offsets. Supplied tangent fields override the source derivatives. The unit-chart
/// path checks finite sources and regular fields and may prove disjoint bounds. Extended
/// domains require separate weight and regularity checks at each candidate.
pub(super) fn parallel_pair_equation_system_with_tangent_fields(
    first: &BezierParallel2,
    second: &BezierParallel2,
    first_tangent_field: Option<&BezierAnalyticParallelTangentField2>,
    second_tangent_field: Option<&BezierAnalyticParallelTangentField2>,
    unit_domain: bool,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<BezierParallelPairEquationSystem2>>> {
    let first_distance_sign = match real_sign(first.distance(), policy) {
        Some(sign @ (RealSign::Positive | RealSign::Negative)) => sign,
        Some(RealSign::Zero) => {
            return Err(CurveError::Topology(
                "zero-distance parallel bypassed its exact rational authority".to_owned(),
            ));
        }
        None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
    };
    let second_distance_sign = match real_sign(second.distance(), policy) {
        Some(sign @ (RealSign::Positive | RealSign::Negative)) => sign,
        Some(RealSign::Zero) => {
            return Err(CurveError::Topology(
                "zero-distance parallel bypassed its exact rational authority".to_owned(),
            ));
        }
        None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
    };
    let first_source = first.source_power_basis()?;
    let second_source = second.source_power_basis()?;
    if unit_domain {
        for source in [&first_source, &second_source] {
            if let Classification::Uncertain(reason) =
                BezierParallel2::certify_finite_source(source, policy)?
            {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
    let first_differential = first.differential()?;
    let second_differential = second.differential()?;
    let (first_tangent_x, first_tangent_y) = first_tangent_field
        .map(|field| (&field.x[..], &field.y[..]))
        .unwrap_or((&first_differential.tangent_x, &first_differential.tangent_y));
    let (second_tangent_x, second_tangent_y) = second_tangent_field
        .map(|field| (&field.x[..], &field.y[..]))
        .unwrap_or((
            &second_differential.tangent_x,
            &second_differential.tangent_y,
        ));
    if unit_domain {
        for (tangent_x, tangent_y) in [
            (first_tangent_x, first_tangent_y),
            (second_tangent_x, second_tangent_y),
        ] {
            if let Classification::Uncertain(reason) =
                BezierParallel2::certify_regular_tangent_field(tangent_x, tangent_y, policy)?
            {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
    // Outside the authored unit chart, regularity belongs to the requested
    // domains. Exact replay excludes zero weights and undefined normals at
    // each candidate; component cells partition those same predicates.
    if unit_domain
        && decided!(
            Aabb2::prove_separation(
                decided!(optional_predicate(first.conservative_bounds()?), Ok),
                decided!(optional_predicate(second.conservative_bounds()?), Ok),
                policy,
            ),
            Ok
        )
    {
        return Ok(Classification::Decided(None));
    }

    let unit_weight = [Real::one()];
    let first_weight = first_source.weight.unwrap_or(&unit_weight);
    let second_weight = second_source.weight.unwrap_or(&unit_weight);
    let delta_x = bivariate_parameter_difference(
        first_weight,
        second_source.x_numerator,
        first_source.x_numerator,
        second_weight,
    )?;
    let delta_y = bivariate_parameter_difference(
        first_weight,
        second_source.y_numerator,
        first_source.y_numerator,
        second_weight,
    )?;
    let first_speed_squared = polynomial_add(
        &polynomial_multiply(first_tangent_x, first_tangent_x),
        &polynomial_multiply(first_tangent_y, first_tangent_y),
    );
    let second_speed_squared = polynomial_add(
        &polynomial_multiply(second_tangent_x, second_tangent_x),
        &polynomial_multiply(second_tangent_y, second_tangent_y),
    );
    let tangent_cross = bivariate_subtract(
        &bivariate_outer_product(first_tangent_x, second_tangent_y)?,
        &bivariate_outer_product(first_tangent_y, second_tangent_x)?,
    );
    let tangent_dot = bivariate_add(
        &bivariate_outer_product(first_tangent_x, second_tangent_x)?,
        &bivariate_outer_product(first_tangent_y, second_tangent_y)?,
    );
    let second_tangent_x = bivariate_outer_product(&unit_weight, second_tangent_x)?;
    let second_tangent_y = bivariate_outer_product(&unit_weight, second_tangent_y)?;
    let first_projection = bivariate_add(
        &bivariate_multiply(&delta_x, &second_tangent_x),
        &bivariate_multiply(&delta_y, &second_tangent_y),
    );
    let second_projection = bivariate_add(
        &bivariate_multiply_first_parameter(&delta_x, first_tangent_x),
        &bivariate_multiply_first_parameter(&delta_y, first_tangent_y),
    );
    let first_normal_projection = bivariate_subtract(
        &bivariate_multiply_first_parameter(&delta_y, first_tangent_x),
        &bivariate_multiply_first_parameter(&delta_x, first_tangent_y),
    );
    let weight = bivariate_outer_product(first_weight, second_weight)?;
    let weight_squared = bivariate_multiply(&weight, &weight);
    let cross_weight_squared = bivariate_multiply(
        &bivariate_multiply(&tangent_cross, &tangent_cross),
        &weight_squared,
    );
    let first_equation = bivariate_subtract(
        &bivariate_multiply(
            &bivariate_outer_product(&first_speed_squared, &unit_weight)?,
            &bivariate_multiply(&first_projection, &first_projection),
        ),
        &bivariate_scale(
            cross_weight_squared.clone(),
            &(first.distance() * first.distance()),
        ),
    );
    let second_equation = bivariate_subtract(
        &bivariate_multiply(
            &bivariate_outer_product(&unit_weight, &second_speed_squared)?,
            &bivariate_multiply(&second_projection, &second_projection),
        ),
        &bivariate_scale(
            cross_weight_squared,
            &(second.distance() * second.distance()),
        ),
    );
    let squared_delta = bivariate_add(
        &bivariate_multiply(&delta_x, &delta_x),
        &bivariate_multiply(&delta_y, &delta_y),
    );
    let distance_square_sum =
        first.distance() * first.distance() + second.distance() * second.distance();
    let norm_residual = bivariate_subtract(
        &squared_delta,
        &bivariate_scale(weight_squared.clone(), &distance_square_sum),
    );
    let speed_product = bivariate_outer_product(&first_speed_squared, &second_speed_squared)?;
    let norm_equation = bivariate_subtract(
        &bivariate_multiply(
            &bivariate_multiply(&norm_residual, &norm_residual),
            &speed_product,
        ),
        &bivariate_scale(
            bivariate_multiply(
                &bivariate_multiply(&tangent_dot, &tangent_dot),
                &bivariate_multiply(&weight_squared, &weight_squared),
            ),
            &(Real::from(4_u8)
                * (first.distance() * first.distance())
                * (second.distance() * second.distance())),
        ),
    );
    Ok(Classification::Decided(Some(
        BezierParallelPairEquationSystem2 {
            first_equation,
            second_equation,
            norm_equation,
            first_projection,
            second_projection,
            tangent_cross,
            tangent_dot,
            norm_residual,
            first_normal_projection,
            first_distance: first.distance().clone(),
            second_distance: second.distance().clone(),
            first_distance_sign,
            second_distance_sign,
            weight_product: weight,
        },
    )))
}

/// Evaluate a sign from an admitted parameter pair, either directly or by substitution
/// through its validated rational lift. The lift index belongs to this system’s report.
pub(super) fn signed_bivariate_for_replay(
    polynomial: &BivariatePolynomial,
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
    replay: BivariateParameterPairReplay,
    parameter_lifts: &[Option<CurveIntersectionParameterLiftReport>; 2],
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    match replay {
        BivariateParameterPairReplay::Rejected => unreachable!("rejected pair reached sign replay"),
        BivariateParameterPairReplay::Direct => signed_bivariate_at_parameter_pair(
            polynomial,
            first_parameter,
            second_parameter,
            policy,
        ),
        BivariateParameterPairReplay::LinearLift(axis, map_index) => {
            let (report_index, retained_parameter) = match axis {
                CurveResultantParameter::First => (0, first_parameter),
                CurveResultantParameter::Second => (1, second_parameter),
            };
            signed_bivariate_on_parameter_lift(
                polynomial,
                retained_parameter,
                axis,
                &parameter_lifts[report_index]
                    .as_ref()
                    .expect("a lifted replay retains its report")
                    .maps[map_index],
                policy,
            )
        }
    }
}

/// Try strict separation on the two isolators before consuming the pair’s replay evidence.
/// A box meeting zero can still give a decided sign through the selected lift.
pub(super) fn signed_bivariate_for_replay_or_parameter_box(
    polynomial: &BivariatePolynomial,
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
    replay: BivariateParameterPairReplay,
    parameter_lifts: &[Option<CurveIntersectionParameterLiftReport>; 2],
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    if let Some(sign) = decided!(
        replay_proof(bivariate_parameter_pair_strict_sign_by_refinement(
            polynomial,
            first_parameter,
            second_parameter,
            policy,
        ))?,
        Ok
    ) {
        return Ok(Classification::Decided(sign));
    }
    let replayed = signed_bivariate_for_replay(
        polynomial,
        first_parameter,
        second_parameter,
        replay,
        parameter_lifts,
        policy,
    )?;
    Ok(replayed)
}

/// Sign a shared query at a pair admitted by two systems. Try the parameter box, then
/// the first system’s replay and, when that is inconclusive, the second system’s replay.
#[allow(clippy::too_many_arguments)]
pub(super) fn signed_bivariate_for_either_replay(
    polynomial: &BivariatePolynomial,
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
    first_replay: BivariateParameterPairReplay,
    first_lifts: &[Option<CurveIntersectionParameterLiftReport>; 2],
    second_replay: BivariateParameterPairReplay,
    second_lifts: &[Option<CurveIntersectionParameterLiftReport>; 2],
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    if let Some(sign) = decided!(
        replay_proof(bivariate_parameter_pair_strict_sign_by_refinement(
            polynomial,
            first_parameter,
            second_parameter,
            policy,
        ))?,
        Ok
    ) {
        return Ok(Classification::Decided(sign));
    }
    let first = signed_bivariate_for_replay(
        polynomial,
        first_parameter,
        second_parameter,
        first_replay,
        first_lifts,
        policy,
    )?;
    if first.is_decided() || first.is_resource_failure() {
        return Ok(first);
    }
    let second = signed_bivariate_for_replay(
        polynomial,
        first_parameter,
        second_parameter,
        second_replay,
        second_lifts,
        policy,
    )?;
    Ok(second)
}

/// Multiply two known nonzero signs by comparing their orientations.
pub(super) fn multiply_nonzero_signs(first: RealSign, second: RealSign) -> RealSign {
    debug_assert!(first != RealSign::Zero && second != RealSign::Zero);
    if first == second {
        RealSign::Positive
    } else {
        RealSign::Negative
    }
}

/// Check the unsquared side conditions for a point on a candidate common component
/// using its two parameter selectors directly. The squared contact equations are prerequisites.
pub(super) fn parallel_pair_component_selected_at(
    system: &BezierParallelPairEquationSystem2,
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<bool>> {
    parallel_pair_selected_branch(
        system,
        first_parameter,
        second_parameter,
        BivariateParameterPairReplay::Direct,
        &[None, None],
        BivariateParameterPairReplay::Direct,
        &[None, None],
        true,
        policy,
    )
}

/// Test the branch of a solution to the squared offset equations. Weight, cross and
/// projection signs recover the orientations of the two offsets. For parallel tangents,
/// the signed normal separation distinguishes the remaining candidates. A zero weight or
/// undefined normal excludes a pair. Contradictory projection evidence is a topology error.
#[allow(clippy::too_many_arguments)]
pub(super) fn parallel_pair_selected_branch(
    system: &BezierParallelPairEquationSystem2,
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
    first_replay: BivariateParameterPairReplay,
    first_lifts: &[Option<CurveIntersectionParameterLiftReport>; 2],
    second_replay: BivariateParameterPairReplay,
    second_lifts: &[Option<CurveIntersectionParameterLiftReport>; 2],
    radicals_determine_separation: bool,
    policy: &CurveContext,
) -> CurveResult<Classification<bool>> {
    let sign = |polynomial: &BivariatePolynomial| {
        signed_bivariate_for_either_replay(
            polynomial,
            first_parameter,
            second_parameter,
            first_replay,
            first_lifts,
            second_replay,
            second_lifts,
            policy,
        )
    };
    let weight_sign = match sign(&system.weight_product)? {
        Classification::Decided(RealSign::Zero) => return Ok(Classification::Decided(false)),
        Classification::Decided(sign) => sign,
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    let tangent_cross = decided!(sign(&system.tangent_cross)?, Ok);
    // Both products vanish exactly when at least one source tangent is zero.
    // A nonzero displacement has no selected normal there. Read the dot sign
    // only on this branch, and retain it for the later norm decision.
    let parallel_tangent_dot = if tangent_cross == RealSign::Zero {
        match sign(&system.tangent_dot)? {
            Classification::Decided(RealSign::Zero) => return Ok(Classification::Decided(false)),
            Classification::Decided(sign) => Some(sign),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
    } else {
        None
    };
    let first_projection = decided!(sign(&system.first_projection)?, Ok);
    let second_projection = decided!(sign(&system.second_projection)?, Ok);
    if tangent_cross == RealSign::Zero {
        if first_projection != RealSign::Zero || second_projection != RealSign::Zero {
            return Err(CurveError::Topology(
                "tangent-parallel candidate violated its squared projection equations".to_owned(),
            ));
        }
    } else {
        let expected_first = multiply_nonzero_signs(
            multiply_nonzero_signs(system.first_distance_sign, tangent_cross),
            weight_sign,
        );
        let expected_second = multiply_nonzero_signs(
            multiply_nonzero_signs(system.second_distance_sign, tangent_cross),
            weight_sign,
        );
        if first_projection == RealSign::Zero || second_projection == RealSign::Zero {
            return Err(CurveError::Topology(
                "nonparallel candidate lost a radical projection mate".to_owned(),
            ));
        }
        if first_projection != expected_first || second_projection != expected_second {
            return Ok(Classification::Decided(false));
        }
    }

    if radicals_determine_separation && tangent_cross != RealSign::Zero {
        return Ok(Classification::Decided(true));
    }

    let tangent_dot = match parallel_tangent_dot {
        Some(sign) => sign,
        None => decided!(sign(&system.tangent_dot)?, Ok),
    };
    let norm_residual = decided!(sign(&system.norm_residual)?, Ok);
    if tangent_dot == RealSign::Zero {
        if norm_residual != RealSign::Zero {
            return Ok(Classification::Decided(false));
        }
    } else {
        let distance_product =
            multiply_nonzero_signs(system.first_distance_sign, system.second_distance_sign);
        let expected_norm = match multiply_nonzero_signs(distance_product, tangent_dot) {
            RealSign::Positive => RealSign::Negative,
            RealSign::Negative => RealSign::Positive,
            RealSign::Zero => unreachable!("nonzero sign product returned zero"),
        };
        if norm_residual == RealSign::Zero || norm_residual != expected_norm {
            return Ok(Classification::Decided(false));
        }
    }

    if tangent_cross != RealSign::Zero {
        return Ok(Classification::Decided(true));
    }
    let selected_normal_distance = if tangent_dot == RealSign::Positive {
        &system.first_distance - &system.second_distance
    } else {
        &system.first_distance + &system.second_distance
    };
    let selected_normal_sign = match real_sign(&selected_normal_distance, policy) {
        Some(sign) => sign,
        None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
    };
    if selected_normal_sign == RealSign::Zero {
        return Ok(Classification::Decided(true));
    }
    let first_normal_projection = decided!(sign(&system.first_normal_projection)?, Ok);
    if first_normal_projection == RealSign::Zero {
        return Err(CurveError::Topology(
            "nonzero tangent-parallel normal separation replayed as zero".to_owned(),
        ));
    }
    Ok(Classification::Decided(
        multiply_nonzero_signs(first_normal_projection, weight_sign) == selected_normal_sign,
    ))
}

/// Form the tangent-orthogonality and squared-distance equations for a normal offset
/// against a rational curve. Clearing weights admits candidates requiring denominator,
/// regularity and normal-side replay.
/// A refused displacement or weight grid stops both equations.
pub(super) fn parallel_rational_intersection_equations(
    source: &BezierParallelPowerBasisRef<'_>,
    differential: &BezierParallelDifferential2,
    distance: &Real,
    other: &RationalParametricCurve2,
) -> CurveResult<(BivariatePolynomial, BivariatePolynomial)> {
    let unit_weight = [Real::one()];
    let source_weight = source.weight.unwrap_or(&unit_weight);
    let delta_x = bivariate_parameter_difference(
        source_weight,
        &other.x_numerator,
        source.x_numerator,
        &other.weight,
    )?;
    let delta_y = bivariate_parameter_difference(
        source_weight,
        &other.y_numerator,
        source.y_numerator,
        &other.weight,
    )?;
    let orthogonality = bivariate_add(
        &bivariate_multiply_first_parameter(&delta_x, &differential.tangent_x),
        &bivariate_multiply_first_parameter(&delta_y, &differential.tangent_y),
    );
    let squared_delta = bivariate_add(
        &bivariate_multiply(&delta_x, &delta_x),
        &bivariate_multiply(&delta_y, &delta_y),
    );
    let weighted_distance_squared = bivariate_scale(
        bivariate_outer_product(
            &polynomial_multiply(source_weight, source_weight),
            &polynomial_multiply(&other.weight, &other.weight),
        )?,
        &(distance * distance),
    );
    Ok((
        orthogonality,
        bivariate_subtract(&squared_delta, &weighted_distance_squared),
    ))
}

/// Form the signed orientation selector for a nonzero offset and a rational target.
/// Multiplication by both homogeneous weights restores the displacement orientation.
/// A positive value selects the prescribed side at a regular contact.
/// Failure to reserve either displacement or the weight grid blocks selection.
pub(super) fn parallel_rational_selected_branch(
    source: &BezierParallelPowerBasisRef<'_>,
    differential: &BezierParallelDifferential2,
    distance: &Real,
    other: &RationalParametricCurve2,
) -> CurveResult<BivariatePolynomial> {
    let unit_weight = [Real::one()];
    let source_weight = source.weight.unwrap_or(&unit_weight);
    let delta_x = bivariate_parameter_difference(
        source_weight,
        &other.x_numerator,
        source.x_numerator,
        &other.weight,
    )?;
    let delta_y = bivariate_parameter_difference(
        source_weight,
        &other.y_numerator,
        source.y_numerator,
        &other.weight,
    )?;
    let orientation = bivariate_subtract(
        &bivariate_multiply_first_parameter(&delta_y, &differential.tangent_x),
        &bivariate_multiply_first_parameter(&delta_x, &differential.tangent_y),
    );
    Ok(bivariate_scale(
        bivariate_multiply(
            &orientation,
            &bivariate_outer_product(source_weight, &other.weight)?,
        ),
        distance,
    ))
}

/// Return the product of squared weights, positive precisely where both rational charts
/// have nonzero denominators.
/// The two univariate squares allocate separately. A refused product grid
/// returns a storage error and supplies no denominator witness.
pub(super) fn rational_pair_defined_selector(
    first_weight: &[Real],
    second_weight: &[Real],
) -> CurveResult<BivariatePolynomial> {
    Ok(bivariate_outer_product(
        &polynomial_multiply(first_weight, first_weight),
        &polynomial_multiply(second_weight, second_weight),
    )?)
}

/// Select the component guard using the supplied sign of the offset distance. At zero
/// distance only chart definedness is required here. Otherwise use the normal-side selector.
/// Propagate a storage failure from the selected guard only.
pub(super) fn parallel_rational_component_branch(
    source: &BezierParallelPowerBasisRef<'_>,
    differential: &BezierParallelDifferential2,
    distance: &Real,
    other: &RationalParametricCurve2,
    distance_sign: RealSign,
) -> CurveResult<BivariatePolynomial> {
    if distance_sign == RealSign::Zero {
        let unit_weight = [Real::one()];
        rational_pair_defined_selector(source.weight.unwrap_or(&unit_weight), &other.weight)
    } else {
        parallel_rational_selected_branch(source, differential, distance, other)
    }
}

/// Outcome of replaying two independently projected candidates in their source system.
/// Copies carry the variant, axis and map index. Equality and debug formatting use
/// those fields. The referenced map belongs to the caller’s report.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(super) enum BivariateParameterPairReplay {
    /// The selected pair fails the equations or a defined rational lift.
    Rejected,
    /// The pair is admitted and subsequent predicates use its two parameter selectors.
    Direct,
    /// A cofactor map identifies the other coordinate from the retained selector.
    LinearLift(
        /// Axis retained by the rational map.
        CurveResultantParameter,
        /// Index into that axis’s completed map report.
        usize,
    ),
}

/// Reuse cofactor maps across candidate pairs of a single ordered bivariate system.
/// The default cache has two empty slots and builds its first report on demand.
#[derive(Default)]
pub(crate) struct BivariateParameterPairReplayCache {
    /// Reports indexed by retained coordinate, first then second. Denied builds remain retryable.
    pub(in crate::bezier_offset) parameter_lifts: [Option<CurveIntersectionParameterLiftReport>; 2],
}

/// Test a candidate pair from both coordinate projections of one equation system.
/// Try direct signs, local common-root counts in both orientations, then rational cofactor
/// lifts. The projection isolators must separate the respective candidates. Reuse the
/// axis caches only for the same ordered equations and construction configuration.
/// Work and storage refusals stop replay before another proof can admit the pair.
pub(super) fn replay_bivariate_parameter_pair(
    first: &BivariatePolynomial,
    second: &BivariatePolynomial,
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
    policy: &CurveContext,
    config: CurveIntersectionResultantConfig,
    parameter_lifts: &mut [Option<CurveIntersectionParameterLiftReport>; 2],
) -> CurveResult<Classification<BivariateParameterPairReplay>> {
    if hypersolve::work_budget::exhaustion().is_some() {
        return Ok(Classification::Uncertain(
            UncertaintyReason::BudgetExhausted,
        ));
    }
    match bivariate_pair_satisfies_system(first, second, first_parameter, second_parameter, policy)?
    {
        Classification::Decided(true) => {
            return Ok(Classification::Decided(
                BivariateParameterPairReplay::Direct,
            ));
        }
        Classification::Decided(false) => {
            return Ok(Classification::Decided(
                BivariateParameterPairReplay::Rejected,
            ));
        }
        Classification::Uncertain(reason) if reason.is_resource_failure() => {
            return Ok(Classification::Uncertain(reason));
        }
        Classification::Uncertain(_) => {}
    }

    for (axis, retained_parameter, fiber_parameter) in [
        (
            CurveResultantParameter::First,
            first_parameter,
            second_parameter,
        ),
        (
            CurveResultantParameter::Second,
            second_parameter,
            first_parameter,
        ),
    ] {
        match parameter_pair_matches_specialized_fiber(
            first,
            second,
            axis,
            retained_parameter,
            fiber_parameter,
            policy,
        )? {
            Classification::Decided(replay) => return Ok(Classification::Decided(replay)),
            Classification::Uncertain(reason)
                if reason == UncertaintyReason::Boundary || reason.is_resource_failure() =>
            {
                return Ok(Classification::Uncertain(reason));
            }
            Classification::Uncertain(_) => {}
        }
    }

    let mut blocker = UncertaintyReason::Predicate;
    for ((axis, retained, lifted), cache) in [
        (
            CurveResultantParameter::First,
            first_parameter,
            second_parameter,
        ),
        (
            CurveResultantParameter::Second,
            second_parameter,
            first_parameter,
        ),
    ]
    .into_iter()
    .zip(parameter_lifts)
    {
        let report = match cached_linear_parameter_lifts(first, second, axis, config, cache) {
            Ok(report) => report,
            Err(reason) => return Ok(Classification::Uncertain(reason)),
        };
        match parameter_pair_matches_linear_lift(report, retained, lifted, policy)? {
            Classification::Decided(replay) => return Ok(Classification::Decided(replay)),
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                return Ok(Classification::Uncertain(reason));
            }
            Classification::Uncertain(reason) => blocker = reason,
        }
    }
    Ok(Classification::Uncertain(blocker))
}

/// Retain reusable lift evidence without retaining a resource denial.
fn cached_linear_parameter_lifts<'a>(
    first: &BivariatePolynomial,
    second: &BivariatePolynomial,
    axis: CurveResultantParameter,
    config: CurveIntersectionResultantConfig,
    cache: &'a mut Option<CurveIntersectionParameterLiftReport>,
) -> Result<&'a CurveIntersectionParameterLiftReport, UncertaintyReason> {
    if hypersolve::work_budget::exhaustion().is_some() {
        return Err(UncertaintyReason::BudgetExhausted);
    }
    if cache.is_none() {
        let report = linear_parameter_lifts_bivariate_polynomial_system_complete(
            first, second, axis, config,
        );
        if report.status == CurveIntersectionParameterLiftStatus::BudgetExhausted {
            return Err(UncertaintyReason::BudgetExhausted);
        }
        if report.status == CurveIntersectionParameterLiftStatus::StorageUnavailable {
            return Err(UncertaintyReason::StorageUnavailable);
        }
        *cache = Some(report);
    }
    Ok(cache
        .as_ref()
        .expect("a completed lift report was retained"))
}

/// Replays one Cartesian pair drawn from the two resultant projections of an
/// exact bivariate system. The cache shares its exact linear subresultant lifts
/// across every pair from the same system.
pub(crate) fn replay_projected_bivariate_parameter_pair(
    equations: &[BivariatePolynomial; 2],
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
    policy: &CurveContext,
    config: CurveIntersectionResultantConfig,
    cache: &mut BivariateParameterPairReplayCache,
) -> CurveResult<Classification<bool>> {
    Ok(replay_bivariate_parameter_pair(
        &equations[0],
        &equations[1],
        first_parameter,
        second_parameter,
        policy,
        config,
        &mut cache.parameter_lifts,
    )?
    .map(|replay| replay != BivariateParameterPairReplay::Rejected))
}

/// Replay both squared contact equations, then require a positive normal-side selector.
/// A rejected pair or negative side gives no contact. A zero selector contradicts the
/// regular-contact premise.
pub(super) fn replay_parallel_rational_contact_pair(
    orthogonality: &BivariatePolynomial,
    distance_relation: &BivariatePolynomial,
    selected_branch: &BivariatePolynomial,
    parallel_parameter: &BezierParameter2,
    rational_parameter: &BezierParameter2,
    config: CurveIntersectionResultantConfig,
    parameter_lifts: &mut [Option<CurveIntersectionParameterLiftReport>; 2],
    policy: &CurveContext,
) -> CurveResult<Classification<Option<BivariateParameterPairReplay>>> {
    let replay = match replay_bivariate_parameter_pair(
        orthogonality,
        distance_relation,
        parallel_parameter,
        rational_parameter,
        policy,
        config,
        parameter_lifts,
    )? {
        Classification::Decided(BivariateParameterPairReplay::Rejected) => {
            return Ok(Classification::Decided(None));
        }
        Classification::Decided(replay) => replay,
        Classification::Uncertain(reason) => {
            return Ok(Classification::Uncertain(reason));
        }
    };
    Ok(
        match signed_bivariate_for_replay_or_parameter_box(
            selected_branch,
            parallel_parameter,
            rational_parameter,
            replay,
            parameter_lifts,
            policy,
        )? {
            Classification::Decided(RealSign::Positive) => Classification::Decided(Some(replay)),
            Classification::Decided(RealSign::Negative) => Classification::Decided(None),
            Classification::Decided(RealSign::Zero) => {
                return Err(CurveError::Topology(
                    "parallel branch vanished at a regular rational contact".into(),
                ));
            }
            Classification::Uncertain(reason) => Classification::Uncertain(reason),
        },
    )
}

/// Test both equations on a selected pair. A nonzero sign excludes the pair. If one
/// equation vanishes and depends on a single axis, its polynomial remainder may decide
/// the other sign. Acceptance requires two zero signs.
pub(super) fn bivariate_pair_satisfies_system(
    first: &BivariatePolynomial,
    second: &BivariatePolynomial,
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<bool>> {
    let first_sign =
        signed_bivariate_at_parameter_pair(first, first_parameter, second_parameter, policy)?;
    if let Classification::Uncertain(reason) = first_sign
        && reason.is_resource_failure()
    {
        return Ok(Classification::Uncertain(reason));
    }
    if matches!(
        first_sign,
        Classification::Decided(RealSign::Positive | RealSign::Negative)
    ) {
        return Ok(Classification::Decided(false));
    }
    let mut second_sign =
        signed_bivariate_at_parameter_pair(second, first_parameter, second_parameter, policy)?;
    if let Classification::Uncertain(reason) = second_sign
        && reason.is_resource_failure()
    {
        return Ok(Classification::Uncertain(reason));
    }
    if matches!(
        second_sign,
        Classification::Decided(RealSign::Positive | RealSign::Negative)
    ) {
        return Ok(Classification::Decided(false));
    }
    if matches!(first_sign, Classification::Decided(RealSign::Zero))
        && matches!(second_sign, Classification::Uncertain(_))
        && let Some(reduced) = decided!(
            optional_specialization(reduce_bivariate_by_single_axis_equation(
                first, second, policy
            )?),
            Ok
        )
    {
        second_sign = signed_bivariate_at_parameter_pair(
            &reduced,
            first_parameter,
            second_parameter,
            policy,
        )?;
        if matches!(
            second_sign,
            Classification::Decided(RealSign::Positive | RealSign::Negative)
        ) {
            return Ok(Classification::Decided(false));
        }
    }
    let mut first_sign = first_sign;
    if matches!(second_sign, Classification::Decided(RealSign::Zero))
        && matches!(first_sign, Classification::Uncertain(_))
        && let Some(reduced) = decided!(
            optional_specialization(reduce_bivariate_by_single_axis_equation(
                second, first, policy
            )?),
            Ok
        )
    {
        first_sign = signed_bivariate_at_parameter_pair(
            &reduced,
            first_parameter,
            second_parameter,
            policy,
        )?;
        if matches!(
            first_sign,
            Classification::Decided(RealSign::Positive | RealSign::Negative)
        ) {
            return Ok(Classification::Decided(false));
        }
    }
    match (first_sign, second_sign) {
        (Classification::Decided(RealSign::Zero), Classification::Decided(RealSign::Zero)) => {
            Ok(Classification::Decided(true))
        }
        (Classification::Uncertain(reason), _) | (_, Classification::Uncertain(reason)) => {
            Ok(Classification::Uncertain(reason))
        }
        _ => unreachable!("nonzero bivariate signs returned above"),
    }
}

/// Try a nonconstant single-axis equation as a modulus, inspecting the first axis first.
/// Its remainder agrees with the target on the equation’s zero set.
pub(super) fn reduce_bivariate_by_single_axis_equation(
    vanishing: &BivariatePolynomial,
    target: &BivariatePolynomial,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<BivariatePolynomial>>> {
    for axis in [
        CurveResultantParameter::First,
        CurveResultantParameter::Second,
    ] {
        let coefficients = match bivariate_single_axis_coefficients(vanishing, axis, policy)? {
            Classification::Decided(Some(coefficients)) => coefficients,
            Classification::Decided(None) => continue,
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let modulus = match polynomial_from_coefficients(coefficients, policy)? {
            Classification::Decided(Some(modulus)) if modulus.degree() > 0 => modulus,
            Classification::Decided(_) => continue,
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        return Ok(bivariate_reduce_axis(target, &modulus, axis, policy)?.map(Some));
    }
    Ok(Classification::Decided(None))
}

/// Match the proposed second selector with the rational image of the retained one.
/// A decided comparison identifies or rejects a pair. Return the map index on a match
/// so later signs can replay the same denominator and parameter orientation.
pub(super) fn parameter_pair_matches_linear_lift(
    report: &CurveIntersectionParameterLiftReport,
    retained_parameter: &BezierParameter2,
    lifted_parameter: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<BivariateParameterPairReplay>> {
    if report.status == CurveIntersectionParameterLiftStatus::BudgetExhausted
        || hypersolve::work_budget::exhaustion().is_some()
    {
        return Ok(Classification::Uncertain(
            UncertaintyReason::BudgetExhausted,
        ));
    }
    if report.status == CurveIntersectionParameterLiftStatus::StorageUnavailable {
        return Ok(Classification::Uncertain(
            UncertaintyReason::StorageUnavailable,
        ));
    }
    if report.status != CurveIntersectionParameterLiftStatus::Constructed
        || report.retained_parameter == report.lifted_parameter
    {
        return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
    }
    let mut blocker = UncertaintyReason::Predicate;
    for (map_index, map) in report.maps.iter().enumerate() {
        match crate::rational_bezier_general::rational_parameter_image_matches(
            retained_parameter,
            lifted_parameter,
            &map.numerator_coefficients,
            &map.denominator_coefficients,
            policy,
        )? {
            Classification::Decided(true) => {
                return Ok(Classification::Decided(
                    BivariateParameterPairReplay::LinearLift(report.retained_parameter, map_index),
                ));
            }
            Classification::Decided(false) => {
                return Ok(Classification::Decided(
                    BivariateParameterPairReplay::Rejected,
                ));
            }
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                return Ok(Classification::Uncertain(reason));
            }
            Classification::Uncertain(reason) => {
                blocker = reason;
                continue;
            }
        }
    }
    Ok(Classification::Uncertain(blocker))
}

/// Count common roots over one algebraic base within the other projection’s isolator.
/// A positive count identifies the candidate only because its projection separates all
/// possible common roots there. A whole common fiber is a boundary uncertainty.
pub(super) fn parameter_pair_matches_specialized_fiber(
    first: &BivariatePolynomial,
    second: &BivariatePolynomial,
    retained_axis: CurveResultantParameter,
    retained_parameter: &BezierParameter2,
    fiber_parameter: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<BivariateParameterPairReplay>> {
    let (
        BezierParameter2::Algebraic(retained_parameter),
        BezierParameter2::Algebraic(fiber_parameter),
    ) = (retained_parameter, fiber_parameter)
    else {
        return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
    };
    let report = count_bivariate_common_fiber_roots_at_algebraic_parameter(
        first,
        second,
        retained_axis,
        &parameter_representation(retained_parameter, policy)?,
        fiber_parameter.interval().start(),
        fiber_parameter.interval().end(),
        policy.predicate_policy(),
    );
    if report.certainty == PredicateCertainty::Approximate {
        policy.observe_approximate_512();
    }
    Ok(match report.status {
        AlgebraicFiberRootCountStatus::StorageUnavailable => {
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        }
        AlgebraicFiberRootCountStatus::BudgetExhausted => {
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        }
        AlgebraicFiberRootCountStatus::Counted => match report.distinct_root_count {
            Some(0) => Classification::Decided(BivariateParameterPairReplay::Rejected),
            Some(_) => Classification::Decided(BivariateParameterPairReplay::Direct),
            None => Classification::Uncertain(UncertaintyReason::Predicate),
        },
        AlgebraicFiberRootCountStatus::IdenticallyZeroFiber => {
            Classification::Uncertain(UncertaintyReason::Boundary)
        }
        AlgebraicFiberRootCountStatus::EndpointRoot
        | AlgebraicFiberRootCountStatus::InvalidEvidence
        | AlgebraicFiberRootCountStatus::InvalidInterval
        | AlgebraicFiberRootCountStatus::UnsupportedCoefficient
        | AlgebraicFiberRootCountStatus::Undecided => {
            Classification::Uncertain(UncertaintyReason::Predicate)
        }
    })
}

/// Substitute the admitted rational map for the lifted coordinate. Sign its cleared
/// numerator at the retained parameter and restore the denominator sign for odd degree.
/// The map must already have a nonzero denominator at that selection.
/// A refused coefficient row blocks replay before either sign test.
pub(super) fn signed_bivariate_on_parameter_lift(
    polynomial: &BivariatePolynomial,
    retained_parameter: &BezierParameter2,
    retained_axis: CurveResultantParameter,
    map: &CurveIntersectionParameterLiftMap,
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    let (cleared, lifted_degree) = decided!(
        coefficient_storage(bivariate_on_parameter_lift_cleared(
            polynomial,
            retained_axis,
            map
        )),
        Ok
    );
    let cleared_sign = decided!(
        replay_coefficient_sign(&cleared, retained_parameter, policy)?,
        Ok
    );
    if cleared_sign == RealSign::Zero || lifted_degree.is_multiple_of(2) {
        return Ok(Classification::Decided(cleared_sign));
    }
    let denominator_sign = decided!(
        replay_coefficient_sign(&map.denominator_coefficients, retained_parameter, policy,)?,
        Ok
    );
    if denominator_sign == RealSign::Zero {
        return Err(CurveError::Topology(
            "selected bivariate parameter lift denominator vanished".to_owned(),
        ));
    }
    Ok(Classification::Decided(
        match (cleared_sign, denominator_sign) {
            (RealSign::Positive, RealSign::Positive) | (RealSign::Negative, RealSign::Negative) => {
                RealSign::Positive
            }
            (RealSign::Positive, RealSign::Negative) | (RealSign::Negative, RealSign::Positive) => {
                RealSign::Negative
            }
            (RealSign::Zero, _) | (_, RealSign::Zero) => {
                unreachable!("zero signs returned before multiplication")
            }
        },
    ))
}

/// Try to certify vanishing at independent algebraic selectors by counting common roots
/// with the other coordinate’s defining equation in its isolator. Prefer the lower-degree
/// base. A false return means this route supplied no positive certificate.
/// A refused equation or failed resource request stops both orientations.
pub(super) fn bivariate_parameter_pair_is_exact_common_root(
    polynomial: &BivariatePolynomial,
    first: &BezierAlgebraicParameter2,
    second: &BezierAlgebraicParameter2,
) -> CurveResult<bool> {
    use crate::storage::{bivariate_rows, first_variable, require_slots};
    let policy = &CurveContext::STRICT;
    let orientations = if first.polynomial().degree() <= second.polynomial().degree() {
        [
            CurveResultantParameter::First,
            CurveResultantParameter::Second,
        ]
    } else {
        [
            CurveResultantParameter::Second,
            CurveResultantParameter::First,
        ]
    };
    for retained_axis in orientations {
        let (source, fiber) = match retained_axis {
            CurveResultantParameter::First => (first, second),
            CurveResultantParameter::Second => (second, first),
        };
        let retained = parameter_representation(source, policy)?;
        let coefficients = fiber.polynomial().coefficients();
        let defining = require_slots(match retained_axis {
            CurveResultantParameter::First => bivariate_rows(std::iter::once(coefficients)),
            CurveResultantParameter::Second => first_variable(coefficients),
        })?;
        let report = count_bivariate_common_fiber_roots_at_algebraic_parameter(
            polynomial,
            &defining,
            retained_axis,
            &retained,
            fiber.interval().start(),
            fiber.interval().end(),
            hypersolve::PredicatePolicy::STRICT,
        );
        match report.status {
            AlgebraicFiberRootCountStatus::Counted
                if report.certainty == PredicateCertainty::Exact =>
            {
                return Ok(report.distinct_root_count.is_some_and(|count| count > 0));
            }
            AlgebraicFiberRootCountStatus::StorageUnavailable => {
                return Err(CurveError::StorageUnavailable);
            }
            AlgebraicFiberRootCountStatus::BudgetExhausted => {
                return Err(CurveError::UncertainFiniteCurveProjection {
                    reason: UncertaintyReason::BudgetExhausted,
                });
            }
            _ => {}
        }
    }
    Ok(false)
}

/// Evaluate a bivariate query at represented or isolated parameters. Specialize represented
/// coordinates directly. For two isolators try box signs, univariate and separable factors,
/// parameter relations and remainders. Return uncertainty when these routes cannot decide.
/// A work or storage refusal stops the search, including when a later
/// substitution could prove the sign. A geometric decline leaves the last
/// blocker available if none of the remaining proofs succeeds.
pub(crate) fn signed_bivariate_at_parameter_pair(
    polynomial: &BivariatePolynomial,
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    if hypersolve::work_budget::exhaustion().is_some() {
        return Ok(Classification::Uncertain(
            UncertaintyReason::BudgetExhausted,
        ));
    }
    match (first_parameter, second_parameter) {
        (BezierParameter2::Exact(first), BezierParameter2::Exact(second)) => {
            match real_sign(
                &Real::eval_poly(
                    &decided!(
                        coefficient_storage(bivariate_specialize_first(polynomial, first)),
                        Ok
                    ),
                    second,
                ),
                policy,
            ) {
                Some(sign) => Ok(Classification::Decided(sign)),
                None => Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
            }
        }
        (BezierParameter2::Exact(first), second) => replay_coefficient_sign(
            &decided!(
                coefficient_storage(bivariate_specialize_first(polynomial, first)),
                Ok
            ),
            second,
            policy,
        ),
        (first, BezierParameter2::Exact(second)) => replay_coefficient_sign(
            &decided!(
                coefficient_storage(bivariate_specialize_second(polynomial, second)),
                Ok
            ),
            first,
            policy,
        ),
        (
            first @ BezierParameter2::Algebraic(first_algebraic),
            second @ BezierParameter2::Algebraic(second_algebraic),
        ) => {
            // Most predicates at independently retained algebraic parameters
            // are nonzero and separate under a small number of exact interval
            // refinements. Prove that cheap case before attempting structural
            // reduction or concluding that the two-field value is unknown.
            if let Some(sign) = decided!(
                replay_proof(bivariate_parameter_pair_strict_sign_by_refinement(
                    polynomial,
                    first,
                    second,
                    &CurveContext::STRICT,
                ))?,
                Ok
            ) {
                return Ok(Classification::Decided(sign));
            }
            let mut blocker = UncertaintyReason::Predicate;
            // Finding a single-axis representation commits to its sign
            // result, even if the univariate predicate cannot decide.
            let single_axis = |query: &BivariatePolynomial, blocker: &mut UncertaintyReason| {
                for (axis, parameter) in [
                    (CurveResultantParameter::First, first),
                    (CurveResultantParameter::Second, second),
                ] {
                    match bivariate_single_axis_coefficients(query, axis, policy)? {
                        Classification::Decided(Some(coefficients)) => {
                            return replay_coefficient_sign(&coefficients, parameter, policy)
                                .map(Some);
                        }
                        Classification::Decided(None) => {}
                        Classification::Uncertain(reason) if reason.is_resource_failure() => {
                            return Ok(Some(Classification::Uncertain(reason)));
                        }
                        Classification::Uncertain(reason) => *blocker = reason,
                    }
                }
                Ok(None)
            };
            if let Some(sign) = single_axis(polynomial, &mut blocker)? {
                return Ok(sign);
            }
            match signed_rank_one_bivariate_at_parameter_pair(polynomial, first, second, policy)? {
                Classification::Decided(Some(sign)) => {
                    return Ok(Classification::Decided(sign));
                }
                Classification::Decided(None) => {}
                Classification::Uncertain(reason) if reason.is_resource_failure() => {
                    return Ok(Classification::Uncertain(reason));
                }
                Classification::Uncertain(reason) => blocker = reason,
            }
            if decided!(optional_predicate(first.same_value(second, policy)?), Ok) == Some(true) {
                return replay_coefficient_sign(
                    &decided!(
                        coefficient_storage(bivariate_substitute_second_equal_first(polynomial)),
                        Ok
                    ),
                    first,
                    policy,
                );
            }
            let complemented = first.clone().unit_complement()?;
            if decided!(
                optional_predicate(complemented.same_value(second, policy)?),
                Ok
            ) == Some(true)
            {
                return replay_coefficient_sign(
                    &decided!(
                        coefficient_storage(bivariate_substitute_second_equal_one_minus_first(
                            polynomial
                        )),
                        Ok
                    ),
                    first,
                    policy,
                );
            }
            match bivariate_reduce_parameter_polynomials(
                polynomial,
                first_algebraic.polynomial(),
                second_algebraic.polynomial(),
                policy,
            )? {
                Classification::Decided(reduced) => {
                    if let Some(sign) = single_axis(&reduced, &mut blocker)? {
                        return Ok(sign);
                    }
                }
                Classification::Uncertain(reason) if reason.is_resource_failure() => {
                    return Ok(Classification::Uncertain(reason));
                }
                Classification::Uncertain(reason) => blocker = reason,
            }
            if let Some((scale, offset)) = exact_parameter_affine_relation(first, second)? {
                return replay_coefficient_sign(
                    &decided!(
                        coefficient_storage(bivariate_substitute_second_equal_affine_first(
                            polynomial, &scale, &offset
                        )),
                        Ok
                    ),
                    first,
                    policy,
                );
            }
            Ok(classification_after_work(Classification::Uncertain(
                blocker,
            )))
        }
    }
}

/// Sign a univariate factor or specialization during pair or fiber replay.
/// Keep the bracket proof's storage and work limits on the same
/// classification channel as a refused coefficient row.
pub(super) fn replay_coefficient_sign(
    coefficients: &[Real],
    parameter: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    replay_proof(signed_coefficients_at_parameter(
        coefficients,
        parameter,
        policy,
    ))
}

/// A box or bracket proof can report a refused workspace or exhausted
/// work as an error. Return the same reason as terminal uncertainty so
/// another factor, a lift or an approximate predicate cannot hide it.
/// Propagate errors unrelated to resources without reinterpreting them.
fn replay_proof<T>(proof: CurveResult<Classification<T>>) -> CurveResult<Classification<T>> {
    match proof {
        Err(CurveError::StorageUnavailable) => Ok(Classification::Uncertain(
            UncertaintyReason::StorageUnavailable,
        )),
        Err(CurveError::UncertainFiniteCurveProjection { reason })
            if reason.is_resource_failure() =>
        {
            Ok(Classification::Uncertain(reason))
        }
        result => result,
    }
}

/// Copy one column in ascending row order. An absent entry in a ragged
/// row contributes zero. Reserve the whole column before cloning scalars.
pub(super) fn coefficient_column(rows: &[Vec<Real>], index: usize) -> Classification<Vec<Real>> {
    let mut column = decided!(workspace(rows.len()));
    column.extend(
        rows.iter()
            .map(|row| row.get(index).cloned().unwrap_or_else(Real::zero)),
    );
    decided_after_work(column)
}

/// Check a separable coefficient matrix by its pivot minors, treating missing entries
/// as zero. Sign its pivot row and column at their respective selectors and compensate
/// for the pivot sign. A nonzero minor declines the factorization.
/// A known zero factor resolves an undecided geometric sign on the other
/// axis. Neither factor may override a work or storage refusal.
pub(super) fn signed_rank_one_bivariate_at_parameter_pair(
    polynomial: &BivariatePolynomial,
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<RealSign>>> {
    decided!(decided_after_work(()), Ok);
    let column_count = polynomial
        .coefficients
        .iter()
        .map(Vec::len)
        .max()
        .unwrap_or(0);
    let mut pivot = None;
    let mut unknown = false;
    for (row_index, row) in polynomial.coefficients.iter().enumerate() {
        for column_index in 0..column_count {
            let coefficient = row.get(column_index).cloned().unwrap_or_else(Real::zero);
            match real_sign(&coefficient, policy) {
                Some(RealSign::Zero) => {}
                Some(sign @ (RealSign::Positive | RealSign::Negative)) => {
                    pivot = Some((row_index, column_index, coefficient, sign));
                    break;
                }
                None => unknown = true,
            }
        }
        if pivot.is_some() {
            break;
        }
    }
    let Some((pivot_row_index, pivot_column_index, pivot_value, pivot_sign)) = pivot else {
        return Ok(if unknown {
            Classification::Uncertain(UncertaintyReason::RealSign)
        } else {
            Classification::Decided(Some(RealSign::Zero))
        });
    };
    let pivot_row = &polynomial.coefficients[pivot_row_index];
    for row in &polynomial.coefficients {
        let column_value = row
            .get(pivot_column_index)
            .cloned()
            .unwrap_or_else(Real::zero);
        for column_index in 0..column_count {
            let coefficient = row.get(column_index).cloned().unwrap_or_else(Real::zero);
            let row_value = pivot_row
                .get(column_index)
                .cloned()
                .unwrap_or_else(Real::zero);
            match real_sign(
                &(coefficient * &pivot_value - &column_value * row_value),
                policy,
            ) {
                Some(RealSign::Zero) => {}
                Some(RealSign::Positive | RealSign::Negative) => {
                    return Ok(Classification::Decided(None));
                }
                None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
            }
        }
    }

    let first_sign = {
        let column = decided!(
            coefficient_column(&polynomial.coefficients, pivot_column_index),
            Ok
        );
        replay_coefficient_sign(&column, first_parameter, policy)?
    };
    if let Classification::Uncertain(reason) = first_sign
        && reason.is_resource_failure()
    {
        return Ok(Classification::Uncertain(reason));
    }
    let second_sign = if pivot_row.len() == column_count {
        replay_coefficient_sign(pivot_row, second_parameter, policy)?
    } else {
        let mut row = decided!(workspace(column_count), Ok);
        row.extend_from_slice(pivot_row);
        row.resize_with(column_count, Real::zero);
        replay_coefficient_sign(&row, second_parameter, policy)?
    };
    if let Classification::Uncertain(reason) = second_sign
        && reason.is_resource_failure()
    {
        return Ok(Classification::Uncertain(reason));
    }
    Ok(match (first_sign, second_sign) {
        (Classification::Decided(RealSign::Zero), _)
        | (_, Classification::Decided(RealSign::Zero)) => {
            Classification::Decided(Some(RealSign::Zero))
        }
        (Classification::Decided(first), Classification::Decided(second)) => {
            Classification::Decided(Some(product_sign(product_sign(first, second), pivot_sign)))
        }
        (Classification::Uncertain(reason), _) | (_, Classification::Uncertain(reason)) => {
            Classification::Uncertain(reason)
        }
    })
}

/// Take successive remainders by the first and second coordinate equations. The result
/// agrees with the original query wherever both selected parameters satisfy those equations.
pub(super) fn bivariate_reduce_parameter_polynomials(
    polynomial: &BivariatePolynomial,
    first: &BezierParameterPolynomial,
    second: &BezierParameterPolynomial,
    policy: &CurveContext,
) -> CurveResult<Classification<BivariatePolynomial>> {
    let first_reduced = decided!(
        bivariate_reduce_axis(polynomial, first, CurveResultantParameter::First, policy)?,
        Ok
    );
    bivariate_reduce_axis(
        &first_reduced,
        second,
        CurveResultantParameter::Second,
        policy,
    )
}

/// Reduce each power-basis column or row modulo the given univariate equation on its
/// axis. Lower-degree inputs pass through as a fallible copy. Missing
/// coefficients in ragged rows are zero. A refused column, row or transpose
/// stops both axes before any partial remainder can escape.
pub(super) fn bivariate_reduce_axis(
    polynomial: &BivariatePolynomial,
    modulus: &BezierParameterPolynomial,
    axis: CurveResultantParameter,
    policy: &CurveContext,
) -> CurveResult<Classification<BivariatePolynomial>> {
    decided!(decided_after_work(()), Ok);
    let rows = &polynomial.coefficients;
    let width = || rows.iter().map(Vec::len).max().unwrap_or(0);
    let axis_len = match axis {
        CurveResultantParameter::First => rows.len(),
        CurveResultantParameter::Second => width(),
    };
    if modulus.degree() > axis_len.saturating_sub(1) {
        return Ok(classification_after_work(copy_bivariate(polynomial)));
    }

    let coefficients = match axis {
        CurveResultantParameter::First => {
            let second_count = width();
            let mut columns = decided!(workspace(second_count), Ok);
            for second_power in 0..second_count {
                let column = decided!(coefficient_column(rows, second_power), Ok);
                columns.push(decided!(modulus.reduce_power_basis(column, policy)?, Ok));
            }
            let first_count = columns.iter().map(Vec::len).max().unwrap_or(0);
            let mut coefficients = decided!(workspace(first_count), Ok);
            for first_power in 0..first_count {
                coefficients.push(decided!(coefficient_column(&columns, first_power), Ok));
            }
            coefficients
        }
        CurveResultantParameter::Second => {
            let mut coefficients = decided!(workspace(rows.len()), Ok);
            for row in rows {
                let row = decided!(copy(row), Ok);
                coefficients.push(decided!(modulus.reduce_power_basis(row, policy)?, Ok));
            }
            coefficients
        }
    };
    Ok(decided_after_work(BivariatePolynomial::new(coefficients)))
}

/// Extract ascending coefficients on one axis if all coefficients of positive powers of
/// the other axis vanish. A nonzero off-axis term disproves the representation. An
/// undecided off-axis sign can prevent extraction. A refused coefficient
/// buffer must reach the caller even when another sign proof is available.
pub(super) fn bivariate_single_axis_coefficients(
    polynomial: &BivariatePolynomial,
    axis: CurveResultantParameter,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<Vec<Real>>>> {
    decided!(decided_after_work(()), Ok);
    let rows = &polynomial.coefficients;
    let (skip_rows, skip_columns) = match axis {
        CurveResultantParameter::First => (0, 1),
        CurveResultantParameter::Second => (1, 0),
    };
    let mut unknown = false;
    for row in rows.iter().skip(skip_rows) {
        for coefficient in row.iter().skip(skip_columns) {
            match real_sign(coefficient, policy) {
                Some(RealSign::Zero) => {}
                Some(RealSign::Positive | RealSign::Negative) => {
                    return Ok(decided_after_work(None));
                }
                None => unknown = true,
            }
        }
    }
    if unknown {
        return Ok(classification_after_work(Classification::Uncertain(
            UncertaintyReason::RealSign,
        )));
    }
    let coefficients = match axis {
        CurveResultantParameter::First => coefficient_column(rows, 0),
        CurveResultantParameter::Second => copy(rows.first().map_or(&[], Vec::as_slice)),
    };
    Ok(classification_after_work(coefficients.map(Some)))
}

/// Confirm that a known vanishing speed has roots only at the closed range endpoints.
/// A rootless result conflicts with the caller’s prior vanishing test and yields uncertainty.
///
/// An identically zero polynomial is an interior singularity. An uncertain
/// endpoint comparison stays uncertain instead of dropping a one-sided frame.
pub(super) fn polynomial_roots_touch_only_range_endpoints(
    coefficients: &[Real],
    range: &CurveParameterRange2,
    policy: &CurveContext,
) -> CurveResult<Classification<bool>> {
    let polynomial = match polynomial_from_coefficients(coefficients.to_vec(), policy)? {
        Classification::Decided(Some(polynomial)) => polynomial,
        Classification::Decided(None) => return Ok(Classification::Decided(false)),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    let roots = decided!(
        CurveParameterDomain2::new(range, None).finite_roots(&polynomial, policy)?,
        Ok
    );
    if roots.is_empty() {
        return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
    }
    for root in roots {
        let root = CurveParameter2::from(root);
        let at_start = root.cmp_by_refinement(range.start(), policy)?;
        let at_end = root.cmp_by_refinement(range.end(), policy)?;
        match (at_start, at_end) {
            (Classification::Decided(std::cmp::Ordering::Equal), _)
            | (_, Classification::Decided(std::cmp::Ordering::Equal)) => {}
            (
                Classification::Decided(std::cmp::Ordering::Less | std::cmp::Ordering::Greater),
                Classification::Decided(std::cmp::Ordering::Less | std::cmp::Ordering::Greater),
            ) => return Ok(Classification::Decided(false)),
            (Classification::Uncertain(reason), _) | (_, Classification::Uncertain(reason)) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
    Ok(Classification::Decided(true))
}
