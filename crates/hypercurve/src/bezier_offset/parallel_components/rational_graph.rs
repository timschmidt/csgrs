//! Clip a rational parameter graph to the unit square before selecting
//! overlap branches. Keep uncovered contacts and exceptional fibers distinct.

use super::*;

/// Pieces of the graph inside the closed unit square before branch selection.
pub(in crate::bezier_offset) struct RationalParameterComponentPartition {
    /// Maximal monotone runs paired with the ordering of their lifted endpoints.
    pub(in crate::bezier_offset) domains: Vec<(ParameterComponentDomain, std::cmp::Ordering)>,
    /// Boundary contacts outside the closure of every retained run.
    pub(in crate::bezier_offset) isolated_points: Vec<ParameterComponentPoint>,
}

/// A partition event retaining the polynomial conditions that vanish there.
#[derive(Clone)]
pub(super) struct RationalParameterComponentBoundary {
    /// Retained coordinate in the closed unit interval.
    parameter: BezierParameter2,
    /// The original denominator vanishes here.
    denominator_root: bool,
    /// The numerator vanishes here, including at possible common roots.
    numerator_root: bool,
    /// The numerator minus the denominator vanishes here.
    unit_equation_root: bool,
}

/// Clip the nonconstant graph of N/D to the closed unit square. Denominator,
/// derivative and square-edge roots bound cells on which one interior sign
/// sample decides direction and membership. Retain isolated boundary touches.
/// Decline a graph chart when the cleared support contains an entire fiber.
/// Build N−D once and transfer its checked row to the root isolator.
/// A refused coefficient, boundary, run or output buffer blocks the
/// complete partition. The derivative must be N′D−ND′, and the image
/// cache must refer to this same map and policy.
/// A root shared with the denominator never supplies a square-edge image.
pub(in crate::bezier_offset) fn rational_parameter_component_domains(
    map: &CurveIntersectionParameterLiftMap,
    derivative_numerator: &[Real],
    parameter_image_map: &mut RationalParameterImageMap2<'_>,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<RationalParameterComponentPartition>>> {
    crate::policy::classify_result_with_work(|| {
        let denominator_roots =
            match polynomial_unit_interval_roots(&map.denominator_coefficients, policy)? {
                Classification::Decided(Some(roots)) => roots,
                Classification::Decided(None) => return Ok(Classification::Decided(None)),
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            };
        let derivative_roots = match polynomial_unit_interval_roots(derivative_numerator, policy)? {
            Classification::Decided(Some(roots)) => roots,
            Classification::Decided(None) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
        let zero_roots = match polynomial_unit_interval_roots(&map.numerator_coefficients, policy)?
        {
            Classification::Decided(Some(roots)) => roots,
            Classification::Decided(None) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
        let unit_coefficients = match crate::bezier_power::polynomial_difference(
            &map.numerator_coefficients,
            &map.denominator_coefficients,
        ) {
            Ok(row) => row,
            Err(error) => return Ok(crate::policy::projection_failure(error)),
        };
        let unit_roots = match owned_unit_interval_roots(unit_coefficients, policy)? {
            Classification::Decided(Some(roots)) => roots,
            Classification::Decided(None) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };

        // Even when several roots coincide the two square edges need slots.
        let capacity = [
            denominator_roots.len(),
            derivative_roots.len(),
            zero_roots.len(),
            unit_roots.len(),
        ]
        .into_iter()
        .fold(2usize, usize::saturating_add);
        let mut boundaries = decided!(crate::storage::workspace(capacity), Ok);
        for boundary in [Real::zero(), Real::one()] {
            boundaries.push(RationalParameterComponentBoundary {
                parameter: BezierParameter2::Exact(boundary),
                denominator_root: false,
                numerator_root: false,
                unit_equation_root: false,
            });
        }
        for (roots, denominator_root, numerator_root, unit_equation_root) in [
            (denominator_roots, true, false, false),
            (derivative_roots, false, false, false),
            (zero_roots, false, true, false),
            (unit_roots, false, false, true),
        ] {
            for parameter in roots {
                let boundary = RationalParameterComponentBoundary {
                    parameter,
                    denominator_root,
                    numerator_root,
                    unit_equation_root,
                };
                if let Classification::Uncertain(reason) =
                    insert_rational_parameter_component_boundary(&mut boundaries, boundary, policy)?
                {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }

        // At a common root the equation D(t)u - N(t) vanishes for every u.
        // The graph partition has no authority to discharge that fiber.
        if boundaries.iter().any(|boundary| {
            boundary.denominator_root && (boundary.numerator_root || boundary.unit_equation_root)
        }) {
            return Ok(Classification::Decided(None));
        }

        let zero = Real::zero();
        let one = Real::one();
        let mut runs: Vec<(usize, usize, std::cmp::Ordering)> = Vec::new();
        for index in 0..boundaries.len().saturating_sub(1) {
            let sample = decided!(
                boundaries[index]
                    .parameter
                    .strict_scalar_between_ordered(&boundaries[index + 1].parameter, policy)?,
                Ok
            );
            let direction = match real_sign(&Real::eval_poly(derivative_numerator, &sample), policy)
            {
                Some(RealSign::Positive) => std::cmp::Ordering::Less,
                Some(RealSign::Negative) => std::cmp::Ordering::Greater,
                Some(RealSign::Zero) => return Ok(Classification::Decided(None)),
                None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
            };
            let lifted = decided!(rational_parameter_map_at(map, &sample, policy)?, Ok);
            let Some(zero_order) = compare_reals(&lifted, &zero, policy) else {
                return Ok(Classification::Uncertain(UncertaintyReason::Ordering));
            };
            let Some(unit_order) = compare_reals(&lifted, &one, policy) else {
                return Ok(Classification::Uncertain(UncertaintyReason::Ordering));
            };
            if zero_order != std::cmp::Ordering::Greater || unit_order != std::cmp::Ordering::Less {
                continue;
            }
            if let Some((_, end, previous_direction)) = runs.last_mut()
                && *end == index
                && *previous_direction == direction
                && !boundaries[index].denominator_root
            {
                *end = index + 1;
            } else {
                decided!(
                    crate::storage::push(&mut runs, (index, index + 1, direction)),
                    Ok
                );
            }
        }

        let mut covered_boundaries: Vec<bool> =
            decided!(crate::storage::defaults(boundaries.len()), Ok);
        for (start, end, _) in &runs {
            covered_boundaries[*start..=*end].fill(true);
        }
        let mut domains = decided!(crate::storage::workspace(runs.len()), Ok);
        for (start, end, direction) in runs {
            let lifted_start = match rational_parameter_component_boundary_image(
                &boundaries[start],
                parameter_image_map,
            )? {
                Classification::Decided(Some(parameter)) => parameter,
                Classification::Decided(None) => return Ok(Classification::Decided(None)),
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            };
            let lifted_end = match rational_parameter_component_boundary_image(
                &boundaries[end],
                parameter_image_map,
            )? {
                Classification::Decided(Some(parameter)) => parameter,
                Classification::Decided(None) => return Ok(Classification::Decided(None)),
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            };
            match lifted_start.cmp_by_refinement_with_policy(&lifted_end, policy)? {
                Classification::Decided(order) if order == direction => {}
                Classification::Decided(_) => return Ok(Classification::Decided(None)),
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
            domains.push((
                ParameterComponentDomain {
                    retained_start: boundaries[start].parameter.clone(),
                    retained_end: boundaries[end].parameter.clone(),
                    lifted_start,
                    lifted_end,
                },
                direction,
            ));
        }

        let mut isolated_points = Vec::new();
        let last_boundary = boundaries.len().saturating_sub(1);
        for (index, boundary) in boundaries.iter().enumerate() {
            if covered_boundaries[index]
                || (!boundary.numerator_root
                    && !boundary.unit_equation_root
                    && index != 0
                    && index != last_boundary)
            {
                continue;
            }
            let lifted_parameter =
                match rational_parameter_component_boundary_image(boundary, parameter_image_map)? {
                    Classification::Decided(Some(parameter)) => parameter,
                    Classification::Decided(None) => continue,
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                };
            decided!(
                crate::storage::push(
                    &mut isolated_points,
                    ParameterComponentPoint {
                        retained_parameter: boundary.parameter.clone(),
                        lifted_parameter,
                    }
                ),
                Ok
            );
        }
        Ok(Classification::Decided(Some(
            RationalParameterComponentPartition {
                domains,
                isolated_points,
            },
        )))
    })
}

/// Isolate the distinct roots in the closed unit interval. The zero polynomial
/// returns no finite root list. A rootless polynomial yields an empty list.
pub(in crate::bezier_offset) fn polynomial_unit_interval_roots(
    coefficients: &[Real],
    policy: &CurveContext,
) -> CurveResult<Classification<Option<Vec<BezierParameter2>>>> {
    owned_unit_interval_roots(decided!(crate::storage::copy(coefficients), Ok), policy)
}

/// Normalize an owned ascending row in place. A zero row describes
/// an entire interval and cannot supply a finite boundary list.
fn owned_unit_interval_roots(
    coefficients: Vec<Real>,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<Vec<BezierParameter2>>>> {
    let polynomial = match polynomial_from_coefficients(coefficients, policy)? {
        Classification::Decided(Some(polynomial)) => polynomial,
        Classification::Decided(None) => return Ok(Classification::Decided(None)),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    Ok(polynomial
        .isolate_unit_interval_roots_with_policy(policy)?
        .map(Some))
}

/// Insert a boundary by certified parameter order, combining vanishing
/// conditions at equal roots from independently isolated polynomials.
fn insert_rational_parameter_component_boundary(
    boundaries: &mut Vec<RationalParameterComponentBoundary>,
    boundary: RationalParameterComponentBoundary,
    policy: &CurveContext,
) -> CurveResult<Classification<()>> {
    let mut index = 0;
    while index < boundaries.len() {
        match boundary
            .parameter
            .cmp_by_refinement_with_policy(&boundaries[index].parameter, policy)?
        {
            Classification::Decided(std::cmp::Ordering::Less) => break,
            Classification::Decided(std::cmp::Ordering::Equal) => {
                boundaries[index].denominator_root |= boundary.denominator_root;
                boundaries[index].numerator_root |= boundary.numerator_root;
                boundaries[index].unit_equation_root |= boundary.unit_equation_root;
                return Ok(Classification::Decided(()));
            }
            Classification::Decided(std::cmp::Ordering::Greater) => index += 1,
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
    Ok(crate::storage::insert(boundaries, index, boundary))
}

/// Enforce the original denominator guard before using an edge equation to
/// return zero or one. Other values require a bounded image in the same chart.
fn rational_parameter_component_boundary_image(
    boundary: &RationalParameterComponentBoundary,
    parameter_image_map: &mut RationalParameterImageMap2<'_>,
) -> CurveResult<Classification<Option<BezierParameter2>>> {
    if boundary.denominator_root {
        return Ok(Classification::Decided(None));
    }
    if boundary.numerator_root {
        return Ok(Classification::Decided(Some(BezierParameter2::Exact(
            Real::zero(),
        ))));
    }
    if boundary.unit_equation_root {
        return Ok(Classification::Decided(Some(BezierParameter2::Exact(
            Real::one(),
        ))));
    }
    parameter_image_map.image(&boundary.parameter)
}

/// Evaluate the affine quotient without clipping its image. A zero original
/// denominator gives a boundary blocker and an unresolved sign propagates.
pub(super) fn rational_parameter_map_at(
    map: &CurveIntersectionParameterLiftMap,
    parameter: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<Real>> {
    let denominator = Real::eval_poly(&map.denominator_coefficients, parameter);
    match real_sign(&denominator, policy) {
        Some(RealSign::Positive | RealSign::Negative) => {}
        Some(RealSign::Zero) => return Ok(Classification::Uncertain(UncertaintyReason::Boundary)),
        None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
    }
    Ok(Classification::Decided(
        (Real::eval_poly(&map.numerator_coefficients, parameter) / denominator)?,
    ))
}
