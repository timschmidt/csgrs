//! Certified interval reports for retained SDF expressions.
//!
//! Bounds use exact `Real` endpoints. Composed expressions can enclose a
//! wider interval when their operands depend on the same coordinates.
//! Sphere and torus intervals bound their sign-equivalent polynomial fields.
//! A square root requires a nonnegative child interval throughout the cell.
//! Comparisons that select interval endpoints use the strict construction policy.

use core::cmp::Ordering;

use hyperlimit::{Escalation, Point3, PredicateOutcome, RefinementNeed};
use hyperreal::Real;

use crate::expr::{SdfCoordinate, SdfExpr};
use crate::policy::{
    compare_reals_for_construction as compare_reals, ordered_box_corners, ordered_endpoints,
};
use crate::primitive::{
    SdfPrimitive, capsule_domain, cylinder_domain, farthest_squared_distance3_to_aabb,
    half_width_domain, radial_squared, radius_squared_domain, rounded_aabb_domain,
    squared_distance3, torus_domain,
};
use crate::status::{SdfEvidenceStatus, SdfMetricStatus, merge_certainty, merge_stage};

/// Certified scalar interval over a query domain.
#[derive(Clone, Debug, PartialEq)]
pub struct SdfInterval {
    /// Inclusive lower bound.
    pub lower: Real,
    /// Inclusive upper bound.
    pub upper: Real,
    /// Metric meaning of the bounded scalar.
    pub metric_status: SdfMetricStatus,
}

/// Report returned by interval evaluation over a closed AABB.
#[derive(Clone, Debug, PartialEq)]
pub struct SdfIntervalReport {
    /// First query corner as supplied by the caller.
    pub min: Point3,
    /// Opposite query corner as supplied by the caller.
    pub max: Point3,
    /// Certified interval, or `None` when unsupported or undecided.
    pub interval: Option<SdfInterval>,
    /// Evidence for the interval decision.
    pub evidence: SdfEvidenceStatus,
}

impl SdfIntervalReport {
    /// Returns whether the report contains a certified interval.
    pub const fn is_certified(&self) -> bool {
        self.interval.is_some() && self.evidence.is_certified()
    }
}

/// Select the enclosure needed by the consumer of each primitive.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum IntervalUse {
    /// Keep attained torus extrema for the caller's interval report.
    Report,
    /// A certified enclosure suffices for classification or a derivative bound.
    Bound,
}

/// Enclose the retained expression over the closed cell, carrying the consumer's
/// range requirements through arithmetic nodes and transformed query boxes.
pub(crate) fn interval_expr_cell(
    expr: &SdfExpr,
    min: &Point3,
    max: &Point3,
    usage: IntervalUse,
) -> PredicateOutcome<SdfInterval> {
    let child_interval = |child: &SdfExpr| interval_expr_cell(child, min, max, usage);
    match expr {
        SdfExpr::Constant(value) => constant_interval(value),
        SdfExpr::Coordinate(axis) => coordinate_interval(*axis, min, max),
        SdfExpr::Linear {
            coefficients,
            offset,
        } => linear_interval(coefficients, offset, min, max),
        SdfExpr::Primitive(primitive) => interval_primitive_cell(primitive, min, max, usage),
        SdfExpr::Union(left, right) => {
            combine_interval_pair(child_interval(left), child_interval(right), interval_min)
        }
        SdfExpr::Intersection(left, right) => {
            combine_interval_pair(child_interval(left), child_interval(right), interval_max)
        }
        SdfExpr::Add(left, right) => {
            combine_interval_pair(child_interval(left), child_interval(right), interval_add)
        }
        SdfExpr::Sub(left, right) => {
            combine_interval_pair(child_interval(left), child_interval(right), interval_sub)
        }
        SdfExpr::Mul(left, right) => {
            combine_interval_pair(child_interval(left), child_interval(right), interval_mul)
        }
        SdfExpr::Abs(inner) => map_interval_abs(child_interval(inner)),
        SdfExpr::Sqrt(inner) => map_interval_sqrt(child_interval(inner)),
        SdfExpr::Sin(_) | SdfExpr::Cos(_) | SdfExpr::Tan(_) => {
            PredicateOutcome::unknown(RefinementNeed::Unsupported, Escalation::Undecided)
        }
        SdfExpr::Complement(inner) => map_interval_complement(child_interval(inner)),
        SdfExpr::Offset { child, amount } => map_interval_offset(child_interval(child), amount),
        SdfExpr::Transform { child, transform } => {
            let Some((child_min, child_max)) = transform.inverse_aabb(min, max) else {
                return crate::transform::unsupported_transform_outcome();
            };
            interval_expr_cell(child, &child_min, &child_max, usage)
        }
    }
}

/// Enclose a constant by its singleton value over any query cell.
fn constant_interval(value: &Real) -> PredicateOutcome<SdfInterval> {
    PredicateOutcome::decided(
        SdfInterval {
            lower: value.clone(),
            upper: value.clone(),
            metric_status: SdfMetricStatus::SignEquivalent,
        },
        hyperlimit::Certainty::Exact,
        Escalation::Exact,
    )
}

/// Select one coordinate projection and strictly order its two endpoints.
fn coordinate_interval(
    axis: SdfCoordinate,
    min: &Point3,
    max: &Point3,
) -> PredicateOutcome<SdfInterval> {
    let (a, b) = match axis {
        SdfCoordinate::X => (&min.x, &max.x),
        SdfCoordinate::Y => (&min.y, &max.y),
        SdfCoordinate::Z => (&min.z, &max.z),
    };
    let (lower, upper) = match ordered_pair(a, b) {
        Ok(pair) => pair,
        Err(outcome) => return outcome,
    };
    PredicateOutcome::decided(
        SdfInterval {
            lower,
            upper,
            metric_status: SdfMetricStatus::SignEquivalent,
        },
        hyperlimit::Certainty::Exact,
        Escalation::Exact,
    )
}

/// Bound the affine expression by summing the extrema of its independent coordinate terms.
fn linear_interval(
    coefficients: &hyperlattice::Vector3,
    offset: &Real,
    min: &Point3,
    max: &Point3,
) -> PredicateOutcome<SdfInterval> {
    let coefficients = [&coefficients.0[0], &coefficients.0[1], &coefficients.0[2]];
    let (lower, upper) = match affine_interval(coefficients, offset, min, max) {
        Ok(interval) => interval,
        Err(outcome) => return outcome,
    };
    PredicateOutcome::decided(
        SdfInterval {
            lower,
            upper,
            metric_status: SdfMetricStatus::SignEquivalent,
        },
        hyperlimit::Certainty::Exact,
        Escalation::Exact,
    )
}

/// Apply primitive domain checks and enclose the corresponding scalar field.
fn interval_primitive_cell(
    primitive: &SdfPrimitive,
    min: &Point3,
    max: &Point3,
    usage: IntervalUse,
) -> PredicateOutcome<SdfInterval> {
    match primitive {
        SdfPrimitive::Plane { plane } => plane_interval(plane, min, max),
        SdfPrimitive::Sphere {
            center,
            radius_squared,
        } => match radius_squared_domain(radius_squared) {
            PredicateOutcome::Decided { value: true, .. } => {
                sphere_interval(center, radius_squared, min, max)
            }
            PredicateOutcome::Decided { value: false, .. } => {
                PredicateOutcome::unknown(RefinementNeed::Unsupported, Escalation::Undecided)
            }
            PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
        },
        SdfPrimitive::Aabb {
            min: shape_min,
            max: shape_max,
        } => aabb_interval(shape_min, shape_max, min, max),
        SdfPrimitive::RoundedAabb {
            min: shape_min,
            max: shape_max,
            radius_squared,
        } => match rounded_aabb_domain(radius_squared) {
            PredicateOutcome::Decided { value: true, .. } => {
                rounded_aabb_interval(shape_min, shape_max, radius_squared, min, max)
            }
            PredicateOutcome::Decided { value: false, .. } => {
                PredicateOutcome::unknown(RefinementNeed::Unsupported, Escalation::Undecided)
            }
            PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
        },
        SdfPrimitive::Cylinder {
            axis,
            center,
            radius_squared,
            half_height,
        } => match cylinder_domain(radius_squared, half_height) {
            PredicateOutcome::Decided { value: true, .. } => {
                cylinder_interval(*axis, center, radius_squared, half_height, min, max)
            }
            PredicateOutcome::Decided { value: false, .. } => {
                PredicateOutcome::unknown(RefinementNeed::Unsupported, Escalation::Undecided)
            }
            PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
        },
        SdfPrimitive::Capsule {
            axis,
            center,
            radius_squared,
            half_length,
        } => match capsule_domain(radius_squared, half_length) {
            PredicateOutcome::Decided { value: true, .. } => {
                capsule_interval(*axis, center, radius_squared, half_length, min, max)
            }
            PredicateOutcome::Decided { value: false, .. } => {
                PredicateOutcome::unknown(RefinementNeed::Unsupported, Escalation::Undecided)
            }
            PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
        },
        SdfPrimitive::Torus {
            axis,
            center,
            major_radius_squared,
            minor_radius_squared,
        } => match torus_domain(major_radius_squared, minor_radius_squared) {
            PredicateOutcome::Decided { value: true, .. } => torus_interval(
                *axis,
                center,
                major_radius_squared,
                minor_radius_squared,
                min,
                max,
                usage,
            ),
            PredicateOutcome::Decided { value: false, .. } => {
                PredicateOutcome::unknown(RefinementNeed::Unsupported, Escalation::Undecided)
            }
            PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
        },
        SdfPrimitive::Slab { plane, half_width } => match half_width_domain(half_width) {
            PredicateOutcome::Decided { value: true, .. } => {
                slab_interval(plane, half_width, min, max)
            }
            PredicateOutcome::Decided { value: false, .. } => {
                PredicateOutcome::unknown(RefinementNeed::Unsupported, Escalation::Undecided)
            }
            PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
        },
    }
}

/// Apply the unnormalized plane equation to the cell, retaining the sign convention of its
/// oriented normal.
fn plane_interval(
    plane: &hyperlimit::Plane3,
    min: &Point3,
    max: &Point3,
) -> PredicateOutcome<SdfInterval> {
    let coefficients = [&plane.normal.x, &plane.normal.y, &plane.normal.z];
    let (lower, upper) = match affine_interval(coefficients, &plane.offset, min, max) {
        Ok(interval) => interval,
        Err(outcome) => return outcome,
    };
    PredicateOutcome::decided(
        SdfInterval {
            lower,
            upper,
            metric_status: SdfMetricStatus::SignEquivalent,
        },
        hyperlimit::Certainty::Exact,
        Escalation::Exact,
    )
}

/// Subtract the squared radius from the nearest and farthest squared distances between the
/// center and the cell. Both extremal points belong to the cell.
fn sphere_interval(
    center: &Point3,
    radius_squared: &Real,
    min: &Point3,
    max: &Point3,
) -> PredicateOutcome<SdfInterval> {
    let closest = match closest_point_in_aabb(center, min, max) {
        Ok(point) => point,
        Err(outcome) => return outcome,
    };
    let lower = &squared_distance3(center, &closest) - radius_squared;

    let farthest = match farthest_squared_distance3_to_aabb(center, min, max) {
        PredicateOutcome::Decided { value, .. } => value,
        PredicateOutcome::Unknown { needed, stage } => {
            return PredicateOutcome::unknown(needed, stage);
        }
    };
    let upper = &farthest - radius_squared;
    PredicateOutcome::decided(
        SdfInterval {
            lower,
            upper,
            metric_status: SdfMetricStatus::SignEquivalent,
        },
        hyperlimit::Certainty::Exact,
        Escalation::Exact,
    )
}

/// Enclose the maximum of the six face residuals using ordered extents of both boxes. The
/// individual residuals can attain their lower bounds at different points.
fn aabb_interval(
    shape_min: &Point3,
    shape_max: &Point3,
    cell_min: &Point3,
    cell_max: &Point3,
) -> PredicateOutcome<SdfInterval> {
    let (shape_min, shape_max) = match ordered_box_corners(shape_min, shape_max) {
        Ok(corners) => corners,
        Err((needed, stage)) => return PredicateOutcome::unknown(needed, stage),
    };
    let (cell_min, cell_max) = match ordered_box_corners(cell_min, cell_max) {
        Ok(corners) => corners,
        Err((needed, stage)) => return PredicateOutcome::unknown(needed, stage),
    };
    let intervals = [
        (&shape_min.x - &cell_max.x, &shape_min.x - &cell_min.x),
        (&cell_min.x - &shape_max.x, &cell_max.x - &shape_max.x),
        (&shape_min.y - &cell_max.y, &shape_min.y - &cell_min.y),
        (&cell_min.y - &shape_max.y, &cell_max.y - &shape_max.y),
        (&shape_min.z - &cell_max.z, &shape_min.z - &cell_min.z),
        (&cell_min.z - &shape_max.z, &cell_max.z - &shape_max.z),
    ];
    let mut lower = intervals[0].0.clone();
    let mut upper = intervals[0].1.clone();
    for (candidate_lower, candidate_upper) in intervals.iter().skip(1) {
        lower = match max_real(lower, candidate_lower.clone()) {
            Ok(value) => value,
            Err(outcome) => return outcome,
        };
        upper = match max_real(upper, candidate_upper.clone()) {
            Ok(value) => value,
            Err(outcome) => return outcome,
        };
    }
    PredicateOutcome::decided(
        SdfInterval {
            lower,
            upper,
            metric_status: SdfMetricStatus::SignEquivalent,
        },
        hyperlimit::Certainty::Exact,
        Escalation::Exact,
    )
}

/// Hull the core support and exterior squared-distance ranges after subtracting the squared
/// radius. Inactive branches can widen the enclosure.
fn rounded_aabb_interval(
    shape_min: &Point3,
    shape_max: &Point3,
    radius_squared: &Real,
    cell_min: &Point3,
    cell_max: &Point3,
) -> PredicateOutcome<SdfInterval> {
    // Conservative union of the two retained branches used for point
    // classification: core-AABB support inside the core, and squared distance
    // outside the core. This keeps the square-root-free predicate package intact.
    let aabb = match aabb_interval(shape_min, shape_max, cell_min, cell_max) {
        PredicateOutcome::Decided { value, .. } => SdfInterval {
            lower: &value.lower - radius_squared,
            upper: &value.upper - radius_squared,
            metric_status: value.metric_status,
        },
        PredicateOutcome::Unknown { needed, stage } => {
            return PredicateOutcome::unknown(needed, stage);
        }
    };
    let distance = match squared_distance_to_aabb_interval(shape_min, shape_max, cell_min, cell_max)
    {
        Ok(value) => SdfInterval {
            lower: &value.lower - radius_squared,
            upper: &value.upper - radius_squared,
            metric_status: value.metric_status,
        },
        Err(outcome) => return outcome,
    };
    match interval_hull(aabb, distance) {
        Ok(interval) => {
            PredicateOutcome::decided(interval, hyperlimit::Certainty::Exact, Escalation::Exact)
        }
        Err(outcome) => outcome,
    }
}

/// Bound the absolute plane residual minus the half-width in the authored plane’s
/// coefficient scale.
fn slab_interval(
    plane: &hyperlimit::Plane3,
    half_width: &Real,
    min: &Point3,
    max: &Point3,
) -> PredicateOutcome<SdfInterval> {
    match map_interval_abs(plane_interval(plane, min, max)) {
        PredicateOutcome::Decided {
            value,
            certainty,
            stage,
        } => PredicateOutcome::decided(
            SdfInterval {
                lower: &value.lower - half_width,
                upper: &value.upper - half_width,
                metric_status: SdfMetricStatus::SignEquivalent,
            },
            certainty,
            stage,
        ),
        PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
    }
}

/// Enclose the pointwise maximum of the transverse squared-radius residual and the axial
/// cap residual.
fn cylinder_interval(
    axis: SdfCoordinate,
    center: &Point3,
    radius_squared_value: &Real,
    half_height: &Real,
    min: &Point3,
    max: &Point3,
) -> PredicateOutcome<SdfInterval> {
    let radial = match cylinder_radial_interval(axis, center, radius_squared_value, min, max) {
        Ok(interval) => interval,
        Err(outcome) => return outcome,
    };
    let axial = match cylinder_axial_interval(axis, center, half_height, min, max) {
        Ok(interval) => interval,
        Err(outcome) => return outcome,
    };
    match interval_max(radial, axial) {
        Ok(interval) => {
            PredicateOutcome::decided(interval, hyperlimit::Certainty::Exact, Escalation::Exact)
        }
        Err(outcome) => outcome,
    }
}

/// Add squared radial distance to squared axial overhang beyond the segment and subtract
/// the squared radius.
fn capsule_interval(
    axis: SdfCoordinate,
    center: &Point3,
    radius_squared_value: &Real,
    half_length: &Real,
    min: &Point3,
    max: &Point3,
) -> PredicateOutcome<SdfInterval> {
    let zero = Real::zero();
    let radial = match cylinder_radial_interval(axis, center, &zero, min, max) {
        Ok(interval) => interval,
        Err(outcome) => return outcome,
    };
    let axial = match capsule_axial_squared_interval(axis, center, half_length, min, max) {
        Ok(interval) => interval,
        Err(outcome) => return outcome,
    };
    let combined = match interval_add(radial, axial) {
        Ok(interval) => interval,
        Err(outcome) => return outcome,
    };
    PredicateOutcome::decided(
        SdfInterval {
            lower: &combined.lower - radius_squared_value,
            upper: &combined.upper - radius_squared_value,
            metric_status: SdfMetricStatus::SignEquivalent,
        },
        hyperlimit::Certainty::Exact,
        Escalation::Exact,
    )
}

/// Enclose the admitted torus polynomial over independent radial and axial squared distances.
fn torus_interval(
    axis: SdfCoordinate,
    center: &Point3,
    major_radius_squared: &Real,
    minor_radius_squared: &Real,
    min: &Point3,
    max: &Point3,
    usage: IntervalUse,
) -> PredicateOutcome<SdfInterval> {
    // The field is F(u, a) = (u + a + c)^2 - 4 R^2 u, where u is the squared
    // radial distance, a the squared axial distance and c = R^2 - r^2. Over a
    // cell, u and a range independently (they use disjoint coordinates), and
    // both ranges below are exact. F is convex (its Hessian is
    // [[2, 2], [2, 2]]), so its exact range over the (u, a) rectangle has its
    // maximum at a corner and its minimum at a corner or at the stationary
    // point of an edge. Evaluating the two terms separately instead loses the
    // dependency on u and never certifies cells close to the surface.
    let radial = match cylinder_radial_interval(axis, center, &Real::zero(), min, max) {
        Ok(interval) => interval,
        Err(outcome) => return outcome,
    };
    let axial = match axis_squared_interval(axis, center, min, max) {
        Ok(interval) => interval,
        Err(outcome) => return outcome,
    };
    let range = torus_range(
        &radial,
        &axial,
        major_radius_squared,
        minor_radius_squared,
        usage,
    );
    match range {
        Ok(interval) => {
            PredicateOutcome::decided(interval, hyperlimit::Certainty::Exact, Escalation::Exact)
        }
        Err(outcome) => outcome,
    }
}

/// Return true only for a proved positive lower bound or negative upper bound.
/// An unresolved comparison cannot establish separation.
fn excludes_zero(interval: &SdfInterval) -> bool {
    let zero = Real::zero();
    match compare_reals(&interval.lower, &zero) {
        PredicateOutcome::Decided {
            value: Ordering::Greater,
            ..
        } => true,
        PredicateOutcome::Decided { .. } => matches!(
            compare_reals(&interval.upper, &zero),
            PredicateOutcome::Decided {
                value: Ordering::Less,
                ..
            }
        ),
        PredicateOutcome::Unknown { .. } => false,
    }
}

/// `(u + a + c)^2` and `4 R^2 u` bounded separately: valid but not tight.
fn torus_term_bound(
    radial: &SdfInterval,
    axial: &SdfInterval,
    major_radius_squared: &Real,
    minor_radius_squared: &Real,
) -> Result<SdfInterval, PredicateOutcome<SdfInterval>> {
    let radial_plus_axial = interval_add(radial.clone(), axial.clone())?;
    let q = SdfInterval {
        lower: &(&radial_plus_axial.lower + major_radius_squared) - minor_radius_squared,
        upper: &(&radial_plus_axial.upper + major_radius_squared) - minor_radius_squared,
        metric_status: SdfMetricStatus::SignEquivalent,
    };
    let q_squared = square_interval(q)?;
    let four_major = Real::from(4_i32) * major_radius_squared;
    let radial_term = SdfInterval {
        lower: &four_major * &radial.lower,
        upper: &four_major * &radial.upper,
        metric_status: SdfMetricStatus::SignEquivalent,
    };
    interval_sub(q_squared, radial_term)
}

/// Range of `(u + a + c)^2 - 4 R^2 u` over independent squared distances.
/// Reports require attained extrema. Bound consumers may use an enclosure
/// that proves strict sign. Either route propagates unresolved endpoint ordering.
fn torus_range(
    radial: &SdfInterval,
    axial: &SdfInterval,
    major_radius_squared: &Real,
    minor_radius_squared: &Real,
    usage: IntervalUse,
) -> Result<SdfInterval, PredicateOutcome<SdfInterval>> {
    let offset = major_radius_squared - minor_radius_squared;
    let four_major = Real::from(4_i32) * major_radius_squared;
    let field = |u: &Real, a: &Real| {
        let s = &(u + a) + &offset;
        &(&s * &s) - &(&four_major * u)
    };
    let two_major = Real::from(2_i32) * major_radius_squared;
    // When u + a + c >= 0 on the whole rectangle (any ring torus, R >= r),
    // dF/da = 2 (u + a + c) >= 0, so the maximum is on the edge a = a1 (at a
    // corner, by convexity) and the minimum on the edge a = a0.
    let smallest_sum = &(&radial.lower + &axial.lower) + &offset;
    if let PredicateOutcome::Decided {
        value: Ordering::Greater | Ordering::Equal,
        ..
    } = compare_reals(&smallest_sum, &Real::zero())
    {
        let upper = max_real(
            field(&radial.lower, &axial.upper),
            field(&radial.upper, &axial.upper),
        )?;
        let stationary = &(&two_major - &axial.lower) - &offset;
        let u = clamp_real(&stationary, &radial.lower, &radial.upper)?;
        return Ok(SdfInterval {
            lower: field(&u, &axial.lower),
            upper,
            metric_status: SdfMetricStatus::SignEquivalent,
        });
    }
    if usage == IntervalUse::Bound {
        let enclosure =
            torus_term_bound(radial, axial, major_radius_squared, minor_radius_squared)?;
        if excludes_zero(&enclosure) {
            return Ok(enclosure);
        }
    }
    let corners = [
        field(&radial.lower, &axial.lower),
        field(&radial.lower, &axial.upper),
        field(&radial.upper, &axial.lower),
        field(&radial.upper, &axial.upper),
    ];
    let mut upper = corners[0].clone();
    let mut lower = corners[0].clone();
    for corner in &corners[1..] {
        upper = max_real(upper, corner.clone())?;
        lower = min_real(lower, corner.clone())?;
    }
    // Edges of fixed a: dF/du = 2 (u + a + c) - 4 R^2 vanishes at
    // u = 2 R^2 - a - c. Edges of fixed u: dF/da = 2 (u + a + c) vanishes at
    // a = -u - c. Clamping to the edge gives that edge's minimizer.
    for a in [&axial.lower, &axial.upper] {
        let stationary = &(&two_major - a) - &offset;
        let u = clamp_real(&stationary, &radial.lower, &radial.upper)?;
        lower = min_real(lower, field(&u, a))?;
    }
    for u in [&radial.lower, &radial.upper] {
        let stationary = -&(u + &offset);
        let a = clamp_real(&stationary, &axial.lower, &axial.upper)?;
        lower = min_real(lower, field(u, &a))?;
    }
    Ok(SdfInterval {
        lower,
        upper,
        metric_status: SdfMetricStatus::SignEquivalent,
    })
}

/// Use nearest and farthest transverse coordinates for the squared-distance extrema, then
/// subtract the supplied squared radius.
fn cylinder_radial_interval(
    axis: SdfCoordinate,
    center: &Point3,
    radius_squared_value: &Real,
    min: &Point3,
    max: &Point3,
) -> Result<SdfInterval, PredicateOutcome<SdfInterval>> {
    let closest = closest_point_in_radial_aabb(axis, center, min, max)?;
    let lower = &radial_squared(axis, center, &closest) - radius_squared_value;
    let farthest = match axis {
        SdfCoordinate::X => {
            &farthest_axis_squared(&center.y, &min.y, &max.y)?
                + &farthest_axis_squared(&center.z, &min.z, &max.z)?
        }
        SdfCoordinate::Y => {
            &farthest_axis_squared(&center.x, &min.x, &max.x)?
                + &farthest_axis_squared(&center.z, &min.z, &max.z)?
        }
        SdfCoordinate::Z => {
            &farthest_axis_squared(&center.x, &min.x, &max.x)?
                + &farthest_axis_squared(&center.y, &min.y, &max.y)?
        }
    };
    Ok(SdfInterval {
        lower,
        upper: &farthest - radius_squared_value,
        metric_status: SdfMetricStatus::SignEquivalent,
    })
}

/// Bound absolute axial displacement from the center minus half-height. The query axis may
/// be reversed.
fn cylinder_axial_interval(
    axis: SdfCoordinate,
    center: &Point3,
    half_height: &Real,
    min: &Point3,
    max: &Point3,
) -> Result<SdfInterval, PredicateOutcome<SdfInterval>> {
    let (axis_min, axis_max, center_axis) = match axis {
        SdfCoordinate::X => (&min.x, &max.x, &center.x),
        SdfCoordinate::Y => (&min.y, &max.y, &center.y),
        SdfCoordinate::Z => (&min.z, &max.z, &center.z),
    };
    let (lower, upper) = ordered_pair(axis_min, axis_max)?;
    let shifted = SdfInterval {
        lower: &lower - center_axis,
        upper: &upper - center_axis,
        metric_status: SdfMetricStatus::SignEquivalent,
    };
    let absolute = abs_interval(shifted)?;
    Ok(SdfInterval {
        lower: &absolute.lower - half_height,
        upper: &absolute.upper - half_height,
        metric_status: SdfMetricStatus::SignEquivalent,
    })
}

/// Square the positive part of axial displacement beyond the segment. Points projecting
/// onto the segment have zero axial contribution.
fn capsule_axial_squared_interval(
    axis: SdfCoordinate,
    center: &Point3,
    half_length: &Real,
    min: &Point3,
    max: &Point3,
) -> Result<SdfInterval, PredicateOutcome<SdfInterval>> {
    let axial = cylinder_axial_interval(axis, center, half_length, min, max)?;
    let zero = Real::zero();
    let lower = match compare_reals(&axial.lower, &zero) {
        PredicateOutcome::Decided {
            value: Ordering::Greater,
            ..
        } => axial.lower,
        PredicateOutcome::Decided { .. } => zero.clone(),
        PredicateOutcome::Unknown { needed, stage } => {
            return Err(PredicateOutcome::unknown(needed, stage));
        }
    };
    let upper = match compare_reals(&axial.upper, &zero) {
        PredicateOutcome::Decided {
            value: Ordering::Greater,
            ..
        } => axial.upper,
        PredicateOutcome::Decided { .. } => zero,
        PredicateOutcome::Unknown { needed, stage } => {
            return Err(PredicateOutcome::unknown(needed, stage));
        }
    };
    Ok(SdfInterval {
        lower: &lower * &lower,
        upper: &upper * &upper,
        metric_status: SdfMetricStatus::SignEquivalent,
    })
}

/// Shift the projected coordinate interval by the center and bound its square.
fn axis_squared_interval(
    axis: SdfCoordinate,
    center: &Point3,
    min: &Point3,
    max: &Point3,
) -> Result<SdfInterval, PredicateOutcome<SdfInterval>> {
    let (axis_min, axis_max, center_axis) = match axis {
        SdfCoordinate::X => (&min.x, &max.x, &center.x),
        SdfCoordinate::Y => (&min.y, &max.y, &center.y),
        SdfCoordinate::Z => (&min.z, &max.z, &center.z),
    };
    let (lower, upper) = ordered_pair(axis_min, axis_max)?;
    square_interval(SdfInterval {
        lower: &lower - center_axis,
        upper: &upper - center_axis,
        metric_status: SdfMetricStatus::SignEquivalent,
    })
}

/// Square endpoints in monotone order on either half-line. Crossing zero introduces a zero
/// lower bound and uses the farther endpoint for the upper bound.
fn square_interval(interval: SdfInterval) -> Result<SdfInterval, PredicateOutcome<SdfInterval>> {
    let zero = Real::zero();
    match compare_reals(&interval.lower, &zero) {
        PredicateOutcome::Decided {
            value: Ordering::Greater | Ordering::Equal,
            ..
        } => Ok(SdfInterval {
            lower: &interval.lower * &interval.lower,
            upper: &interval.upper * &interval.upper,
            metric_status: interval.metric_status,
        }),
        PredicateOutcome::Decided { .. } => match compare_reals(&interval.upper, &zero) {
            PredicateOutcome::Decided {
                value: Ordering::Less | Ordering::Equal,
                ..
            } => Ok(SdfInterval {
                lower: &interval.upper * &interval.upper,
                upper: &interval.lower * &interval.lower,
                metric_status: interval.metric_status,
            }),
            PredicateOutcome::Decided { .. } => {
                let neg_lower = -&interval.lower;
                let upper_abs = max_real(neg_lower, interval.upper)?;
                Ok(SdfInterval {
                    lower: zero,
                    upper: &upper_abs * &upper_abs,
                    metric_status: interval.metric_status,
                })
            }
            PredicateOutcome::Unknown { needed, stage } => {
                Err(PredicateOutcome::unknown(needed, stage))
            }
        },
        PredicateOutcome::Unknown { needed, stage } => {
            Err(PredicateOutcome::unknown(needed, stage))
        }
    }
}

/// Combine decided ranges and retain their weakest certainty and furthest stage. An
/// unresolved operand or endpoint operation prevents publication of the combined range.
fn combine_interval_pair<F>(
    left: PredicateOutcome<SdfInterval>,
    right: PredicateOutcome<SdfInterval>,
    combine: F,
) -> PredicateOutcome<SdfInterval>
where
    F: FnOnce(SdfInterval, SdfInterval) -> Result<SdfInterval, PredicateOutcome<SdfInterval>>,
{
    match (left, right) {
        (
            PredicateOutcome::Decided {
                value: a,
                certainty,
                stage,
            },
            PredicateOutcome::Decided {
                value: b,
                certainty: right_certainty,
                stage: right_stage,
            },
        ) => match combine(a, b) {
            Ok(interval) => PredicateOutcome::decided(
                interval,
                merge_certainty(certainty, right_certainty),
                merge_stage(stage, right_stage),
            ),
            Err(outcome) => outcome,
        },
        (PredicateOutcome::Unknown { needed, stage }, _)
        | (_, PredicateOutcome::Unknown { needed, stage }) => {
            PredicateOutcome::unknown(needed, stage)
        }
    }
}

/// Bound pointwise minimum using the two lower bounds and the two upper bounds separately.
fn interval_min(
    left: SdfInterval,
    right: SdfInterval,
) -> Result<SdfInterval, PredicateOutcome<SdfInterval>> {
    Ok(SdfInterval {
        lower: min_real(left.lower, right.lower)?,
        upper: min_real(left.upper, right.upper)?,
        metric_status: left.metric_status.csg_pair(right.metric_status),
    })
}

/// Bound pointwise maximum using the two lower bounds and the two upper bounds separately.
fn interval_max(
    left: SdfInterval,
    right: SdfInterval,
) -> Result<SdfInterval, PredicateOutcome<SdfInterval>> {
    Ok(SdfInterval {
        lower: max_real(left.lower, right.lower)?,
        upper: max_real(left.upper, right.upper)?,
        metric_status: left.metric_status.csg_pair(right.metric_status),
    })
}

/// Enclose both inputs with the least lower endpoint and greatest upper endpoint.
fn interval_hull(
    left: SdfInterval,
    right: SdfInterval,
) -> Result<SdfInterval, PredicateOutcome<SdfInterval>> {
    Ok(SdfInterval {
        lower: min_real(left.lower, right.lower)?,
        upper: max_real(left.upper, right.upper)?,
        metric_status: left.metric_status.csg_pair(right.metric_status),
    })
}

/// Add corresponding endpoints to cover all sums, including dependent operands.
fn interval_add(
    left: SdfInterval,
    right: SdfInterval,
) -> Result<SdfInterval, PredicateOutcome<SdfInterval>> {
    Ok(SdfInterval {
        lower: &left.lower + &right.lower,
        upper: &left.upper + &right.upper,
        metric_status: left.metric_status.csg_pair(right.metric_status),
    })
}

/// Subtract opposite endpoints to cover all differences.
fn interval_sub(
    left: SdfInterval,
    right: SdfInterval,
) -> Result<SdfInterval, PredicateOutcome<SdfInterval>> {
    Ok(SdfInterval {
        lower: &left.lower - &right.upper,
        upper: &left.upper - &right.lower,
        metric_status: left.metric_status.csg_pair(right.metric_status),
    })
}

/// Select extrema from all four endpoint products by strict comparisons.
fn interval_mul(
    left: SdfInterval,
    right: SdfInterval,
) -> Result<SdfInterval, PredicateOutcome<SdfInterval>> {
    let products = [
        &left.lower * &right.lower,
        &left.lower * &right.upper,
        &left.upper * &right.lower,
        &left.upper * &right.upper,
    ];
    let mut lower = products[0].clone();
    let mut upper = products[0].clone();
    for product in products.iter().skip(1) {
        lower = min_real(lower, product.clone())?;
        upper = max_real(upper, product.clone())?;
    }
    Ok(SdfInterval {
        lower,
        upper,
        metric_status: left.metric_status.csg_pair(right.metric_status),
    })
}

/// Reverse and negate the endpoints while transporting the child receipt.
fn map_interval_complement(
    outcome: PredicateOutcome<SdfInterval>,
) -> PredicateOutcome<SdfInterval> {
    match outcome {
        PredicateOutcome::Decided {
            value,
            certainty,
            stage,
        } => PredicateOutcome::decided(
            SdfInterval {
                lower: -&value.upper,
                upper: -&value.lower,
                metric_status: value.metric_status.complemented(),
            },
            certainty,
            stage,
        ),
        PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
    }
}

/// Apply the absolute-value range rule to a completed child or propagate the unresolved
/// outcome.
fn map_interval_abs(outcome: PredicateOutcome<SdfInterval>) -> PredicateOutcome<SdfInterval> {
    match outcome {
        PredicateOutcome::Decided {
            value,
            certainty,
            stage,
        } => match abs_interval(value) {
            Ok(interval) => PredicateOutcome::decided(interval, certainty, stage),
            Err(outcome) => outcome,
        },
        PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
    }
}

/// Apply the real square-root domain and range rules to a completed child or propagate
/// uncertainty.
fn map_interval_sqrt(outcome: PredicateOutcome<SdfInterval>) -> PredicateOutcome<SdfInterval> {
    match outcome {
        PredicateOutcome::Decided {
            value,
            certainty,
            stage,
        } => match sqrt_interval(value) {
            Ok(interval) => PredicateOutcome::decided(interval, certainty, stage),
            Err(outcome) => outcome,
        },
        PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
    }
}

/// Bound absolute value on the relevant half-lines. A range crossing zero contributes zero
/// to the scalar enclosure.
fn abs_interval(interval: SdfInterval) -> Result<SdfInterval, PredicateOutcome<SdfInterval>> {
    let zero = Real::zero();
    match compare_reals(&interval.lower, &zero) {
        PredicateOutcome::Decided {
            value: Ordering::Greater | Ordering::Equal,
            ..
        } => Ok(interval),
        PredicateOutcome::Decided { .. } => match compare_reals(&interval.upper, &zero) {
            PredicateOutcome::Decided {
                value: Ordering::Less | Ordering::Equal,
                ..
            } => Ok(SdfInterval {
                lower: -&interval.upper,
                upper: -&interval.lower,
                metric_status: interval.metric_status,
            }),
            PredicateOutcome::Decided { .. } => Ok(SdfInterval {
                lower: zero,
                upper: max_real(-&interval.lower, interval.upper)?,
                metric_status: interval.metric_status,
            }),
            PredicateOutcome::Unknown { needed, stage } => {
                Err(PredicateOutcome::unknown(needed, stage))
            }
        },
        PredicateOutcome::Unknown { needed, stage } => {
            Err(PredicateOutcome::unknown(needed, stage))
        }
    }
}

/// Require a nonnegative lower endpoint before taking both square roots. A negative lower
/// bound or failed scalar root produces an unsupported interval outcome.
fn sqrt_interval(interval: SdfInterval) -> Result<SdfInterval, PredicateOutcome<SdfInterval>> {
    let zero = Real::zero();
    match compare_reals(&interval.lower, &zero) {
        PredicateOutcome::Decided {
            value: Ordering::Less,
            ..
        } => Err(PredicateOutcome::unknown(
            RefinementNeed::Unsupported,
            Escalation::Undecided,
        )),
        PredicateOutcome::Decided { .. } => {
            let lower = interval.lower.sqrt().map_err(|_| {
                PredicateOutcome::unknown(RefinementNeed::Unsupported, Escalation::Undecided)
            })?;
            let upper = interval.upper.sqrt().map_err(|_| {
                PredicateOutcome::unknown(RefinementNeed::Unsupported, Escalation::Undecided)
            })?;
            Ok(SdfInterval {
                lower,
                upper,
                metric_status: interval.metric_status,
            })
        }
        PredicateOutcome::Unknown { needed, stage } => {
            Err(PredicateOutcome::unknown(needed, stage))
        }
    }
}

/// Subtract the field offset from both endpoints in the source field’s scalar units.
fn map_interval_offset(
    outcome: PredicateOutcome<SdfInterval>,
    amount: &Real,
) -> PredicateOutcome<SdfInterval> {
    match outcome {
        PredicateOutcome::Decided {
            value,
            certainty,
            stage,
        } => PredicateOutcome::decided(
            SdfInterval {
                lower: &value.lower - amount,
                upper: &value.upper - amount,
                metric_status: value.metric_status,
            },
            certainty,
            stage,
        ),
        PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
    }
}

/// Project each coordinate into its closed interval to construct a nearest cell point.
fn closest_point_in_aabb(
    point: &Point3,
    min: &Point3,
    max: &Point3,
) -> Result<Point3, PredicateOutcome<SdfInterval>> {
    Ok(Point3::new(
        clamp_real(&point.x, &min.x, &max.x)?,
        clamp_real(&point.y, &min.y, &max.y)?,
        clamp_real(&point.z, &min.z, &max.z)?,
    ))
}

/// Sum the nearest and farthest independent squared coordinate gaps to enclose squared
/// distance to a box throughout the query.
fn squared_distance_to_aabb_interval(
    shape_min: &Point3,
    shape_max: &Point3,
    cell_min: &Point3,
    cell_max: &Point3,
) -> Result<SdfInterval, PredicateOutcome<SdfInterval>> {
    let lower = squared_aabb_gap(shape_min, shape_max, cell_min, cell_max)?;
    let dx =
        farthest_interval_distance_squared(&cell_min.x, &cell_max.x, &shape_min.x, &shape_max.x)?;
    let dy =
        farthest_interval_distance_squared(&cell_min.y, &cell_max.y, &shape_min.y, &shape_max.y)?;
    let dz =
        farthest_interval_distance_squared(&cell_min.z, &cell_max.z, &shape_min.z, &shape_max.z)?;
    let upper = &(&dx + &dy) + &dz;
    Ok(SdfInterval {
        lower,
        upper,
        metric_status: SdfMetricStatus::SignEquivalent,
    })
}

/// Sum the three squared interval gaps for the minimum squared distance between boxes.
fn squared_aabb_gap(
    shape_min: &Point3,
    shape_max: &Point3,
    cell_min: &Point3,
    cell_max: &Point3,
) -> Result<Real, PredicateOutcome<SdfInterval>> {
    let dx = interval_gap_squared(&cell_min.x, &cell_max.x, &shape_min.x, &shape_max.x)?;
    let dy = interval_gap_squared(&cell_min.y, &cell_max.y, &shape_min.y, &shape_max.y)?;
    let dz = interval_gap_squared(&cell_min.z, &cell_max.z, &shape_min.z, &shape_max.z)?;
    Ok(&(&dx + &dy) + &dz)
}

/// Order both endpoint pairs. Touching or overlapping projections have zero gap, and
/// disjoint projections contribute their squared separation.
fn interval_gap_squared(
    a_min: &Real,
    a_max: &Real,
    b_min: &Real,
    b_max: &Real,
) -> Result<Real, PredicateOutcome<SdfInterval>> {
    let (a_min, a_max) = ordered_pair(a_min, a_max)?;
    let (b_min, b_max) = ordered_pair(b_min, b_max)?;
    let gap = match compare_reals(&a_max, &b_min) {
        PredicateOutcome::Decided {
            value: Ordering::Less,
            ..
        } => &b_min - &a_max,
        PredicateOutcome::Decided { .. } => match compare_reals(&b_max, &a_min) {
            PredicateOutcome::Decided {
                value: Ordering::Less,
                ..
            } => &a_min - &b_max,
            PredicateOutcome::Decided { .. } => Real::zero(),
            PredicateOutcome::Unknown { needed, stage } => {
                return Err(PredicateOutcome::unknown(needed, stage));
            }
        },
        PredicateOutcome::Unknown { needed, stage } => {
            return Err(PredicateOutcome::unknown(needed, stage));
        }
    };
    Ok(&gap * &gap)
}

/// Take the farther query endpoint’s squared distance to the target interval. Convexity
/// guarantees a maximum at an endpoint.
fn farthest_interval_distance_squared(
    interval_min: &Real,
    interval_max: &Real,
    min: &Real,
    max: &Real,
) -> Result<Real, PredicateOutcome<SdfInterval>> {
    let from_min = squared_distance_to_interval_point(interval_min, min, max)?;
    let from_max = squared_distance_to_interval_point(interval_max, min, max)?;
    max_real(from_min, from_max)
}

/// Clamp the coordinate to the target interval and square the displacement.
fn squared_distance_to_interval_point(
    point: &Real,
    min: &Real,
    max: &Real,
) -> Result<Real, PredicateOutcome<SdfInterval>> {
    let closest = clamp_real(point, min, max)?;
    let delta = point - &closest;
    Ok(&delta * &delta)
}

/// Select the larger squared displacement from the center coordinate to either endpoint.
fn farthest_axis_squared(
    point: &Real,
    min: &Real,
    max: &Real,
) -> Result<Real, PredicateOutcome<SdfInterval>> {
    let min_delta = point - min;
    let max_delta = point - max;
    max_real(&min_delta * &min_delta, &max_delta * &max_delta)
}

/// Project onto the two transverse intervals, copying the axial coordinate unused by radial
/// distance.
fn closest_point_in_radial_aabb(
    axis: SdfCoordinate,
    point: &Point3,
    min: &Point3,
    max: &Point3,
) -> Result<Point3, PredicateOutcome<SdfInterval>> {
    let mut closest = point.clone();
    match axis {
        SdfCoordinate::X => {
            closest.y = clamp_real(&point.y, &min.y, &max.y)?;
            closest.z = clamp_real(&point.z, &min.z, &max.z)?;
        }
        SdfCoordinate::Y => {
            closest.x = clamp_real(&point.x, &min.x, &max.x)?;
            closest.z = clamp_real(&point.z, &min.z, &max.z)?;
        }
        SdfCoordinate::Z => {
            closest.x = clamp_real(&point.x, &min.x, &max.x)?;
            closest.y = clamp_real(&point.y, &min.y, &max.y)?;
        }
    }
    Ok(closest)
}

/// Return the value or its nearest endpoint after strictly ordering the bounds.
fn clamp_real(value: &Real, a: &Real, b: &Real) -> Result<Real, PredicateOutcome<SdfInterval>> {
    let (lo, hi) = ordered_pair(a, b)?;
    match compare_reals(value, &lo) {
        PredicateOutcome::Decided {
            value: Ordering::Less,
            ..
        } => Ok(lo),
        PredicateOutcome::Decided { .. } => match compare_reals(value, &hi) {
            PredicateOutcome::Decided {
                value: Ordering::Greater,
                ..
            } => Ok(hi),
            PredicateOutcome::Decided { .. } => Ok(value.clone()),
            PredicateOutcome::Unknown { needed, stage } => {
                Err(PredicateOutcome::unknown(needed, stage))
            }
        },
        PredicateOutcome::Unknown { needed, stage } => {
            Err(PredicateOutcome::unknown(needed, stage))
        }
    }
}

/// Copy endpoints in increasing order or return the refinement request for their undecided
/// order.
fn ordered_pair(a: &Real, b: &Real) -> Result<(Real, Real), PredicateOutcome<SdfInterval>> {
    let (lo, hi) = ordered_endpoints(a, b)
        .map_err(|(needed, stage)| PredicateOutcome::unknown(needed, stage))?;
    Ok((lo.clone(), hi.clone()))
}

/// Choose the lesser by strict comparison. At equality retain the left operand.
fn min_real(left: Real, right: Real) -> Result<Real, PredicateOutcome<SdfInterval>> {
    match compare_reals(&left, &right) {
        PredicateOutcome::Decided {
            value: Ordering::Greater,
            ..
        } => Ok(right),
        PredicateOutcome::Decided { .. } => Ok(left),
        PredicateOutcome::Unknown { needed, stage } => {
            Err(PredicateOutcome::unknown(needed, stage))
        }
    }
}

/// Choose the greater by strict comparison. At equality retain the left operand.
fn max_real(left: Real, right: Real) -> Result<Real, PredicateOutcome<SdfInterval>> {
    match compare_reals(&left, &right) {
        PredicateOutcome::Decided {
            value: Ordering::Less,
            ..
        } => Ok(right),
        PredicateOutcome::Decided { .. } => Ok(left),
        PredicateOutcome::Unknown { needed, stage } => {
            Err(PredicateOutcome::unknown(needed, stage))
        }
    }
}

/// Accumulate the lesser and greater endpoint products on each independent axis, starting
/// at the offset. Either order of each endpoint pair yields the same range.
fn affine_interval(
    coefficients: [&Real; 3],
    offset: &Real,
    min: &Point3,
    max: &Point3,
) -> Result<(Real, Real), PredicateOutcome<SdfInterval>> {
    let lower_endpoints = [&min.x, &min.y, &min.z];
    let upper_endpoints = [&max.x, &max.y, &max.z];
    let mut lower = offset.clone();
    let mut upper = offset.clone();

    for axis in 0..3 {
        let from_lower = coefficients[axis] * lower_endpoints[axis];
        let from_upper = coefficients[axis] * upper_endpoints[axis];
        lower = &lower + &min_real(from_lower.clone(), from_upper.clone())?;
        upper = &upper + &max_real(from_lower, from_upper)?;
    }
    Ok((lower, upper))
}
