//! Enclosures for native fields, including the extrema of the retained torus polynomial.
use super::{IntervalUse, SdfInterval, interval_add, interval_sub};
use crate::expr::SdfCoordinate;
use crate::policy::{ConstructionEvidence, ConstructionResult};
use crate::primitive::{
    SdfPrimitive, capsule_domain, cylinder_domain, farthest_squared_distance3_to_aabb,
    half_width_domain, radial_squared, radius_squared_domain, rounded_aabb_domain,
    squared_distance3, torus_domain,
};
use crate::status::SdfMetricStatus;
use core::cmp::Ordering;
use hyperlimit::Point3;
use hyperreal::Real;

impl ConstructionEvidence {
    /// Select the native field formula after checking its dimensional parameters.
    pub(super) fn primitive_range(
        &mut self,
        primitive: &SdfPrimitive,
        min: &Point3,
        max: &Point3,
        usage: IntervalUse,
    ) -> ConstructionResult<SdfInterval> {
        match primitive {
            SdfPrimitive::Plane { plane } => self.plane_interval(plane, min, max),
            SdfPrimitive::Aabb { min: a, max: b } => self.aabb_interval(a, b, min, max),
            SdfPrimitive::RoundedAabb {
                min: a,
                max: b,
                radius_squared,
            } => {
                self.require_domain(rounded_aabb_domain(radius_squared))?;
                let core = self.aabb_interval(a, b, min, max)?;
                let core = SdfInterval {
                    lower: &core.lower - radius_squared,
                    upper: &core.upper - radius_squared,
                    metric_status: core.metric_status,
                };
                let distance = self.squared_distance_to_aabb_interval(a, b, min, max)?;
                let outside = SdfInterval {
                    lower: &distance.lower - radius_squared,
                    upper: &distance.upper - radius_squared,
                    metric_status: distance.metric_status,
                };
                self.interval_hull(core, outside)
            }
            SdfPrimitive::Sphere {
                center,
                radius_squared,
            } => {
                self.require_domain(radius_squared_domain(radius_squared))?;
                let nearest = self.closest_point_in_aabb(center, min, max)?;
                let lower = &squared_distance3(center, &nearest) - radius_squared;
                let farthest =
                    self.consume(farthest_squared_distance3_to_aabb(center, min, max))?;
                Ok(SdfInterval {
                    lower,
                    upper: &farthest - radius_squared,
                    metric_status: SdfMetricStatus::SignEquivalent,
                })
            }
            SdfPrimitive::Slab { plane, half_width } => {
                self.require_domain(half_width_domain(half_width))?;
                let plane = self.plane_interval(plane, min, max)?;
                let absolute = self.abs_interval(plane)?;
                Ok(SdfInterval {
                    lower: &absolute.lower - half_width,
                    upper: &absolute.upper - half_width,
                    metric_status: absolute.metric_status,
                })
            }
            SdfPrimitive::Cylinder {
                axis,
                center,
                radius_squared,
                half_height,
            } => {
                self.require_domain(cylinder_domain(radius_squared, half_height))?;
                let radial =
                    self.cylinder_radial_interval(*axis, center, radius_squared, min, max)?;
                let axial = self.cylinder_axial_interval(*axis, center, half_height, min, max)?;
                self.interval_max(radial, axial)
            }
            SdfPrimitive::Capsule {
                axis,
                center,
                radius_squared,
                half_length,
            } => {
                self.require_domain(capsule_domain(radius_squared, half_length))?;
                let radial =
                    self.cylinder_radial_interval(*axis, center, &Real::zero(), min, max)?;
                let axial =
                    self.capsule_axial_squared_interval(*axis, center, half_length, min, max)?;
                let range = interval_add(radial, axial);
                Ok(SdfInterval {
                    lower: &range.lower - radius_squared,
                    upper: &range.upper - radius_squared,
                    metric_status: range.metric_status,
                })
            }
            SdfPrimitive::Torus {
                axis,
                center,
                major_radius_squared,
                minor_radius_squared,
            } => {
                self.require_domain(torus_domain(major_radius_squared, minor_radius_squared))?;
                let radial =
                    self.cylinder_radial_interval(*axis, center, &Real::zero(), min, max)?;
                let axial = self.axis_squared_interval(*axis, center, min, max)?;
                self.torus_range(
                    &radial,
                    &axial,
                    major_radius_squared,
                    minor_radius_squared,
                    usage,
                )
            }
        }
    }

    /// Apply the unnormalized plane equation to the cell, retaining the sign convention of its
    /// oriented normal.
    fn plane_interval(
        &mut self,
        plane: &hyperlimit::Plane3,
        min: &Point3,
        max: &Point3,
    ) -> ConstructionResult<SdfInterval> {
        self.linear_interval(
            [&plane.normal.x, &plane.normal.y, &plane.normal.z],
            &plane.offset,
            min,
            max,
        )
    }

    /// Enclose the maximum of the six face residuals using ordered extents of both boxes. The
    /// individual residuals can attain their lower bounds at different points.
    fn aabb_interval(
        &mut self,
        shape_min: &Point3,
        shape_max: &Point3,
        cell_min: &Point3,
        cell_max: &Point3,
    ) -> ConstructionResult<SdfInterval> {
        let (shape_min, shape_max) = self.ordered_box_corners(shape_min, shape_max)?;
        let (cell_min, cell_max) = self.ordered_box_corners(cell_min, cell_max)?;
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
            lower = self.max_real(lower, candidate_lower.clone())?;
            upper = self.max_real(upper, candidate_upper.clone())?;
        }
        Ok(SdfInterval {
            lower,
            upper,
            metric_status: SdfMetricStatus::SignEquivalent,
        })
    }

    /// Return true only for a proved positive lower bound or negative upper bound.
    /// An unresolved comparison cannot establish separation.
    fn excludes_zero(&mut self, interval: &SdfInterval) -> bool {
        match self.compare(&interval.lower, &Real::zero()) {
            Ok(Ordering::Greater) => true,
            Ok(_) => matches!(
                self.compare(&interval.upper, &Real::zero()),
                Ok(Ordering::Less)
            ),
            Err(_) => false,
        }
    }

    /// `(u + a + c)^2` and `4 R^2 u` bounded separately: valid but not tight.
    fn torus_term_bound(
        &mut self,
        radial: &SdfInterval,
        axial: &SdfInterval,
        major_radius_squared: &Real,
        minor_radius_squared: &Real,
    ) -> ConstructionResult<SdfInterval> {
        let radial_plus_axial = interval_add(radial.clone(), axial.clone());
        let q = SdfInterval {
            lower: &(&radial_plus_axial.lower + major_radius_squared) - minor_radius_squared,
            upper: &(&radial_plus_axial.upper + major_radius_squared) - minor_radius_squared,
            metric_status: SdfMetricStatus::SignEquivalent,
        };
        let q_squared = self.square_interval(q)?;
        let four_major = Real::from(4_i32) * major_radius_squared;
        let radial_term = SdfInterval {
            lower: &four_major * &radial.lower,
            upper: &four_major * &radial.upper,
            metric_status: SdfMetricStatus::SignEquivalent,
        };
        Ok(interval_sub(q_squared, radial_term))
    }

    /// Range of `(u + a + c)^2 - 4 R^2 u` over independent squared distances.
    /// This convex polynomial attains its maximum at a corner. Its minimum is
    /// at a corner or edge stationary point since the two partial derivatives
    /// cannot vanish together for the admitted positive major squared radius.
    /// Reports require attained extrema. Bound consumers may use an enclosure
    /// that proves strict sign. Either route propagates unresolved endpoint ordering.
    fn torus_range(
        &mut self,
        radial: &SdfInterval,
        axial: &SdfInterval,
        major_radius_squared: &Real,
        minor_radius_squared: &Real,
        usage: IntervalUse,
    ) -> ConstructionResult<SdfInterval> {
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
        if let Ok(Ordering::Greater | Ordering::Equal) = self.compare(&smallest_sum, &Real::zero())
        {
            let upper = self.max_real(
                field(&radial.lower, &axial.upper),
                field(&radial.upper, &axial.upper),
            )?;
            let stationary = &(&two_major - &axial.lower) - &offset;
            let u = self.clamp_real(&stationary, &radial.lower, &radial.upper)?;
            return Ok(SdfInterval {
                lower: field(&u, &axial.lower),
                upper,
                metric_status: SdfMetricStatus::SignEquivalent,
            });
        }
        if usage == IntervalUse::Bound {
            let enclosure =
                self.torus_term_bound(radial, axial, major_radius_squared, minor_radius_squared)?;
            if self.excludes_zero(&enclosure) {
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
            upper = self.max_real(upper, corner.clone())?;
            lower = self.min_real(lower, corner.clone())?;
        }
        // Edges of fixed a: dF/du = 2 (u + a + c) - 4 R^2 vanishes at
        // u = 2 R^2 - a - c. Edges of fixed u: dF/da = 2 (u + a + c) vanishes at
        // a = -u - c. Clamping to the edge gives that edge's minimizer.
        for a in [&axial.lower, &axial.upper] {
            let stationary = &(&two_major - a) - &offset;
            let u = self.clamp_real(&stationary, &radial.lower, &radial.upper)?;
            lower = self.min_real(lower, field(&u, a))?;
        }
        for u in [&radial.lower, &radial.upper] {
            let stationary = -&(u + &offset);
            let a = self.clamp_real(&stationary, &axial.lower, &axial.upper)?;
            lower = self.min_real(lower, field(u, &a))?;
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
        &mut self,
        axis: SdfCoordinate,
        center: &Point3,
        radius_squared_value: &Real,
        min: &Point3,
        max: &Point3,
    ) -> ConstructionResult<SdfInterval> {
        let closest = self.closest_point_in_radial_aabb(axis, center, min, max)?;
        let lower = &radial_squared(axis, center, &closest) - radius_squared_value;
        let farthest = match axis {
            SdfCoordinate::X => {
                &self.farthest_axis_squared(&center.y, &min.y, &max.y)?
                    + &self.farthest_axis_squared(&center.z, &min.z, &max.z)?
            }
            SdfCoordinate::Y => {
                &self.farthest_axis_squared(&center.x, &min.x, &max.x)?
                    + &self.farthest_axis_squared(&center.z, &min.z, &max.z)?
            }
            SdfCoordinate::Z => {
                &self.farthest_axis_squared(&center.x, &min.x, &max.x)?
                    + &self.farthest_axis_squared(&center.y, &min.y, &max.y)?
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
        &mut self,
        axis: SdfCoordinate,
        center: &Point3,
        half_height: &Real,
        min: &Point3,
        max: &Point3,
    ) -> ConstructionResult<SdfInterval> {
        let (axis_min, axis_max, center_axis) = match axis {
            SdfCoordinate::X => (&min.x, &max.x, &center.x),
            SdfCoordinate::Y => (&min.y, &max.y, &center.y),
            SdfCoordinate::Z => (&min.z, &max.z, &center.z),
        };
        let (lower, upper) = self.ordered_endpoints(axis_min, axis_max)?;
        let shifted = SdfInterval {
            lower: lower - center_axis,
            upper: upper - center_axis,
            metric_status: SdfMetricStatus::SignEquivalent,
        };
        let absolute = self.abs_interval(shifted)?;
        Ok(SdfInterval {
            lower: &absolute.lower - half_height,
            upper: &absolute.upper - half_height,
            metric_status: SdfMetricStatus::SignEquivalent,
        })
    }

    /// Shift the projected coordinate interval by the center and bound its square.
    fn axis_squared_interval(
        &mut self,
        axis: SdfCoordinate,
        center: &Point3,
        min: &Point3,
        max: &Point3,
    ) -> ConstructionResult<SdfInterval> {
        let (axis_min, axis_max, center_axis) = match axis {
            SdfCoordinate::X => (&min.x, &max.x, &center.x),
            SdfCoordinate::Y => (&min.y, &max.y, &center.y),
            SdfCoordinate::Z => (&min.z, &max.z, &center.z),
        };
        let (lower, upper) = self.ordered_endpoints(axis_min, axis_max)?;
        self.square_interval(SdfInterval {
            lower: lower - center_axis,
            upper: upper - center_axis,
            metric_status: SdfMetricStatus::SignEquivalent,
        })
    }

    /// Project each coordinate into its closed interval to construct a nearest cell point.
    fn closest_point_in_aabb(
        &mut self,
        point: &Point3,
        min: &Point3,
        max: &Point3,
    ) -> ConstructionResult<Point3> {
        Ok(Point3::new(
            self.clamp_real(&point.x, &min.x, &max.x)?,
            self.clamp_real(&point.y, &min.y, &max.y)?,
            self.clamp_real(&point.z, &min.z, &max.z)?,
        ))
    }

    /// Sum the nearest and farthest independent squared coordinate gaps to enclose squared
    /// distance to a box throughout the query.
    fn squared_distance_to_aabb_interval(
        &mut self,
        shape_min: &Point3,
        shape_max: &Point3,
        cell_min: &Point3,
        cell_max: &Point3,
    ) -> ConstructionResult<SdfInterval> {
        let lower = self.squared_aabb_gap(shape_min, shape_max, cell_min, cell_max)?;
        let dx = self.farthest_interval_distance_squared(
            &cell_min.x,
            &cell_max.x,
            &shape_min.x,
            &shape_max.x,
        )?;
        let dy = self.farthest_interval_distance_squared(
            &cell_min.y,
            &cell_max.y,
            &shape_min.y,
            &shape_max.y,
        )?;
        let dz = self.farthest_interval_distance_squared(
            &cell_min.z,
            &cell_max.z,
            &shape_min.z,
            &shape_max.z,
        )?;
        let upper = &(&dx + &dy) + &dz;
        Ok(SdfInterval {
            lower,
            upper,
            metric_status: SdfMetricStatus::SignEquivalent,
        })
    }

    /// Sum the three squared interval gaps for the minimum squared distance between boxes.
    fn squared_aabb_gap(
        &mut self,
        shape_min: &Point3,
        shape_max: &Point3,
        cell_min: &Point3,
        cell_max: &Point3,
    ) -> ConstructionResult<Real> {
        let dx = self.interval_gap_squared(&cell_min.x, &cell_max.x, &shape_min.x, &shape_max.x)?;
        let dy = self.interval_gap_squared(&cell_min.y, &cell_max.y, &shape_min.y, &shape_max.y)?;
        let dz = self.interval_gap_squared(&cell_min.z, &cell_max.z, &shape_min.z, &shape_max.z)?;
        Ok(&(&dx + &dy) + &dz)
    }

    /// Take the farther query endpoint’s squared distance to the target interval. Convexity
    /// guarantees a maximum at an endpoint.
    fn farthest_interval_distance_squared(
        &mut self,
        interval_min: &Real,
        interval_max: &Real,
        min: &Real,
        max: &Real,
    ) -> ConstructionResult<Real> {
        let from_min = self.squared_distance_to_interval_point(interval_min, min, max)?;
        let from_max = self.squared_distance_to_interval_point(interval_max, min, max)?;
        self.max_real(from_min, from_max)
    }

    /// Clamp the coordinate to the target interval and square the displacement.
    fn squared_distance_to_interval_point(
        &mut self,
        point: &Real,
        min: &Real,
        max: &Real,
    ) -> ConstructionResult<Real> {
        let closest = self.clamp_real(point, min, max)?;
        let delta = point - &closest;
        Ok(&delta * &delta)
    }

    /// Select the larger squared displacement from the center coordinate to either endpoint.
    fn farthest_axis_squared(
        &mut self,
        point: &Real,
        min: &Real,
        max: &Real,
    ) -> ConstructionResult<Real> {
        let min_delta = point - min;
        let max_delta = point - max;
        self.max_real(&min_delta * &min_delta, &max_delta * &max_delta)
    }

    /// Project onto the two transverse intervals, copying the axial coordinate unused by radial
    /// distance.
    fn closest_point_in_radial_aabb(
        &mut self,
        axis: SdfCoordinate,
        point: &Point3,
        min: &Point3,
        max: &Point3,
    ) -> ConstructionResult<Point3> {
        let mut closest = point.clone();
        match axis {
            SdfCoordinate::X => {
                closest.y = self.clamp_real(&point.y, &min.y, &max.y)?;
                closest.z = self.clamp_real(&point.z, &min.z, &max.z)?;
            }
            SdfCoordinate::Y => {
                closest.x = self.clamp_real(&point.x, &min.x, &max.x)?;
                closest.z = self.clamp_real(&point.z, &min.z, &max.z)?;
            }
            SdfCoordinate::Z => {
                closest.x = self.clamp_real(&point.x, &min.x, &max.x)?;
                closest.y = self.clamp_real(&point.y, &min.y, &max.y)?;
            }
        }
        Ok(closest)
    }

    /// Square the positive part of axial displacement beyond the segment. Points projecting
    /// onto the segment have zero axial contribution.
    fn capsule_axial_squared_interval(
        &mut self,
        axis: SdfCoordinate,
        center: &Point3,
        half_length: &Real,
        min: &Point3,
        max: &Point3,
    ) -> ConstructionResult<SdfInterval> {
        let axial = self.cylinder_axial_interval(axis, center, half_length, min, max)?;
        let zero = Real::zero();
        let lower = if self.compare(&axial.lower, &zero)? == Ordering::Greater {
            axial.lower
        } else {
            zero.clone()
        };
        let upper = if self.compare(&axial.upper, &zero)? == Ordering::Greater {
            axial.upper
        } else {
            zero
        };
        Ok(SdfInterval {
            lower: &lower * &lower,
            upper: &upper * &upper,
            metric_status: axial.metric_status,
        })
    }

    /// Square endpoints in monotone order on either half-line. Crossing zero introduces a zero
    /// lower bound and uses the farther endpoint for the upper bound.
    fn square_interval(&mut self, interval: SdfInterval) -> ConstructionResult<SdfInterval> {
        let zero = Real::zero();
        let (lower, upper) = if self.compare(&interval.lower, &zero)? != Ordering::Less {
            (
                &interval.lower * &interval.lower,
                &interval.upper * &interval.upper,
            )
        } else if self.compare(&interval.upper, &zero)? != Ordering::Greater {
            (
                &interval.upper * &interval.upper,
                &interval.lower * &interval.lower,
            )
        } else {
            let upper_abs = self.max_real(-&interval.lower, interval.upper)?;
            (zero, &upper_abs * &upper_abs)
        };
        Ok(SdfInterval {
            lower,
            upper,
            metric_status: interval.metric_status,
        })
    }

    /// Order both endpoint pairs. Touching or overlapping projections have zero gap, and
    /// disjoint projections contribute their squared separation.
    fn interval_gap_squared(
        &mut self,
        a_min: &Real,
        a_max: &Real,
        b_min: &Real,
        b_max: &Real,
    ) -> ConstructionResult<Real> {
        let (a_min, a_max) = self.ordered_endpoints(a_min, a_max)?;
        let (b_min, b_max) = self.ordered_endpoints(b_min, b_max)?;
        let gap = if self.compare(a_max, b_min)? == Ordering::Less {
            b_min - a_max
        } else if self.compare(b_max, a_min)? == Ordering::Less {
            a_min - b_max
        } else {
            Real::zero()
        };
        Ok(&gap * &gap)
    }

    /// Return the value or its nearest endpoint after strictly ordering the bounds.
    fn clamp_real(&mut self, value: &Real, a: &Real, b: &Real) -> ConstructionResult<Real> {
        let (lo, hi) = self.ordered_endpoints(a, b)?;
        if self.compare(value, lo)? == Ordering::Less {
            Ok(lo.clone())
        } else if self.compare(value, hi)? == Ordering::Greater {
            Ok(hi.clone())
        } else {
            Ok(value.clone())
        }
    }
}
