//! Exact bounds, whole-period lifts and transitions between coincident charts.
use super::*;
use crate::reservation::{geometry_vec, push_geometry};

/// Compare real values with strict predicates. Preserve the required refinement and
/// escalation stage on an unresolved decision.
pub(crate) fn exact_order(left: &Real, right: &Real) -> Result<Ordering, GeometryError> {
    decided_order(compare_reals(left, right, crate::STRICT_PREDICATES))
}

/// Clone the lesser bound, choosing the left representation on equality. Propagate an
/// unresolved ordering.
pub(crate) fn exact_min(left: &Real, right: &Real) -> Result<Real, GeometryError> {
    Ok(if exact_order(left, right)? == Ordering::Greater {
        right.clone()
    } else {
        left.clone()
    })
}

/// Clone the greater bound, choosing the left representation on equality. Propagate
/// an unresolved ordering.
pub(crate) fn exact_max(left: &Real, right: &Real) -> Result<Real, GeometryError> {
    Ok(if exact_order(left, right)? == Ordering::Less {
        right.clone()
    } else {
        left.clone()
    })
}

/// Return whole-period translations that give a positive-length intersection
/// with the trim interval. A constant input coordinate also retains equality
/// at either trim endpoint. A nonperiodic coordinate gets zero translation.
/// Reject more than three candidate turns before filtering point contacts.
/// Propagate failed integer bounds and offset storage refusals.
pub(crate) fn periodic_offsets(
    domain: &crate::SurfaceParameterDomain,
    a: &Real,
    b: &Real,
    min: &Real,
    max: &Real,
) -> Result<Vec<Real>, GeometryError> {
    let crate::SurfaceParameterDomain::Periodic { period, .. } = domain else {
        return geometry_vec([Real::zero()]);
    };
    let lower = exact_min(a, b)?;
    let upper = exact_max(a, b)?;
    let first = ((min - &upper) / period)
        .map_err(GeometryError::Numeric)?
        .ceil_certified()
        .map_err(GeometryError::Numeric)?;
    let last = ((max - &lower) / period)
        .map_err(GeometryError::Numeric)?
        .floor_certified()
        .map_err(GeometryError::Numeric)?;
    let first = Real::new(hyperreal::Rational::from_bigint(first));
    let last = Real::new(hyperreal::Rational::from_bigint(last));
    // At most three copies intersect one supported period-wide chart.
    // This bounds enumeration independently of a distant authored origin.
    if exact_order(&(&last - &first), &Real::from(2))? == Ordering::Greater {
        return Err(GeometryError::UnsupportedIntersection);
    }
    let mut offsets = Vec::new();
    for step in 0..3 {
        let turn = &first + Real::from(step);
        if exact_order(&turn, &last)? == Ordering::Greater {
            break;
        }
        let offset = turn * period;
        let low = exact_max(&(&lower + &offset), min)?;
        let high = exact_min(&(&upper + &offset), max)?;
        let order = exact_order(&low, &high)?;
        if order == Ordering::Less
            || (order == Ordering::Equal && exact_order(&lower, &upper)? == Ordering::Equal)
        {
            push_geometry(&mut offsets, offset)?;
        }
    }
    Ok(offsets)
}

impl SurfaceIntersectionCurve {
    /// Transport a validated affine iso boundary to the selected target slot.
    /// Matching cylinder, cone or torus parameterizations reuse both charts.
    /// Coincident cylinders with different frames use a signed angular phase
    /// and height translation. The source slot keeps its original chart.
    /// A non-iso pcurve or an unavailable transition gives `None`. Failed
    /// predicates and arithmetic propagate. The target trim chooses the period lift.
    pub(crate) fn from_coincident_iso_boundary(
        curve: Curve3,
        pcurve: &Pcurve,
        edge_scale: &Real,
        edge_offset: &Real,
        source: &Surface,
        target: &Surface,
        target_operand: SurfaceIntersectionOperand,
    ) -> GeometryResult<Option<Self>> {
        let Some(mut trace) =
            Self::from_certified_iso_boundary(curve, pcurve, edge_scale, edge_offset)?
        else {
            return Ok(None);
        };
        if source.same_periodic_analytic_parameterization(target)? {
            return Ok(Some(trace));
        }
        let Some((sign, phase, height)) = source.coincident_cylinder_chart(target)? else {
            return Ok(None);
        };
        let pcurve = match target_operand {
            SurfaceIntersectionOperand::First => &mut trace.first_pcurve,
            SurfaceIntersectionOperand::Second => &mut trace.second_pcurve,
        };
        let offset = match &mut pcurve.mapping {
            SurfaceIntersectionPcurveMapping::TensorIsoU { constant } => {
                *constant = &sign * &*constant + phase;
                &height
            }
            SurfaceIntersectionPcurveMapping::TensorIsoV { constant } => {
                *constant = &sign * &*constant + height;
                &phase
            }
            _ => return Ok(None),
        };
        pcurve.source_scale = &sign * &pcurve.source_scale;
        pcurve.source_offset = &sign * &pcurve.source_offset + offset;
        Ok(Some(trace))
    }
}

impl Surface {
    /// For two equal-radius cylinders on the same axis line, return
    /// `(sign, phase, height)`. Target coordinates are
    /// `(sign * u + phase, sign * v + height)`, where the right-handed
    /// frames make the same sign apply to both coordinates. Distinct
    /// carriers and other families yield `None`. Undecided tests propagate.
    pub(crate) fn coincident_cylinder_chart(
        &self,
        target: &Self,
    ) -> GeometryResult<Option<(Real, Real, Real)>> {
        let (SurfaceGeometry::Cylinder(source), SurfaceGeometry::Cylinder(target)) =
            (&self.data.geometry, &target.data.geometry)
        else {
            return Ok(None);
        };
        let equal = |a: &Real, b: &Real| -> GeometryResult<bool> {
            Ok(decided_order(compare_reals(a, b, crate::STRICT_PREDICATES))? == Ordering::Equal)
        };
        let displacement = &source.origin - &target.origin;
        if !equal(&source.radius, &target.radius)?
            || !equal(
                &source.frame.z.cross(&target.frame.z).norm_squared(),
                &Real::zero(),
            )?
            || !equal(
                &displacement.cross(&target.frame.z).norm_squared(),
                &Real::zero(),
            )?
        {
            return Ok(None);
        }
        let sign = source.frame.z.dot(&target.frame.z);
        let phase = AngleChart::Periodic.atan2(
            source.frame.x.dot(&target.frame.y),
            source.frame.x.dot(&target.frame.x),
        )?;
        let height = displacement.dot(&target.frame.z);
        Ok(Some((sign, phase, height)))
    }

    /// Map a source UV point into a coincident cylinder's unwrapped target chart.
    /// The caller selects whole-period copies against its authored face trim.
    pub(crate) fn coincident_cylinder_parameter(
        &self,
        target: &Self,
        parameter: &Point2,
    ) -> GeometryResult<Option<Point2>> {
        Ok(self
            .coincident_cylinder_chart(target)?
            .map(|(sign, phase, height)| {
                Point2::new(&sign * &parameter.x + phase, sign * &parameter.y + height)
            }))
    }
}

#[cfg(test)]
/// Cylinder chart transport at translated origins and opposite frame orientations.
mod tests {
    use super::*;
    /// Check the unwrapped angle, height and spatial image in both operand slots.
    #[test]
    fn cylinder_chart_preserves_complete_images_and_authored_periods() {
        let source = Surface::cylinder(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            5.into(),
        )
        .unwrap();
        for reversed in [false, true] {
            let target = Surface::cylinder(
                Point3::new(0.into(), 0.into(), 13.into()),
                Vector3::y(),
                if reversed {
                    Vector3::x()
                } else {
                    -Vector3::x()
                },
                if reversed {
                    -Vector3::z()
                } else {
                    Vector3::z()
                },
                5.into(),
            )
            .unwrap();
            for turns in [-100, 0, 100] {
                let angle = Real::from(turns) * Real::tau();
                for axial in [false, true] {
                    let start = Point2::new(angle.clone(), (-2).into());
                    let end = if axial {
                        Point2::new(angle.clone(), 8.into())
                    } else {
                        Point2::new(&angle + Real::pi(), (-2).into())
                    };
                    let curve = if axial {
                        Curve3::line(
                            source.evaluate_real(&start).unwrap(),
                            source.evaluate_real(&end).unwrap(),
                        )
                        .unwrap()
                    } else {
                        Curve3::circle_arc(
                            Point3::new(0.into(), 0.into(), (-2).into()),
                            Vector3::x(),
                            Vector3::y(),
                            5.into(),
                            start.x.clone(),
                            end.x.clone(),
                        )
                        .unwrap()
                    };
                    let pcurve = Pcurve::new(
                        Curve2::try_from(
                            hypercurve::LineSeg2::try_new(
                                hypercurve::Point2::new(start.x, start.y),
                                hypercurve::Point2::new(end.x, end.y),
                            )
                            .unwrap(),
                        )
                        .unwrap(),
                    );
                    for operand in [
                        SurfaceIntersectionOperand::First,
                        SurfaceIntersectionOperand::Second,
                    ] {
                        let trace = SurfaceIntersectionCurve::from_coincident_iso_boundary(
                            curve.clone(),
                            &pcurve,
                            &(curve.domain().represented_end().unwrap()
                                - curve.domain().represented_start().unwrap()),
                            curve.domain().represented_start().unwrap(),
                            &source,
                            &target,
                            operand,
                        )
                        .unwrap()
                        .unwrap();
                        for n in 0..=8 {
                            let fraction = (Real::from(n) / Real::from(8)).unwrap();
                            let t = curve.domain().represented_start().unwrap()
                                + (curve.domain().represented_end().unwrap()
                                    - curve.domain().represented_start().unwrap())
                                    * &fraction;
                            let source_uv = if axial {
                                Point2::new(
                                    angle.clone(),
                                    Real::from(-2) + Real::from(10) * &fraction,
                                )
                            } else {
                                Point2::new(&angle + Real::pi() * &fraction, (-2).into())
                            };
                            let sign = Real::from(if reversed { -1 } else { 1 });
                            let target_uv = Point2::new(
                                &sign * (&source_uv.x - (Real::pi() / Real::from(2)).unwrap()),
                                &sign * (&source_uv.y - Real::from(13)),
                            );
                            let at = |slot| {
                                crate::geometry::represented_test_surface_parameter(
                                    trace.pcurve(slot).point_at(&t.clone().into()).unwrap(),
                                )
                            };
                            let mapped = at(operand);
                            for (uv, expected) in
                                [(&mapped, &target_uv), (&at(operand.swapped()), &source_uv)]
                            {
                                for (value, wanted) in [(&uv.x, &expected.x), (&uv.y, &expected.y)]
                                {
                                    assert_eq!(
                                        compare_reals(value, wanted, crate::STRICT_PREDICATES)
                                            .value(),
                                        Some(Ordering::Equal)
                                    );
                                }
                            }
                            let actual = target.evaluate_real(&mapped).unwrap();
                            assert_eq!(
                                point3_equal(
                                    &actual,
                                    &curve.evaluate_real(&t).unwrap(),
                                    crate::STRICT_PREDICATES
                                )
                                .value(),
                                Some(true)
                            );
                        }
                    }
                }
            }
        }
    }

    /// A radial axis shift or radius change of one trillionth changes the carrier.
    #[test]
    fn cylinder_chart_rejects_near_distinct_carriers() {
        let delta: Real = "1e-12".parse().unwrap();
        let make = |x, radius| {
            Surface::cylinder(
                Point3::new(x, 0.into(), 0.into()),
                Vector3::x(),
                Vector3::y(),
                Vector3::z(),
                radius,
            )
            .unwrap()
        };
        let source = make(Real::zero(), 5.into());
        for target in [
            make(delta.clone(), 5.into()),
            make(Real::zero(), Real::from(5) + delta),
        ] {
            assert!(
                source
                    .coincident_cylinder_parameter(&target, &Point2::new(0.into(), 2.into()))
                    .unwrap()
                    .is_none()
            );
        }
    }
}
