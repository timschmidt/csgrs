//! Shared exact boundary-image proofs for validation and queries.

use crate::topology::*;

impl transfer::Subdivision<'_> {
    /// Return one exact image per directed use in the supplied cycle.
    /// The caller supplies valid slots. A spatial line with represented
    /// ends on a plane permits a projected image for queries. Retain each
    /// original chart for validation and report projection or storage errors.
    pub(super) fn wire_images(
        &self,
        wire: &Wire,
        surface: Option<&Surface>,
    ) -> Result<Vec<Curve2>, GeometryError> {
        crate::reservation::collect_geometry(wire.edge_uses.iter().map(|edge_use| {
            let edge_use = &self.edge_uses[edge_use.index()];
            let pcurve = self.pcurves[edge_use.pcurve.index()].curve().clone();
            if pcurve.family() != CurveFamily2::Line
                && let Some(surface) = surface
                && let Some(origin) = surface.plane_origin()
            {
                let edge = &self.edges[edge_use.edge.index()];
                if self.curves[edge.curve.index()].kind() == Curve3Kind::Line {
                    let (u, v) = surface.plane_directions().expect("plane frame");
                    let (start, end) = match edge_use.direction {
                        Direction::Forward => (edge.start, edge.end),
                        Direction::Reversed => (edge.end, edge.start),
                    };
                    if let (Some(start), Some(end)) = (
                        self.vertices[start.index()].point.try_coordinates(),
                        self.vertices[end.index()].point.try_coordinates(),
                    ) {
                        // A validated plane use of a canonical spatial line
                        // proves the complete affine projected image. Keep
                        // its nonlinear source chart on the model; queries
                        // need not invert it to rediscover this line.
                        let start =
                            crate::geometry::project_point_to_plane_frame(origin, u, v, start)?;
                        let end = crate::geometry::project_point_to_plane_frame(origin, u, v, end)?;
                        return Ok(Curve2::try_from(LineSeg2::try_new(
                            CurvePoint2::new(start.x, start.y),
                            CurvePoint2::new(end.x, end.y),
                        )?)?);
                    }
                }
            }
            Ok(pcurve)
        }))
    }
}

/// Sum origin-based scalar triple products over an oriented triangle fan.
/// A represented fan with fewer than three vertices contributes zero. Reaching
/// a selected point without stored coordinates asks the caller to integrate
/// the boundary instead. Errors from consumed iterator entries propagate.
pub(super) fn scalar_fan_six_volume<'a, E>(
    mut points: impl Iterator<Item = Result<&'a GeometricPoint3, E>>,
) -> Result<Option<Real>, E> {
    let Some(anchor) = points.next().transpose()? else {
        return Ok(Some(Real::zero()));
    };
    let Some(anchor) = anchor.try_coordinates() else {
        return Ok(None);
    };
    let Some(first) = points.next().transpose()? else {
        return Ok(Some(Real::zero()));
    };
    let Some(mut first) = first.try_coordinates() else {
        return Ok(None);
    };
    let mut sum = Real::zero();
    for second in points {
        let Some(second) = second?.try_coordinates() else {
            return Ok(None);
        };
        sum += Vector3::from(anchor.clone())
            .dot(&Vector3::from(first.clone()).cross(&Vector3::from(second.clone())));
        first = second;
    }
    Ok(Some(sum))
}

/// Divergence theorem for P(s,t) = origin + u*s + v*t:
/// 6V = 2 * (origin dot (u cross v)) * signed_UV_area.
/// The boundary winding includes face orientation and hole subtraction.
pub(super) fn planar_wire_six_volume(
    surface: &Surface,
    path: &CurvePath2,
) -> Result<Real, GeometryError> {
    let Some(origin) = surface.plane_origin() else {
        return Err(GeometryError::UnsupportedMeasurement);
    };
    let (u, v) = surface
        .plane_directions()
        .expect("plane origin implies plane directions");
    Ok(Real::from(2)
        * Vector3::from(origin.clone()).dot(&u.cross(v))
        * curve_path_signed_area(path)?)
}

/// Require every reassembled image to be a native line or circular
/// arc, then validate closure. Preserve storage failures separately
/// from the absence of a native segment.
pub(super) fn reassembled_contour(curves: Vec<Curve2>) -> Result<Contour2, GeometryError> {
    let segments = crate::reservation::collect_geometry(
        curves.into_iter().map(|curve| Pcurve::new(curve).segment()),
    )?;
    Ok(Contour2::try_new(segments)?)
}

/// Join compatible consecutive restrictions in traversal order, including
/// across the last-to-first seam. A seam join moves the start of the cycle.
/// Keep pieces separate when the sources or directions differ or the
/// required injectivity proof is absent. A failed exact comparison propagates.
/// The returned sequence is for validation or
/// measurement. The model keeps its original edge uses and their identities.
/// Paths with restrictions or parallels require a second buffer of up to
/// one curve per input. Reservation failure propagates before any joins.
pub(super) fn coalesce_restrictions(input: Vec<Curve2>) -> Result<Vec<Curve2>, GeometryError> {
    if !input
        .iter()
        .any(|curve| curve.source_restriction().is_some() || curve.analytic_parallel().is_some())
    {
        return Ok(input);
    }
    let mut curves = crate::reservation::reserved_geometry_buffer(input.len())?;
    for curve in input {
        if let Some(last) = curves.last_mut()
            && let Some(joined) = join_source_restrictions(last, &curve)?
        {
            *last = joined;
        } else {
            curves.push(curve);
        }
    }
    while curves.len() > 1 {
        let Some(joined) = join_source_restrictions(curves.last().expect("nonempty"), &curves[0])?
        else {
            break;
        };
        curves.pop();
        curves[0] = joined;
    }
    Ok(curves)
}

/// Exact subdivision identity: adjacent oriented intervals of the same authored
/// source cover their union once. This supplies validation evidence, never a
/// geometry repair or a topology edit.
fn join_source_restrictions(
    first: &Curve2,
    second: &Curve2,
) -> Result<Option<Curve2>, GeometryError> {
    if let (Some(first_view), Some(second_view)) =
        (first.analytic_parallel(), second.analytic_parallel())
    {
        if first_view.parallel() != second_view.parallel()
            || first_view.is_reversed() != second_view.is_reversed()
            || first
                .parameter_endpoints()
                .1
                .compare(second.parameter_endpoints().0)?
                != std::cmp::Ordering::Equal
        {
            return Ok(None);
        }
        let (Some(start), Some(end)) = (
            first.parameter_endpoints().0.as_bezier_parameter(),
            second.parameter_endpoints().1.as_bezier_parameter(),
        ) else {
            return Ok(None);
        };
        return certified_parallel_join(Curve2::try_analytic_parallel(
            first_view.parallel().clone(),
            hypercurve::BezierParameterRange2::try_new(start.clone(), end.clone())?,
        ));
    }
    let (Some((source, first_range, reversed)), Some((other, second_range, other_reversed))) =
        (first.source_restriction(), second.source_restriction())
    else {
        return Ok(None);
    };
    if source != other || reversed != other_reversed {
        return Ok(None);
    }
    // Removing an internal boundary from a simplicity proof must not hide
    // a self-contact inside the reassembled source. Lines are injective by
    // construction. Other sources need a complete image certificate, including
    // exact span joins and a common monotone coordinate for multi-span splines.
    if !matches!(source.geometry(), Some(CurveGeometry2::Line(_)))
        && !source.has_certified_injective_image()?
    {
        return Ok(None);
    }
    if first
        .parameter_endpoints()
        .1
        .compare(second.parameter_endpoints().0)
        .map_err(GeometryError::from)?
        != std::cmp::Ordering::Equal
    {
        return Ok(None);
    }
    let (start, end) = if reversed {
        (second_range.start(), first_range.end())
    } else {
        (first_range.start(), second_range.end())
    };
    let range = hypercurve::CurveParameterRange2::try_new(start.clone(), end.clone())
        .map_err(GeometryError::from)?;
    let joined = source.restrict_source(range).map_err(GeometryError::from)?;
    Ok(Some(if reversed {
        joined.reversed().map_err(GeometryError::from)?
    } else {
        joined
    }))
}

/// Keep a reconstructed parallel only when its whole image is certified injective.
/// A cusp or incomplete regularity proof leaves both original pieces in the path.
/// Propagate resource refusals and invalid input with their construction context.
fn certified_parallel_join(
    result: hypercurve::ExactCurveResult<Curve2>,
) -> Result<Option<Curve2>, GeometryError> {
    match result {
        Ok(curve) => Ok(curve.has_certified_injective_image()?.then_some(curve)),
        Err(hypercurve::ExactCurveError::Blocked(blocker))
            if !blocker.reason().is_resource_failure() =>
        {
            Ok(None)
        }
        Err(hypercurve::ExactCurveError::Invalid {
            cause: hypercurve::CurveError::Topology(_),
            ..
        }) => Ok(None),
        Err(error) => Err(error.into()),
    }
}

#[cfg(test)]
/// Source, direction, cusp and injectivity cases for cyclic reassembly.
mod tests {
    use super::*;
    use hypercurve::CurveParameterRange2;

    /// Exercise the join decision with a real unaddressable control-net error.
    /// The consumer must preserve that error just as it preserves a work refusal.
    #[test]
    fn a_storage_refusal_cannot_authorize_a_parallel_join_fallback() {
        let line = RationalBezier2::try_new(
            vec![
                CurvePoint2::from_values(0, 0),
                CurvePoint2::from_values(1, 0),
            ],
            vec![Real::one(); 2],
        )
        .unwrap();
        let error = line.elevated_to_degree(usize::MAX).unwrap_err();
        assert!(
            matches!(error, hypercurve::ExactCurveError::Blocked(blocker)
            if blocker.reason() == hypercurve::UncertaintyReason::StorageUnavailable)
        );
        assert_eq!(
            certified_parallel_join(Err(error.clone())),
            Err(GeometryError::from(error))
        );
        assert!(line.elevated_to_degree(2).is_ok());
    }

    /// Retry a refused join buffer in both directions and keep mismatched traversals separate.
    #[test]
    fn parallel_reassembly_preserves_direction_source_and_adjacency() {
        let parallel = hypercurve::QuadraticBezier2::new(
            CurvePoint2::from_values(0, 0),
            CurvePoint2::from_values(2, 2),
            CurvePoint2::from_values(4, 0),
        )
        .parallel_left(Real::one())
        .unwrap();
        let curve = Curve2::try_analytic_parallel(
            parallel,
            hypercurve::BezierParameterRange2::try_new(
                hypercurve::BezierParameter2::Exact(0.into()),
                hypercurve::BezierParameter2::Exact(1.into()),
            )
            .unwrap(),
        )
        .unwrap();
        for curve in [curve.clone(), curve.reversed().unwrap()] {
            let half = (Real::one() / Real::from(2)).unwrap();
            let (a, b) = curve.split_at(half.into()).unwrap();
            let retry = || coalesce_restrictions(vec![a.clone(), b.clone()]);
            let refused = crate::reservation::with_refused_reservation::<Curve2, _>(0, retry);
            assert!(matches!(
                refused,
                Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
            ));
            let joined = retry().unwrap();
            assert_eq!(joined.len(), 1);
            assert_eq!(
                joined[0].analytic_parallel().unwrap().parallel(),
                curve.analytic_parallel().unwrap().parallel()
            );
            assert_eq!(joined[0].parameter_endpoints(), curve.parameter_endpoints());
            assert_eq!(
                coalesce_restrictions(vec![b.clone(), a.reversed().unwrap()])
                    .unwrap()
                    .len(),
                2
            );
        }
    }

    /// Keep the two regular branches adjacent to an exact offset cusp.
    #[test]
    fn parallel_reassembly_keeps_an_interior_cusp_split() {
        let half = (Real::one() / Real::from(2)).unwrap();
        let parallel = hypercurve::QuadraticBezier2::new(
            CurvePoint2::from_values(0, 0),
            CurvePoint2::new(half, 0.into()),
            CurvePoint2::from_values(1, 1),
        )
        .parallel_left(Real::one())
        .unwrap();
        let analysis = parallel
            .singularity_analysis(&CurveParameterRange2::unit())
            .unwrap();
        let [cusp] = analysis.parallel_cusps() else {
            panic!("one cusp")
        };
        let parts = [
            (hypercurve::BezierParameter2::Exact(0.into()), cusp.clone()),
            (cusp.clone(), hypercurve::BezierParameter2::Exact(1.into())),
        ]
        .into_iter()
        .map(|(a, b)| {
            Curve2::try_analytic_parallel(
                parallel.clone(),
                hypercurve::BezierParameterRange2::try_new(a, b).unwrap(),
            )
            .unwrap()
        })
        .collect();
        assert_eq!(coalesce_restrictions(parts).unwrap().len(), 2);
    }

    /// Keep the split of a returning cubic whose full image lacks an injectivity certificate.
    #[test]
    fn reassembly_does_not_hide_a_source_without_injectivity_evidence() {
        let uv = |x, y| CurvePoint2::new(Real::from(x), Real::from(y));
        let source = Curve2::try_from(
            RationalBezier2::try_new(
                vec![uv(0, 0), uv(2, 3), uv(-2, 3), uv(0, 0)],
                vec![Real::one(); 4],
            )
            .unwrap(),
        )
        .unwrap();
        let half = (Real::one() / Real::from(2)).unwrap();
        let first = source
            .restrict_source(
                CurveParameterRange2::try_new(Real::zero().into(), half.clone().into()).unwrap(),
            )
            .unwrap();
        let second = source
            .restrict_source(
                CurveParameterRange2::try_new(half.into(), Real::one().into()).unwrap(),
            )
            .unwrap();
        assert_eq!(coalesce_restrictions(vec![first, second]).unwrap().len(), 2);
    }
}
