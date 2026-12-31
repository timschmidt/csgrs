//! Straight sweeps of retained points through an authored displacement.

use super::*;

/// Definition of a straight unit-chart curve `origin + t * displacement`.
/// The origin retains its own source and selected parameter. Copying or
/// cloning this view reuses both borrows for the original lifetime. Debug
/// formatting shows the referenced point and vector without certifying
/// incidence or providing a replay format.
#[derive(Clone, Copy, Debug)]
pub struct TranslationCurveGeometry<'a> {
    /// Exact starting point; independent coordinates may be unavailable.
    pub origin: &'a GeometricPoint3,
    /// Nonzero authored displacement over the unit interval.
    pub displacement: &'a Vector3,
}

/// Owned unit-chart sweep of a point whose source must survive evaluation.
/// Cloning shares the selected origin's immutable image and clones the
/// displacement coefficients. Debug formatting follows those fields and
/// can include the underlying source definition.
#[derive(Clone, Debug)]
pub(crate) struct TranslationCurve3 {
    /// Selected spatial origin at parameter zero.
    pub(crate) origin: GeometricPoint3,
    /// Exact change of position over the full unit chart.
    pub(crate) displacement: Vector3,
}

impl Curve3 {
    /// Constructs the straight sweep of a retained point over the unit interval.
    ///
    /// An authored origin uses the native line representation. Otherwise the
    /// source point is retained. Evaluation and subdivision at authored scalar
    /// parameters preserve that source through exact translation; evaluating
    /// an independently selected sweep parameter is currently unsupported.
    /// [Inverse location](Self::parameters_of) can recover a represented
    /// parameter even when the translated point has no stored coordinates.
    pub fn translation(origin: GeometricPoint3, displacement: Vector3) -> GeometryResult<Self> {
        crate::context::strict(|| {
            require_positive(&displacement.norm_squared(), GeometryError::DegenerateLine)?;
            if let Some(point) = origin.try_coordinates() {
                return Self::line(point.clone(), point.clone() + &displacement);
            }
            Self::from_parts(
                CurveGeometry3::Translation(share_geometry(TranslationCurve3 {
                    origin,
                    displacement,
                })?),
                ParameterDomain::unit(),
            )
        })
    }

    /// Borrows the retained straight-sweep definition, when present.
    pub fn translation_geometry(&self) -> Option<TranslationCurveGeometry<'_>> {
        let CurveGeometry3::Translation(line) = &self.data.geometry else {
            return None;
        };
        Some(TranslationCurveGeometry {
            origin: &line.origin,
            displacement: &line.displacement,
        })
    }
}

/// A translation moves each frame origin or first control by the same
/// displacement as the selected image. Different source descriptions need
/// not agree here, so this reference supplies candidates only.
fn translation_reference(point: &GeometricPoint3) -> Option<&Point3> {
    let curve = if let Some((surface, _)) = point.surface_source() {
        match &surface.data.geometry {
            SurfaceGeometry::Plane(plane) => return Some(&plane.origin),
            SurfaceGeometry::Cylinder(cylinder) => return Some(&cylinder.origin),
            SurfaceGeometry::Cone(cone) => return Some(&cone.apex),
            SurfaceGeometry::RationalBezier(patch) => return Some(&patch.control_points[0][0]),
            SurfaceGeometry::Nurbs(patch) => return Some(&patch.control_points[0][0]),
            SurfaceGeometry::Extrusion(sweep) => &sweep.profile,
            _ => return None,
        }
    } else {
        point.curve_source()?.0
    };
    match &curve.data.geometry {
        CurveGeometry3::Line(line) => Some(&line.start),
        CurveGeometry3::PlanarImage(frame) => Some(&frame.origin),
        CurveGeometry3::RationalBezier(span) => span.control_points.first(),
        CurveGeometry3::Nurbs(spline) => spline.control_points.first(),
        _ => None,
    }
}

impl TranslationCurve3 {
    /// Project a possible source translation onto the nonzero displacement.
    /// A failed guess cannot exclude a different description of the same point.
    /// A varying coordinate with scalar views fixes the only possible parameter.
    /// A constant coordinate can prove exclusion. If all proofs fail, retain
    /// the first unresolved comparison or report an unsupported inverse.
    /// Invalid operations and exhausted work stop the search immediately.
    pub(super) fn parameters_of(
        &self,
        domain: &ParameterRange,
        point: &GeometricPoint3,
    ) -> GeometryResult<CurveParameterLocation> {
        use CurveParameterLocation::{None as Outside, Parameters};
        let d = &self.displacement;
        let verify = |t: Real| -> GeometryResult<CurveParameterLocation> {
            if domain.contains_real(&t)? && self.point_at(&t)?.coincides_with(point)? {
                Ok(Parameters(crate::reservation::geometry_vec([t.into()])?))
            } else {
                Ok(Outside)
            }
        };
        let proposal = translation_reference(&self.origin)
            .zip(translation_reference(point))
            .into_iter()
            .map(|(a, b)| (d.dot(&(b - a)) / d.norm_squared()).map_err(GeometryError::Numeric));
        let endpoints = [Real::zero(), Real::one()].into_iter().map(Ok);
        let matches = proposal.chain(endpoints).map(|candidate| {
            Ok(match verify(candidate?)? {
                Outside => None,
                visit => Some(visit),
            })
        });

        let coordinate = |i: usize, axis: Axis| -> GeometryResult<Option<CurveParameterLocation>> {
            if decided_order(compare_reals(
                &d[i],
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))?
            .is_eq()
            {
                return Ok(
                    (!self.origin.compare_coordinate(point, axis)?.is_eq()).then_some(Outside)
                );
            }
            let mut direction = Vector3::zeros();
            direction[i] = Real::one();
            let a = self
                .origin
                .linear_form_parameter(&direction, &Real::zero())?;
            let Some(start) = a.try_real() else {
                return Ok(None);
            };
            let delta = point.linear_form_parameter(&direction, &(-start))?;
            let Some(delta) = delta.try_real() else {
                return Ok(None);
            };
            let t = (delta / &d[i]).map_err(GeometryError::Numeric)?;
            verify(t).map(Some)
        };
        let charts = [Axis::X, Axis::Y, Axis::Z]
            .into_iter()
            .enumerate()
            .map(|(i, axis)| coordinate(i, axis));
        let mut unresolved = None;
        for proof in matches.chain(charts) {
            match proof {
                Ok(Some(result)) => return Ok(result),
                Ok(None) => {}
                Err(error) if error.allows_alternative_proof() => {
                    unresolved.get_or_insert(error);
                }
                Err(error) => return Err(error),
            }
        }
        Err(unresolved.unwrap_or(GeometryError::UnsupportedParameterLocation))
    }

    /// Scale the displacement by the parameter and translate the retained origin. Zero reuses the origin.
    pub(super) fn point_at(&self, parameter: &Real) -> GeometryResult<GeometricPoint3> {
        if parameter == &Real::zero() {
            return Ok(self.origin.clone());
        }
        self.origin
            .transformed(&Matrix4::affine_translation(std::array::from_fn(|axis| {
                &self.displacement.0[axis] * parameter
            })))
    }

    /// Enclose the straight sweep using the two endpoint enclosures.
    pub(super) fn bounds(&self) -> GeometryResult<Aabb> {
        let a = self.origin.bounds()?;
        let b = self.point_at(&Real::one())?.bounds()?;
        exact_point_bounds(&[a.mins, a.maxs, b.mins, b.maxs])
    }

    /// Map the interval from start to end onto a new unit chart with its translated starting point.
    pub(super) fn restricted(&self, start: &Real, end: &Real) -> GeometryResult<Curve3> {
        Curve3::translation(
            self.point_at(start)?,
            self.displacement.clone() * (end - start),
        )
    }
}

/// Coordinate-view behavior of a translation whose origin is selected.
#[cfg(test)]
mod tests {
    use super::*;

    /// Require scalar evaluation to report an unavailable coordinate view while the selected midpoint remains usable.
    #[test]
    fn selected_translation_coordinate_query_reports_unrepresentable_point() {
        let parameter = hypercurve::BezierParameter2::Algebraic(
            hypercurve::BezierAlgebraicParameter2::try_isolate(
                hypercurve::BezierParameterPolynomial::try_new_power_basis(vec![
                    (-1).into(),
                    0.into(),
                    0.into(),
                    2.into(),
                ])
                .unwrap(),
                hypercurve::BezierParameterInterval::try_new(
                    (Real::from(3) / Real::from(4)).unwrap(),
                    (Real::from(7) / Real::from(8)).unwrap(),
                )
                .unwrap(),
            )
            .unwrap(),
        );
        let source =
            Curve3::line(Point3::origin(), Point3::new(1.into(), 0.into(), 0.into())).unwrap();
        let origin = source.point_at(&Parameter::from(parameter)).unwrap();
        let line = Curve3::translation(origin.clone(), Vector3::z()).unwrap();
        let half = (Real::one() / Real::from(2)).unwrap();
        let midpoint = line.point_at(&Parameter::from(half.clone())).unwrap();
        for axis in [Axis::X, Axis::Y] {
            assert_eq!(
                midpoint.compare_coordinate(&origin, axis).unwrap(),
                Ordering::Equal
            );
        }
        assert_eq!(
            midpoint.compare_linear_form(&Vector3::z(), &half).unwrap(),
            Ordering::Equal
        );
        assert!(matches!(
            line.evaluate_real(&half),
            Err(GeometryError::UnrepresentablePoint)
        ));
    }
}
