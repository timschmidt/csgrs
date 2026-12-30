//! Metric and chart transport owned by native BREP geometry.
use std::cell::OnceCell;

use super::*;

/// One affine map's lazily certified positive similarity scale. Polynomial
/// carriers need no metric proof and retain their general affine domain.
pub(crate) struct TransformMetric<'a> {
    /// Borrowed world transform shared by the geometry and its certificates.
    matrix: &'a Matrix4,
    /// First scale query's result, including any failure, for this map and batch.
    scale: OnceCell<GeometryResult<Real>>,
}

impl<'a> TransformMetric<'a> {
    /// Begin a transform batch without evaluating any metric predicates.
    pub(crate) fn new(matrix: &'a Matrix4) -> Self {
        Self {
            matrix,
            scale: OnceCell::new(),
        }
    }

    /// Borrow the original coefficients for point, frame and orientation transport.
    pub(crate) fn matrix(&self) -> &Matrix4 {
        self.matrix
    }

    /// Return the positive common length of three mutually orthogonal columns.
    /// A zero first column is singular. Unequal lengths or a nonorthogonal
    /// pair exclude a similarity. Strict comparison and square-root errors propagate.
    pub(crate) fn scale(&self) -> GeometryResult<&Real> {
        self.scale
            .get_or_init(|| {
                let m = &self.matrix.0;
                let columns = std::array::from_fn::<_, 3, _>(|i| {
                    Vector3::new([m[0][i].clone(), m[1][i].clone(), m[2][i].clone()])
                });
                let squared = columns[0].norm_squared();
                require_positive(&squared, GeometryError::SingularTransform)?;
                for actual in [
                    columns[1].norm_squared() - &squared,
                    columns[2].norm_squared() - &squared,
                    columns[0].dot(&columns[1]),
                    columns[0].dot(&columns[2]),
                    columns[1].dot(&columns[2]),
                ] {
                    if decided_order(compare_reals(
                        &actual,
                        &Real::zero(),
                        crate::STRICT_PREDICATES,
                    ))? != Ordering::Equal
                    {
                        return Err(GeometryError::UnsupportedTransform);
                    }
                }
                squared.sqrt().map_err(GeometryError::Numeric)
            })
            .as_ref()
            .map_err(Clone::clone)
    }

    /// Scale a radius or signed chart distance by the certified positive factor.
    pub(crate) fn length(&self, value: &Real) -> GeometryResult<Real> {
        let scale = self.scale()?;
        Ok(if scale == &Real::one() {
            value.clone()
        } else {
            value * scale
        })
    }

    /// Apply the linear map and remove its common scale, preserving the
    /// length of the supplied direction. Callers supply unit frame axes.
    pub(crate) fn unit_direction(&self, direction: &Vector3) -> GeometryResult<Vector3> {
        self.normalize(self.matrix.transform_direction3(direction))
    }

    /// Divide an already transformed direction by the similarity scale,
    /// reusing its coordinates when the scale equals one.
    fn normalize(&self, direction: Vector3) -> GeometryResult<Vector3> {
        let scale = self.scale()?;
        if scale == &Real::one() {
            return Ok(direction);
        }
        Ok(Vector3::new([
            (&direction.0[0] / scale).map_err(GeometryError::Numeric)?,
            (&direction.0[1] / scale).map_err(GeometryError::Numeric)?,
            (&direction.0[2] / scale).map_err(GeometryError::Numeric)?,
        ]))
    }

    /// Transport unit arc axes by a certified similarity or an independent
    /// isometry on their plane. A projection may collapse the unused normal.
    /// If the plane is not isometric, retain an undecided scale comparison.
    /// Terminal arithmetic and resource failures propagate immediately.
    pub(crate) fn arc_frame(
        &self,
        x: &Vector3,
        y: &Vector3,
    ) -> GeometryResult<(Vector3, Vector3, Real)> {
        let x = self.matrix.transform_direction3(x);
        let y = self.matrix.transform_direction3(y);
        let rejection = match self.scale() {
            Ok(scale) => return Ok((self.normalize(x)?, self.normalize(y)?, scale.clone())),
            // A failed plane check proves lack of support only when global
            // similarity has already been excluded.
            Err(GeometryError::UnsupportedTransform | GeometryError::SingularTransform) => {
                GeometryError::UnsupportedTransform
            }
            Err(error) if error.allows_alternative_proof() => error,
            Err(error) => return Err(error),
        };
        let checks = [
            x.norm_squared() - Real::one(),
            y.norm_squared() - Real::one(),
            x.dot(&y),
        ];
        for value in checks {
            if value.zero_status() != hyperreal::ZeroKnowledge::Zero
                && decided_order(compare_reals(
                    &value,
                    &Real::zero(),
                    crate::STRICT_PREDICATES,
                ))? != Ordering::Equal
            {
                return Err(rejection);
            }
        }
        Ok((x, y, Real::one()))
    }
}

impl Pcurve {
    /// Restrict a planar similarity to a straight support so that each
    /// `(u, v)` maps to `(u, scale * v)`. The caller supplies a certified
    /// positive factor. Unit scale preserves any family. Otherwise the
    /// source must be a line, possibly trimmed. Preserve selected endpoints
    /// through Hypercurve and propagate construction or arithmetic errors.
    pub(crate) fn scaled_axial(&self, scale: &Real) -> GeometryResult<Self> {
        if scale == &Real::one() {
            return Ok(self.clone());
        }
        let source = self
            .curve
            .source_restriction()
            .map_or(&self.curve, |(source, _, _)| source);
        let Some(CurveGeometry2::Line(line)) = source.geometry() else {
            return Err(GeometryError::UnsupportedTransform);
        };
        let dx = line.end().x() - line.start().x();
        let dy = line.end().y() - line.start().y();
        // Equal iso coordinates can arrive as different exact expressions
        // after replay. Compact before squaring or dividing those differences;
        // a proven zero then stays zero in the transported line's chart map.
        let dx = dx.compact_pi_laurent().unwrap_or(dx);
        let dy = dy.compact_pi_laurent().unwrap_or(dy);
        let norm = &dx * &dx + &dy * &dy;
        let a = ((&dx * &dx + scale * &dy * &dy) / &norm).map_err(GeometryError::Numeric)?;
        let b = ((Real::one() - scale) * &dx * &dy / &norm).map_err(GeometryError::Numeric)?;
        let xoff = line.start().x() - &a * line.start().x() - &b * line.start().y();
        let yoff = scale * line.start().y() + &b * line.start().x() - &a * line.start().y();
        let map =
            hypercurve::Similarity2::try_from_real_affine(a.clone(), b.clone(), -b, a, xoff, yoff)?;
        Ok(Self::new(self.curve.transform_similarity(&map)?))
    }
}

impl Surface {
    /// Return the constant `s` in the chart reversal `u ↦ s − u`.
    /// The reflection axis is `u = s/2`. A rational Bézier patch uses
    /// `s = 1`, a NURBS patch sums its end knots and an extrusion follows
    /// its profile. The other charts negate `u`.
    /// Borrow native data so nested profiles are not cloned for every edge use.
    pub(crate) fn reflection_sum(&self) -> Real {
        match &self.data.geometry {
            SurfaceGeometry::RationalBezier(_) => Real::one(),
            SurfaceGeometry::Nurbs(surface) => {
                &surface.u_knots[0] + &surface.u_knots[surface.u_knots.len() - 1]
            }
            SurfaceGeometry::Extrusion(surface) => surface.profile.reversal_pivot(),
            _ => Real::zero(),
        }
    }
}

#[cfg(test)]
/// Distinguish an unavailable global similarity from a stopped proof.
mod tests {
    use super::*;

    /// Inject a terminal scale error at the cache boundary. Even unit axes cannot erase it.
    #[test]
    fn arc_frame_propagates_cached_resource_failure() {
        let matrix = Matrix4::affine_translation([Real::zero(), Real::zero(), Real::zero()]);
        let metric = TransformMetric::new(&matrix);
        let exhausted = GeometryError::Numeric(hyperreal::Problem::Exhausted);
        metric.scale.set(Err(exhausted.clone())).unwrap();
        assert_eq!(
            metric.arc_frame(&Vector3::x(), &Vector3::y()).unwrap_err(),
            exhausted
        );
    }

    /// A projection can preserve a plane even when it annihilates the first column.
    #[test]
    fn arc_frame_accepts_only_preserved_axes_of_a_projection() {
        let projection = Matrix4::affine_nonuniform_scale([Real::zero(), Real::one(), Real::one()]);
        let metric = TransformMetric::new(&projection);
        assert_eq!(metric.scale(), Err(GeometryError::SingularTransform));
        let (x, y, scale) = metric.arc_frame(&Vector3::y(), &Vector3::z()).unwrap();
        assert_eq!((x, y, scale), (Vector3::y(), Vector3::z(), Real::one()));
        assert_eq!(
            metric.arc_frame(&Vector3::x(), &Vector3::y()).unwrap_err(),
            GeometryError::UnsupportedTransform
        );
    }
}
