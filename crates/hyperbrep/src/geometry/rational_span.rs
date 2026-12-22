//! Rational spans shared by conic contacts and revolution queries.
//! Keep the native parameter interval beside each owned Bernstein row.

use super::*;
use crate::reservation::geometry_vec;

/// One positive-weight rational Bézier span and its map into the curve chart.
pub(super) struct Span {
    /// Weighted spatial numerator coordinates and denominator in Bernstein form.
    pub(super) controls: Vec<HomogeneousPoint3>,
    /// Parameter of the first control endpoint in the authored curve chart.
    pub(super) start: Real,
    /// Width of the authored interval corresponding to this unit span.
    pub(super) length: Real,
}

impl Span {
    /// Use the identity parameter map for a native line or rational Bézier.
    fn unit(controls: Vec<HomogeneousPoint3>) -> Self {
        Self {
            controls,
            start: Real::zero(),
            length: Real::one(),
        }
    }

    /// Lift a local contact using the exact affine map into the authored chart.
    pub(super) fn global(&self, local: Parameter) -> GeometryResult<Parameter> {
        local.affine_image(&self.length, &self.start)
    }
}

/// Native rational spans of a line, rational Bézier or NURBS curve, or `None`
/// for families without an exact rational span decomposition here.
/// Propagate storage or decomposition errors for supported families.
pub(super) fn spans(curve: &Curve3) -> GeometryResult<Option<Vec<Span>>> {
    Ok(Some(match &curve.data.geometry {
        CurveGeometry3::Line(line) => geometry_vec([Span::unit(geometry_vec([
            HomogeneousPoint3::from_affine(&line.start, &Real::one()),
            HomogeneousPoint3::from_affine(&line.end, &Real::one()),
        ])?)])?,
        CurveGeometry3::RationalBezier(bezier) => geometry_vec([Span::unit(tensor::copy_slice(
            bezier.homogeneous_controls()?,
        )?)])?,
        CurveGeometry3::Nurbs(nurbs) => {
            let segments = decompose_nurbs_into_bezier_segments(nurbs)?;
            let mut spans = reserved_geometry_buffer(segments.len())?;
            for (segment, domain) in segments {
                let CurveGeometry3::RationalBezier(bezier) = &segment.data.geometry else {
                    unreachable!("NURBS decomposition produces rational Bézier segments");
                };
                spans.push(Span {
                    controls: tensor::copy_slice(bezier.homogeneous_controls()?)?,
                    start: domain.start().clone(),
                    length: domain.end() - domain.start(),
                });
            }
            spans
        }
        CurveGeometry3::AffineImage(_)
        | CurveGeometry3::Rotation(_)
        | CurveGeometry3::Translation(_)
        | CurveGeometry3::TensorImage(_)
        | CurveGeometry3::PlanarImage(_)
        | CurveGeometry3::CircleArc(_)
        | CurveGeometry3::EllipseArc(_) => return Ok(None),
    }))
}
