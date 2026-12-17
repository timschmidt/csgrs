//! Recover restrictions of one translation sweep for exact interval Booleans.

use super::*;

/// Reduce a derived section coordinate before replay or further
/// algebraic operations duplicate its expression. Keep the exact
/// source when the quadratic tower reduction does not apply.
pub(crate) fn compact_sweep_coordinate(value: &Real) -> Real {
    value
        .compact_quadratic_tower()
        .unwrap_or_else(|| value.clone())
}

/// One section in the fixed frame of a certified sweep, positioned
/// relative to a candidate corner path shared by both operands.
pub(crate) struct TranslationSection<'a> {
    /// Certified outer polygon in local coordinates.
    pub(crate) profile: &'a Contour2,
    /// Through-holes with the same displacement as the exterior.
    pub(crate) holes: &'a [Contour2],
    /// First constant spatial basis direction.
    pub(crate) u: Vector3,
    /// Second constant spatial basis direction.
    pub(crate) v: Vector3,
    /// Vector from the candidate path to the local frame origin.
    pub(crate) offset: Vector3,
    /// Candidate longitudinal trim in the original tensor chart.
    pub(crate) bounds: (Real, Real),
}

impl ArenaModel {
    /// Find a tensor wall with a candidate longitudinal source. A sweep
    /// certificate excludes separate voids. Its restricted connector
    /// curves can have unit domains even after both caps were cut.
    pub(crate) fn sweep_wall(&self, id: SolidId) -> Option<&Surface> {
        self.data.certified_curve_sweeps.get(id.index())?.as_ref()?;
        let shell = self.data.solids[id.index()].outer;
        self.data.shells[shell.index()].faces.iter().find_map(|id| {
            let surface = &self.data.surfaces[self.data.faces[id.index()].surface.index()];
            (surface.kind() == SurfaceKind::RationalBezier).then_some(surface)
        })
    }

    /// Use the longitudinal extent of linear wall trims only as a candidate.
    /// Prove constant axes and compare the entire certified trajectory with
    /// the corresponding source restriction up to one fixed translation.
    /// This also rejects a reversed parameterization or unrelated motion
    /// with the same end sections. Propagate failures of exact predicates.
    pub(crate) fn translation_section(
        &self,
        id: SolidId,
        source: &Curve3,
    ) -> Result<Option<TranslationSection<'_>>, BuildError> {
        let Some(sweep) = &self.data.certified_curve_sweeps[id.index()] else {
            return Ok(None);
        };
        // Vertex cycles determine the whole section only for polygons.
        if std::iter::once(&sweep.profile)
            .chain(&sweep.holes)
            .any(|ring| {
                ring.segments()
                    .iter()
                    .any(|edge| !matches!(edge, Segment2::Line(_)))
            })
        {
            return Ok(None);
        }
        let axis = |path: &Curve3| -> Result<Option<Vector3>, BuildError> {
            let Some(data) = path.rational_bezier_geometry() else {
                return Ok(None);
            };
            let control_points = data.control_points;
            for point in &control_points[1..] {
                if !points_equal(point, &control_points[0])? {
                    return Ok(None);
                }
            }
            Ok(Some(Vector3::from(control_points[0].clone())))
        };
        let (Some(u), Some(v)) = (axis(&sweep.u_path)?, axis(&sweep.v_path)?) else {
            return Ok(None);
        };
        let mut start = Real::one();
        let mut end = Real::zero();
        let shell = self.data.solids[id.index()].outer;
        for id in &self.data.shells[shell.index()].faces {
            let face = &self.data.faces[id.index()];
            if self.data.surfaces[face.surface.index()].kind() != SurfaceKind::RationalBezier {
                continue;
            }
            let Some(wire) = face.outer() else {
                return Ok(None);
            };
            for id in &self.data.wires[wire.index()].edge_uses {
                let pcurve = self.data.edge_uses[id.index()].pcurve;
                let Some(line) = self.data.pcurves[pcurve.index()].line_segment() else {
                    return Ok(None);
                };
                start = minimum_real(&start, line.start().y())?;
                end = maximum_real(&end, line.start().y())?;
            }
        }
        let restricted = source.subcurve(&start, &end)?;
        let (Some(actual), Some(expected)) = (
            sweep.path.rational_bezier_geometry(),
            restricted.rational_bezier_geometry(),
        ) else {
            return Ok(None);
        };
        let offset = &actual.control_points[0] - &expected.control_points[0];
        if !translated_rational_bezier_data_equal(
            actual.control_points,
            actual.weights,
            expected.control_points,
            expected.weights,
            &offset,
        )? {
            return Ok(None);
        }
        Ok(Some(TranslationSection {
            profile: &sweep.profile,
            holes: &sweep.holes,
            u,
            v,
            offset,
            bounds: (start, end),
        }))
    }
}
