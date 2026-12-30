//! Complete boundary incidence for retained surface traces.

use crate::reservation::{push_geometry, reserved_geometry_buffer};
use crate::topology::*;

/// Compare directed segments in a common chart lift. If planar
/// predicates cannot identify two forms of a latitude, use injectivity
/// of sine on the closed spherical chart. Once all four ordinates agree,
/// projecting both horizontal lines onto y = 0 preserves their overlap
/// parameters. A terminal refusal at either stage aborts the edit.
fn boundary_line_relation(
    surface: &Surface,
    trace: &LineSeg2,
    boundary: &LineSeg2,
) -> Result<LineLineIntersection, GeometryError> {
    let checked = |a: &LineSeg2, b: &LineSeg2| {
        let relation = a.intersect_line(b)?;
        if let LineLineIntersection::Uncertain { reason } = relation {
            let error = GeometryError::PlanarClassificationUnresolved(reason);
            if !error.allows_alternative_proof() {
                return Err(error);
            }
        }
        Ok(relation)
    };
    let relation = checked(trace, boundary)?;
    if surface.kind() != SurfaceKind::Sphere
        || !matches!(relation, LineLineIntersection::Uncertain { .. })
    {
        return Ok(relation);
    }
    let crate::SurfaceParameterDomain::Closed(domain) = surface.domain().v() else {
        return Ok(relation);
    };
    let height = boundary.start().y().clone().sin();
    for point in [trace.start(), trace.end(), boundary.end()] {
        if !domain.contains_real(point.y())?
            || crate::geometry::periodic_charts::exact_order(&point.y().clone().sin(), &height)?
                != std::cmp::Ordering::Equal
        {
            return Ok(relation);
        }
    }
    let project = |line: &LineSeg2| {
        LineSeg2::try_new(
            CurvePoint2::new(line.start().x().clone(), Real::zero()),
            CurvePoint2::new(line.end().x().clone(), Real::zero()),
        )
    };
    checked(&project(trace)?, &project(boundary)?)
}

impl ArenaModel {
    /// Find the trace copies meeting one validated spherical latitude.
    /// The wire runs monotonically through a single turn, including any
    /// subdivisions. Matching endpoint bounds prove the original lift
    /// suffices in either direction. Otherwise bound the translations
    /// exactly, independent of distance to the authored seam. A failed
    /// bound or allocation aborts the edit. Other wire forms use the
    /// ordinary chart test.
    fn rim_trace_offsets(
        &self,
        surface: &Surface,
        uses: &[EdgeUseId],
        trace: &LineSeg2,
    ) -> Result<Option<Vec<Real>>, GeometryError> {
        use crate::geometry::periodic_charts::{exact_order, periodic_offsets};
        let line = |id| {
            let usage = self.edge_use(id).expect("validated wire use");
            self.pcurve(usage.pcurve())
                .expect("validated pcurve")
                .line_segment()
        };
        let (Some(first), Some(last)) = (line(uses[0]), line(uses[uses.len() - 1])) else {
            return Ok(None);
        };
        let (start, end) = (first.start().x(), last.end().x());
        let (a, b) = (trace.start().x(), trace.end().x());
        if (a == start && b == end) || (a == end && b == start) {
            return Ok(None);
        }
        // A positive-length overlap with a latitude requires the
        // trace's first ordinate to match, even for a partial turn.
        // Avoid integer bounds and translated lines on distinct rims.
        // If angle equality is undecided, keep the sine proof available.
        let v = trace.start().y();
        let rim = first.start().y();
        if v != rim {
            if let (Some(a), Some(b)) = (v.immediate_sign(), rim.immediate_sign())
                && a != b
            {
                return Ok(None);
            }
            match exact_order(v, rim) {
                Ok(std::cmp::Ordering::Equal) => {}
                Ok(_) => return Ok(None),
                Err(error) if error.allows_alternative_proof() => {}
                Err(error) => return Err(error),
            }
        }
        // A spherical face can also carry a closed chart polygon.
        // Its end longitude equals its start, even when the first
        // edge alone happens to be horizontal.
        let (min, max) = match exact_order(start, end)? {
            std::cmp::Ordering::Equal => return Ok(None),
            std::cmp::Ordering::Greater => (end, start),
            std::cmp::Ordering::Less => (start, end),
        };
        periodic_offsets(surface.domain().u(), a, b, min, max).map(Some)
    }

    /// Prove complete parameter coverage on the outer or hole wires, then
    /// validate the spatial image against the actual face carrier. Line
    /// overlaps carry paired ranges. On a spherical rim, compare all
    /// positive-length whole-turn lifts of the trace into that wire's
    /// longitude interval. Translation preserves both local parameters.
    /// Supported circular and polynomial-branch overlaps retain their
    /// native span proofs. A gap, incomplete overlap
    /// evidence or inapplicable chart yields no proof. Failed strict
    /// comparisons and image validation errors propagate. Collect witnesses
    /// in wire order, then stably order them by increasing trace parameter.
    /// Both buffers grow with overlap count. A refused reservation stops the
    /// edit before it can try an ordinary cut.
    pub(in crate::topology) fn retained_surface_trace_on_boundary(
        &self,
        face_id: FaceId,
        intersection: &SurfaceIntersectionCurve,
        operand: SurfaceIntersectionOperand,
    ) -> Result<Option<ArenaBoundarySurfaceTrace>, TopologyEditError> {
        let face = self
            .face(face_id)
            .ok_or(TopologyEditError::InvalidReference {
                kind: EntityKind::Face,
                index: face_id.index(),
            })?;
        let Some(outer) = face.outer() else {
            return Ok(None);
        };
        if !intersection
            .pcurve(operand)
            .materializes_native_boundary_segment()
        {
            return Ok(None);
        }
        let materialized = intersection.pcurve(operand).materialize()?;
        let pcurve = Pcurve::new(materialized.curve().clone());
        let order =
            |a: &Real, b: &Real| decided_model_order(compare_reals(a, b, crate::STRICT_PREDICATES));
        let surface = self.surface(face.surface()).expect("validated surface");
        let mut overlaps = Vec::new();
        for wire in std::iter::once(outer).chain(face.inner().iter().copied()) {
            let uses = self.wire(wire).expect("validated face wire").edge_uses();
            let offsets = match (surface.kind(), pcurve.line_segment()) {
                (SurfaceKind::Sphere, Some(trace)) => {
                    self.rim_trace_offsets(surface, uses, trace)?
                }
                _ => None,
            };
            for &edge_use_id in uses {
                let edge_use = self.edge_use(edge_use_id).expect("validated wire use");
                let boundary = self.pcurve(edge_use.pcurve()).expect("validated pcurve");
                if let (Some(trace), Some(boundary)) =
                    (pcurve.line_segment(), boundary.line_segment())
                {
                    let mut compare = |trace: &LineSeg2| -> Result<bool, TopologyEditError> {
                        match boundary_line_relation(surface, trace, boundary)? {
                            LineLineIntersection::Overlap {
                                a_range, b_range, ..
                            } => {
                                push_geometry(
                                    &mut overlaps,
                                    ArenaBoundaryTraceOverlap {
                                        edge_use: edge_use_id,
                                        trace_range: a_range,
                                        boundary_range: b_range,
                                        native_overlap: None,
                                    },
                                )?;
                            }
                            LineLineIntersection::None | LineLineIntersection::Point { .. } => {}
                            // A missing overlap certificate is not evidence of
                            // coincidence. Leave it to the ordinary split validator.
                            LineLineIntersection::Uncertain { .. } => return Ok(false),
                        }
                        Ok(true)
                    };
                    if let Some(offsets) = &offsets {
                        for offset in offsets {
                            let translate =
                                |p: &CurvePoint2| CurvePoint2::new(p.x() + offset, p.y().clone());
                            let shifted =
                                LineSeg2::try_new(translate(trace.start()), translate(trace.end()))
                                    .map_err(GeometryError::from)?;
                            if !compare(&shifted)? {
                                return Ok(None);
                            }
                        }
                    } else if !compare(trace)? {
                        return Ok(None);
                    }
                } else if pcurve.circular_arc().is_some()
                    || pcurve.curve().polynomial_branch().is_some()
                {
                    // Boundary editing may retain a circular image as a
                    // rational Bezier or restriction. Native overlap witnesses
                    // establish its complete image without changing family.
                    let relation = pcurve
                        .curve()
                        .intersect_curve(boundary.curve())
                        .map_err(GeometryError::from)?;
                    if !relation.is_complete() {
                        return Ok(None);
                    }
                    for overlap in relation.overlaps() {
                        if !overlap.includes_start() || !overlap.includes_end() {
                            return Ok(None);
                        }
                        // A polynomial branch's overlap range is already in
                        // its own (abscissa) parameter.
                        let mut a = if pcurve.curve().polynomial_branch().is_some() {
                            let scalar = |parameter: &hypercurve::CurveParameter2| {
                                parameter
                                    .scalar()
                                    .cloned()
                                    .ok_or(GeometryError::UnrepresentableParameter)
                            };
                            hypercurve::ParamRange::new(
                                scalar(overlap.first_range().start())?,
                                scalar(overlap.first_range().end())?,
                            )
                        } else {
                            crate::geometry::native_span_parameter_range(
                                pcurve.curve(),
                                overlap.first_span_index(),
                                overlap.first_range(),
                            )?
                        };
                        let mut b = crate::geometry::native_span_parameter_range(
                            boundary.curve(),
                            overlap.second_span_index(),
                            overlap.second_range(),
                        )?;
                        if order(a.start(), a.end())? == std::cmp::Ordering::Greater {
                            a = hypercurve::ParamRange::new(a.end().clone(), a.start().clone());
                            b = hypercurve::ParamRange::new(b.end().clone(), b.start().clone());
                        }
                        push_geometry(
                            &mut overlaps,
                            ArenaBoundaryTraceOverlap {
                                edge_use: edge_use_id,
                                trace_range: a,
                                boundary_range: b,
                                native_overlap: Some(overlap.clone()),
                            },
                        )?;
                    }
                }
            }
        }
        let mut ordered = reserved_geometry_buffer::<ArenaBoundaryTraceOverlap>(overlaps.len())?;
        for overlap in overlaps {
            let mut index = ordered.len();
            while index > 0
                && order(
                    overlap.trace_range.start(),
                    ordered[index - 1].trace_range.start(),
                )? == std::cmp::Ordering::Less
            {
                index -= 1;
            }
            ordered.insert(index, overlap);
        }
        // Coverage runs over the trace's own parameter domain.
        let (mut covered, full) = match pcurve.curve().polynomial_branch() {
            Some(_) => {
                let domain = pcurve.curve().parameter_domain();
                match (domain.start().scalar(), domain.end().scalar()) {
                    (Some(start), Some(end)) => (start.clone(), end.clone()),
                    _ => return Ok(None),
                }
            }
            None => (Real::zero(), Real::one()),
        };
        for overlap in &ordered {
            if order(overlap.trace_range.start(), &covered)? == std::cmp::Ordering::Greater {
                return Ok(None);
            }
            if order(overlap.trace_range.end(), &covered)? == std::cmp::Ordering::Greater {
                covered = overlap.trace_range.end().clone();
            }
        }
        if order(&covered, &full)? != std::cmp::Ordering::Equal {
            return Ok(None);
        }

        // Parameter-space overlap alone does not certify the spatial trace.
        // Replay the existing complete image validator against this actual
        // face carrier, without trusting the intersection's cached proof flag.
        let curve = intersection.curve();
        let mut builder = ArenaModelBuilder::new();
        // Endpoint coordinates need not have independent scalar views. Keep
        // the selected point and its source relation for image validation.
        let start = builder.vertex(curve.point_at(curve.domain().start())?)?;
        let end = builder.vertex(curve.point_at(curve.domain().end())?)?;
        let curve_id = builder.curve(curve.clone())?;
        let edge = builder.edge(start, end, curve_id, curve.domain().clone())?;
        let pcurve = builder.pcurve(pcurve)?;
        let correspondence = match materialized.correspondence() {
            SurfacePcurveCorrespondence::Affine { scale, offset } => {
                ParameterCorrespondence::affine(scale.clone(), offset.clone())?
            }
            SurfacePcurveCorrespondence::AngularSweep { .. } => {
                ParameterCorrespondence::angular_sweep()
            }
        };
        let surface = builder.surface(surface.clone())?;
        builder.validate_edge_image(edge, Direction::Forward, pcurve, correspondence, surface)?;
        Ok(Some(ArenaBoundarySurfaceTrace {
            source: self.clone(),
            intersection: intersection.clone(),
            operand,
            overlaps: ordered,
        }))
    }
}

#[cfg(test)]
mod tests;
