//! Complete boundary admission for piecewise prismatic plane/cylinder shells.
//!
//! A representative section is used only after every lateral boundary image
//! proves constant topology throughout its open height band. Simple disjoint
//! oriented section loops prove unit winding; cap differences prove the exact
//! transitions. Event contacts supplement the vertex links
//! already checked by closed-shell admission.
use crate::topology::*;
use std::cmp::Ordering;

mod contacts;
pub(super) use contacts::only_contacts_at;
mod sections;
#[cfg(test)]
mod tests;

/// Coordinate frame inherited from the shell's first cylindrical support.
struct Frame {
    /// Reference for section coordinates and event heights.
    origin: Point3,
    /// First in-plane projection direction.
    u: Vector3,
    /// Second in-plane projection direction.
    v: Vector3,
    /// Cylinder axis defining increasing band height.
    axis: Vector3,
}

impl Frame {
    /// Signed axial coordinate relative to the reference origin.
    fn height(&self, point: &Point3) -> Real {
        (point - &self.origin).dot(&self.axis)
    }

    /// Project onto the frame's two transverse directions at any height.
    fn project(&self, point: &Point3) -> CurvePoint2 {
        let offset = point - &self.origin;
        CurvePoint2::new(offset.dot(&self.u), offset.dot(&self.v))
    }
}

/// Lateral face with rectilinear trim boundaries in its section-coordinate/height chart.
struct Side {
    /// Native support used to evaluate cylindrical section endpoints.
    surface: Surface,
    /// Planar chart origin and tangent along axis × oriented normal.
    /// Cylinders use their authored angular coordinate and store `None`.
    plane: Option<(Point3, Vector3)>,
    /// Frame height of the cylinder origin, or zero for a plane.
    height_offset: Real,
    /// Axial height change per unit cylinder parameter, or one for a plane.
    height_scale: Real,
    /// Reverse cylindrical section traversal when the face orientation and axis alignment require it.
    reversed: bool,
    /// Outer contour followed by holes in section-coordinate/height space.
    contours: Vec<Contour2>,
    /// Chart segments paired with their model edge IDs for matching section endpoints.
    boundaries: Vec<(EdgeId, LineSeg2)>,
}

/// One oriented planar section segment with its two incident axial model edges.
#[derive(Clone)]
struct SectionEdge {
    /// Directed section geometry in the transverse plane.
    segment: Segment2,
    /// Axial model edge intersected at the segment start.
    start: EdgeId,
    /// Axial model edge intersected at the segment end, possibly the same seam edge.
    end: EdgeId,
}

/// Projected horizontal face used to check the material change at an event height.
struct Cap {
    /// Signed frame height of the supporting plane.
    height: Real,
    /// Whether the oriented face normal points toward increasing height.
    upward: bool,
    /// Filled footprint of the face with its authored outer and hole roles.
    region: CurveRegion2,
}

/// Require a decided strict ordering, propagating the model comparison error.
fn order(a: &Real, b: &Real) -> Result<Ordering, BuildError> {
    Ok(decided_model_order(compare_reals(
        a,
        b,
        crate::STRICT_PREDICATES,
    ))?)
}

/// Test exact equality to zero under the shell's strict ordering contract.
fn zero(value: Real) -> Result<bool, BuildError> {
    Ok(order(&value, &Real::zero())? == Ordering::Equal)
}

/// Compare section coordinates, testing the second component only when the first agrees.
fn equal_point(a: &CurvePoint2, b: &CurvePoint2) -> Result<bool, BuildError> {
    Ok(real_values_equal(a.x(), b.x())? && real_values_equal(a.y(), b.y())?)
}

impl ArenaModelBuilder {
    /// Certify the positive-area bands and oriented cap transitions of a shell with
    /// a cylindrical reference frame, axis-parallel cylinders and axial or transverse
    /// planes. Return `None` when this specialization cannot prove the shell.
    /// Requires a closed shell with circular vertex links.
    /// Invalid contacts, geometry failures and undecided comparisons
    /// propagate as build errors.
    pub(in crate::topology) fn certified_axial_shell(
        &self,
        shell: ShellId,
    ) -> Result<Option<CertifiedAxialShell>, BuildError> {
        let faces = &self.shell_ref(shell)?.faces;
        let mut frame = None;
        for id in faces {
            let surface = self.surface_ref(self.face_ref(*id)?.surface)?;
            match surface.exact_data() {
                SurfaceExactData::Cylinder {
                    origin, x, y, axis, ..
                } => {
                    frame.get_or_insert(Frame {
                        origin,
                        u: x,
                        v: y,
                        axis,
                    });
                }
                SurfaceExactData::Plane { .. } => {}
                _ => return Ok(None),
            }
        }
        let Some(frame) = frame else { return Ok(None) };
        let mut heights = Vec::new();
        let mut sides = Vec::new();
        let mut caps = Vec::new();
        let mut edges = std::collections::BTreeSet::new();
        let mut vertices = std::collections::BTreeSet::new();
        for id in faces {
            let face = self.face_ref(*id)?;
            for wire in face.boundary_wires() {
                for edge_use in &self.wire_ref(*wire)?.edge_uses {
                    let edge_id = self.edge_use_ref(*edge_use)?.edge;
                    edges.insert(edge_id);
                    let edge = self.edge_ref(edge_id)?;
                    vertices.extend([edge.start, edge.end]);
                }
            }
            let surface = self.surface_ref(face.surface)?;
            match surface.exact_data() {
                SurfaceExactData::Plane { origin, u, v } => {
                    let normal = u.cross(&v);
                    if zero(normal.cross(&frame.axis).norm_squared())? {
                        let Some(region) = self.axial_cap_region(*id, &frame)? else {
                            return Ok(None);
                        };
                        let mut sign = normal.dot(&frame.axis);
                        if face.orientation == Orientation::Reversed {
                            sign = -sign;
                        }
                        caps.push(Cap {
                            height: frame.height(&origin),
                            upward: order(&sign, &Real::zero())? == Ordering::Greater,
                            region,
                        });
                    } else if zero(normal.dot(&frame.axis))? {
                        let Some(side) = self.axial_side(*id, &frame)? else {
                            return Ok(None);
                        };
                        sides.push(side);
                    } else {
                        return Ok(None);
                    }
                }
                SurfaceExactData::Cylinder { axis, .. } => {
                    if !zero(axis.cross(&frame.axis).norm_squared())? {
                        return Ok(None);
                    }
                    let Some(side) = self.axial_side(*id, &frame)? else {
                        return Ok(None);
                    };
                    sides.push(side);
                }
                _ => return Ok(None),
            }
        }
        for vertex in &vertices {
            insert_sorted_real(
                &mut heights,
                &frame.height(self.vertex_ref(*vertex)?.represented_point()?),
            )?;
        }
        if heights.len() < 2 || sides.is_empty() || caps.is_empty() {
            return Ok(None);
        }
        // Only these complete native edge images are admitted. Endpoint levels
        // alone would not exclude a bowed or helical boundary between events.
        for id in &edges {
            let edge = self.edge_ref(*id)?;
            let a = self.vertex_ref(edge.start)?.represented_point()?;
            let b = self.vertex_ref(edge.end)?.represented_point()?;
            match self.curve_ref(edge.curve)?.exact_data() {
                Curve3ExactData::Line(_) => {
                    if !real_values_equal(&frame.height(a), &frame.height(b))?
                        && !zero((b - a).cross(&frame.axis).norm_squared())?
                    {
                        return Ok(None);
                    }
                }
                Curve3ExactData::EllipseArc(circle) if circle.circle => {
                    if !zero(circle.x.dot(&frame.axis))? || !zero(circle.y.dot(&frame.axis))? {
                        return Ok(None);
                    }
                }
                _ => return Ok(None),
            }
        }
        self.axial_event_contacts(shell, &frame, &edges, &vertices)?;
        let mut bands = Vec::with_capacity(heights.len() - 1);
        for interval in heights.windows(2) {
            let middle =
                ((&interval[0] + &interval[1]) / Real::from(2)).map_err(GeometryError::Numeric)?;
            let mut section = Vec::new();
            for side in &sides {
                section.extend(side.section(&frame, &middle, shell)?);
            }
            let Some(region) = sections::section_region(section, shell)? else {
                return Ok(None);
            };
            let Some(area) = region.filled_area().map_err(GeometryError::from)? else {
                return Ok(None);
            };
            if order(&area, &Real::zero())? != Ordering::Greater {
                return Ok(None);
            }
            bands.push(CertifiedAxialBand { region, area });
        }
        let empty = CurveRegion2::empty();
        for (index, height) in heights.iter().enumerate() {
            let lower = index.checked_sub(1).map_or(&empty, |i| &bands[i].region);
            let upper = bands.get(index).map_or(&empty, |b| &b.region);
            for upward in [true, false] {
                let mut actual = CurveRegion2::empty();
                for cap in &caps {
                    if cap.upward != upward || !real_values_equal(&cap.height, height)? {
                        continue;
                    }
                    let outcomes = actual
                        .boolean_regions(&cap.region)
                        .map_err(GeometryError::from)?;
                    // Union alone would discard overlapping, duplicate caps.
                    if !outcomes.intersection().is_empty() {
                        return Err(BuildError::SelfIntersectingSolidShell(shell));
                    }
                    actual = outcomes.union().clone();
                }
                let (from, to) = if upward {
                    (lower, upper)
                } else {
                    (upper, lower)
                };
                let expected = from
                    .boolean_region(to, BooleanOp::Difference)
                    .map_err(GeometryError::from)?;
                if !actual
                    .boolean_region(&expected, BooleanOp::Xor)
                    .map_err(GeometryError::from)?
                    .is_empty()
                {
                    return Ok(None);
                }
            }
        }
        Ok(Some(CertifiedAxialShell {
            origin: frame.origin,
            u: frame.u,
            v: frame.v,
            axis: frame.axis,
            heights,
            bands,
        }))
    }

    /// Project the directed wires of a horizontal face and retain the first as
    /// its outer boundary. An absent outer wire or unsupported edge declines
    /// the cap, while contour and region construction errors propagate.
    fn axial_cap_region(
        &self,
        id: FaceId,
        frame: &Frame,
    ) -> Result<Option<CurveRegion2>, BuildError> {
        let mut contours = Vec::new();
        for wire in self.face_ref(id)?.boundary_wires() {
            let mut segments = Vec::new();
            for edge_use in &self.wire_ref(*wire)?.edge_uses {
                let Some(segment) = self.axial_projected_edge(*edge_use, frame)? else {
                    return Ok(None);
                };
                segments.push(segment);
            }
            contours.push(Contour2::try_new(segments).map_err(GeometryError::from)?);
        }
        if contours.is_empty() {
            return Ok(None);
        }
        // Face construction already proves the authored outer/hole roles.
        let outer = contours.remove(0);
        Ok(Some(
            CurveRegion2::try_from_native_contours(vec![outer], contours)
                .map_err(GeometryError::from)?,
        ))
    }

    /// Trim a native line or circular arc to the edge domain, project it into
    /// the transverse frame, and orient it for this wire use. Unsupported
    /// carriers or unavailable projections return `None`.
    fn axial_projected_edge(
        &self,
        edge_use: EdgeUseId,
        frame: &Frame,
    ) -> Result<Option<Segment2>, BuildError> {
        let usage = self.edge_use_ref(edge_use)?;
        let edge = self.edge_ref(usage.edge)?;
        let source = self.curve_ref(edge.curve)?;
        if !matches!(source.kind(), Curve3Kind::Line | Curve3Kind::CircleArc) {
            return Ok(None);
        }
        let curve = source.subcurve(
            edge.domain.represented_start()?,
            edge.domain.represented_end()?,
        )?;
        let Some(mut projected) = crate::geometry::project_curve_to_plane_frame(
            &curve,
            &frame.origin,
            &frame.u,
            &frame.v,
        )?
        else {
            return Ok(None);
        };
        if usage.direction == Direction::Reversed {
            projected = projected.reversed().map_err(GeometryError::from)?;
        }
        Ok(Some(Pcurve::new(projected).segment()?))
    }
}
