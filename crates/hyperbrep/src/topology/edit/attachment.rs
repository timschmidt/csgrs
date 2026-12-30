//! Attach retained trace endpoints to a face boundary in the validated revision.
//! A vertex hit reuses topology. An edge-interior hit retains the canonical
//! parameter and can carry a face-local contact into edge subdivision.

use crate::topology::*;
use std::cmp::Ordering;

impl ArenaModel {
    /// Attach to the outer boundary. Return the source revision for a vertex
    /// hit, or the new shared vertex and edge split for an interior hit.
    pub(in crate::topology) fn attach_surface_curve_split_endpoint(
        &self,
        face_id: FaceId,
        endpoint: Endpoint,
        point: &GeometricPoint3,
        intersection: &SurfaceIntersectionCurve,
        operand: SurfaceIntersectionOperand,
    ) -> Result<(Self, VertexId, Option<ArenaEdgeSplit>), TopologyEditError> {
        let location = self.locate_surface_curve_split_endpoint(
            face_id,
            endpoint,
            point,
            intersection,
            operand,
        )?;
        self.attach_located_endpoint(location)
    }

    /// Reuse a verified vertex or subdivide the unique incident edge.
    /// Consume the original use and chart witness together when available.
    fn attach_located_endpoint(
        &self,
        location: FaceSplitEndpointLocation,
    ) -> Result<(Self, VertexId, Option<ArenaEdgeSplit>), TopologyEditError> {
        match location {
            FaceSplitEndpointLocation::Vertex(vertex) => Ok((self.clone(), vertex, None)),
            FaceSplitEndpointLocation::Edge {
                edge,
                parameter,
                pcurve_split,
            } => {
                let (staged, split) = self.split_edge_with_pcurve_parameter(
                    edge,
                    parameter,
                    pcurve_split.map(|witness| {
                        let [contact] = *witness;
                        contact
                    }),
                )?;
                Ok((staged, split.vertex, Some(split)))
            }
        }
    }

    /// Decide whether to dispatch this trace as closed. With contacts at both
    /// ends, compare the located vertex IDs or the parameters on one edge.
    /// Otherwise use exact spatial point coincidence.
    pub(in crate::topology) fn retained_surface_curve_endpoints_equal(
        &self,
        face_id: FaceId,
        intersection: &SurfaceIntersectionCurve,
        operand: SurfaceIntersectionOperand,
        start: &GeometricPoint3,
        end: &GeometricPoint3,
    ) -> Result<bool, TopologyEditError> {
        let start_contacts = intersection.start_boundary_contacts(operand);
        let end_contacts = intersection.end_boundary_contacts(operand);
        if !start_contacts.is_empty() && !end_contacts.is_empty() {
            let start_location = self.locate_surface_curve_split_endpoint(
                face_id,
                Endpoint::Start,
                start,
                intersection,
                operand,
            )?;
            let end_location = self.locate_surface_curve_split_endpoint(
                face_id,
                Endpoint::End,
                end,
                intersection,
                operand,
            )?;
            return Ok(match (start_location, end_location) {
                (
                    FaceSplitEndpointLocation::Vertex(start),
                    FaceSplitEndpointLocation::Vertex(end),
                ) => start == end,
                (
                    FaceSplitEndpointLocation::Edge {
                        edge: start_edge,
                        parameter: start_parameter,
                        ..
                    },
                    FaceSplitEndpointLocation::Edge {
                        edge: end_edge,
                        parameter: end_parameter,
                        ..
                    },
                ) if start_edge == end_edge => {
                    start_parameter.compare(&end_parameter)? == std::cmp::Ordering::Equal
                }
                _ => false,
            });
        }
        Ok(start.coincides_with(end)?)
    }

    /// Locate an outer-boundary attachment. Try a supplied contact first.
    /// Without one, try the spatial inverse for represented coordinates.
    /// The inverse can compare selected trim bounds directly. A missing
    /// contact match or an unrepresentable inverse can still have an exact
    /// pcurve preimage. Ambiguity and resource failures stop the search.
    pub(in crate::topology) fn locate_surface_curve_split_endpoint(
        &self,
        face_id: FaceId,
        endpoint: Endpoint,
        point: &GeometricPoint3,
        intersection: &SurfaceIntersectionCurve,
        operand: SurfaceIntersectionOperand,
    ) -> Result<FaceSplitEndpointLocation, TopologyEditError> {
        let face = self
            .face(face_id)
            .expect("surface-curve split prevalidates the face");
        let Some(outer) = face.outer() else {
            return Err(TopologyEditError::WholeSurfaceFace(face_id));
        };
        let contacts = match endpoint {
            Endpoint::Start => intersection.start_boundary_contacts(operand),
            Endpoint::End => intersection.end_boundary_contacts(operand),
        };
        if !contacts.is_empty() {
            match self.locate_retained_contact_endpoint(face_id, endpoint, &[outer], contacts) {
                Ok((_, location)) => return Ok(location),
                Err(TopologyEditError::FaceSplitEndpointNotOnOuterBoundary { .. }) => {}
                Err(error) => return Err(error),
            }
        } else if let Some(point) = point.try_coordinates() {
            match self.locate_face_split_endpoint(face_id, endpoint, point) {
                Err(TopologyEditError::Geometry(GeometryError::UnrepresentableParameter)) => {}
                result => return result,
            }
        }
        self.locate_surface_pcurve_endpoint(
            face_id,
            endpoint,
            &[outer],
            point,
            intersection,
            operand,
        )
        .map(|(_, location)| location)
    }

    /// Locates a retained contact on material or hole boundaries, preserving
    /// the owning wire and the original canonical curve parameter.
    /// Try contact records first. Without contacts, a represented point
    /// uses spatial lookup, including edges with selected trim bounds.
    /// A missing scalar view can require chart lookup. Reserve the wire
    /// list only for contact or chart lookup and propagate refusal.
    pub(in crate::topology) fn locate_surface_curve_boundary_endpoint(
        &self,
        face_id: FaceId,
        endpoint: Endpoint,
        point: &GeometricPoint3,
        intersection: &SurfaceIntersectionCurve,
        operand: SurfaceIntersectionOperand,
    ) -> Result<(WireId, FaceSplitEndpointLocation), TopologyEditError> {
        let face = self.face(face_id).expect("surface split prevalidates face");
        let contacts = match endpoint {
            Endpoint::Start => intersection.start_boundary_contacts(operand),
            Endpoint::End => intersection.end_boundary_contacts(operand),
        };
        if contacts.is_empty()
            && let Some(point) = point.try_coordinates()
        {
            match self.locate_face_boundary_split_endpoint(face_id, endpoint, point) {
                Err(TopologyEditError::Geometry(GeometryError::UnrepresentableParameter)) => {}
                result => return result,
            }
        }
        let mut wires = crate::reservation::reserved_geometry_buffer(
            face.inner().len() + usize::from(face.outer().is_some()),
        )?;
        wires.extend(face.boundary_wires().copied());
        if !contacts.is_empty() {
            match self.locate_retained_contact_endpoint(face_id, endpoint, &wires, contacts) {
                Ok(location) => return Ok(location),
                Err(TopologyEditError::FaceSplitEndpointNotOnOuterBoundary { .. }) => {}
                Err(error) => return Err(error),
            }
        }
        self.locate_surface_pcurve_endpoint(face_id, endpoint, &wires, point, intersection, operand)
    }

    /// Attach to any material or hole wire and retain its slot for bridge
    /// assembly. Only an edge-interior attachment creates a new revision.
    pub(in crate::topology) fn attach_surface_curve_boundary_endpoint(
        &self,
        face_id: FaceId,
        endpoint: Endpoint,
        point: &GeometricPoint3,
        intersection: &SurfaceIntersectionCurve,
        operand: SurfaceIntersectionOperand,
    ) -> Result<(Self, WireId, VertexId, Option<ArenaEdgeSplit>), TopologyEditError> {
        let (wire, location) = self.locate_surface_curve_boundary_endpoint(
            face_id,
            endpoint,
            point,
            intersection,
            operand,
        )?;
        let (model, vertex, split) = self.attach_located_endpoint(location)?;
        Ok((model, wire, vertex, split))
    }

    /// Recover missing boundary incidence in the original operand chart. The
    /// planar owner supplies every preimage; the validated edge correspondence
    /// transports each to the canonical spatial parameter. A failed or absent
    /// scalar view is never a proof that the point is outside the boundary.
    /// Stop before choosing an owner if the contact list cannot grow.
    fn locate_surface_pcurve_endpoint(
        &self,
        face_id: FaceId,
        endpoint: Endpoint,
        wires: &[WireId],
        point: &GeometricPoint3,
        intersection: &SurfaceIntersectionCurve,
        operand: SurfaceIntersectionOperand,
    ) -> Result<(WireId, FaceSplitEndpointLocation), TopologyEditError> {
        let parameter = match endpoint {
            Endpoint::Start => intersection.curve().domain().start(),
            Endpoint::End => intersection.curve().domain().end(),
        };
        let uv = intersection.pcurve(operand).point_at(parameter)?;
        let face = self.face(face_id).expect("surface split prevalidates face");
        let surface = self.surface(face.surface).expect("validated face surface");
        if !surface.point_at(&uv)?.coincides_with(point)? {
            return Err(TopologyEditError::SurfaceCurveEndpointImageMismatch {
                face: face_id,
                endpoint,
            });
        }
        let mut contacts = Vec::new();
        for wire in wires {
            for use_id in self
                .wire(*wire)
                .expect("validated boundary wire")
                .edge_uses()
            {
                let usage = self.edge_use(*use_id).expect("validated edge use");
                let edge = self.edge(usage.edge).expect("validated canonical edge");
                let pcurve = self.pcurve(usage.pcurve).expect("validated pcurve");
                for local in pcurve.parameters_at_point(&uv)? {
                    let parameter = usage.parameter_correspondence.edge_parameter(
                        pcurve,
                        &edge.domain,
                        usage.direction,
                        &local,
                    )?;
                    crate::reservation::push_geometry(
                        &mut contacts,
                        SurfaceIntersectionBoundaryContact::new(
                            self.curve(edge.curve)
                                .expect("validated edge curve")
                                .clone(),
                            parameter.clone(),
                            Some(parameter),
                            uv.clone(),
                            point.clone(),
                        ),
                    )?;
                }
            }
        }
        self.locate_retained_contact_endpoint(face_id, endpoint, wires, &contacts)
    }

    /// Match each contact against the original spatial carrier and current
    /// trim. Prefer a unique boundary vertex, then a unique wire, edge
    /// and interior parameter. Repeated evidence for one visit retains
    /// the first split witness. Keep only the first owner of each
    /// kind and whether a distinct owner was seen. Finish the comparisons
    /// even after ambiguity so an error still stops the edit. Reserve the
    /// witness only for a unique edge after excluding vertex hits.
    fn locate_retained_contact_endpoint(
        &self,
        face_id: FaceId,
        endpoint: Endpoint,
        wires: &[WireId],
        contacts: &[SurfaceIntersectionBoundaryContact],
    ) -> Result<(WireId, FaceSplitEndpointLocation), TopologyEditError> {
        let mut vertex = None;
        let mut interior: Option<(_, _, &SurfaceIntersectionBoundaryContact)> = None;
        let mut multiple_vertices = false;
        let mut multiple_visits = false;
        for &wire_id in wires {
            let wire = self.wire(wire_id).expect("validated face boundary wire");
            for use_id in wire.edge_uses() {
                let edge_use = self.edge_use(*use_id).expect("validated edge use");
                let edge = self.edge(edge_use.edge).expect("validated canonical edge");
                let curve = self.curve(edge.curve).expect("validated edge curve");
                for contact in contacts {
                    if !curve.shares_identity(contact.curve()) {
                        continue;
                    }
                    let start_order = contact.parameter().compare(edge.domain.start())?;
                    let hit = if start_order == Ordering::Equal {
                        edge.start
                    } else {
                        match contact.parameter().compare(edge.domain.end())? {
                            Ordering::Equal => edge.end,
                            Ordering::Less if start_order == Ordering::Greater => {
                                let owner = (wire_id, edge_use.edge);
                                if let Some((previous, _, first)) = interior {
                                    multiple_visits |= previous != owner
                                        || (!curve.has_unique_interior_visits()
                                            && first.parameter().compare(contact.parameter())?
                                                != Ordering::Equal);
                                } else {
                                    interior = Some((owner, *use_id, contact));
                                }
                                continue;
                            }
                            _ => continue,
                        }
                    };
                    let owner = (wire_id, hit);
                    multiple_vertices |= *vertex.get_or_insert(owner) != owner;
                }
            }
        }
        if multiple_vertices || (vertex.is_none() && multiple_visits) {
            return Err(TopologyEditError::FaceSplitEndpointAmbiguous {
                face: face_id,
                endpoint,
            });
        }
        if let Some((wire, vertex)) = vertex {
            return Ok((wire, FaceSplitEndpointLocation::Vertex(vertex)));
        }
        let Some(((wire, edge), usage, contact)) = interior else {
            return Err(TopologyEditError::FaceSplitEndpointNotOnOuterBoundary {
                face: face_id,
                endpoint,
            });
        };
        let Ok(witness) = crate::reservation::geometry_vec([(usage, contact.clone())])?
            .into_boxed_slice()
            .try_into()
        else {
            unreachable!("one split witness");
        };
        Ok((
            wire,
            FaceSplitEndpointLocation::Edge {
                edge,
                parameter: contact.parameter().clone(),
                pcurve_split: Some(witness),
            },
        ))
    }
}

/// Exercise owner selection in isolation. Synthetic lists combine distinct
/// boundary points to force each ambiguity and priority decision.
#[cfg(test)]
#[test]
fn retained_contact_owners() {
    let (model, _) =
        crate::construction::cuboid(Point3::origin(), Point3::new(2.into(), 2.into(), 2.into()))
            .unwrap();
    let (face, data) = model.faces().next().unwrap();
    let wire = data.outer().unwrap();
    let uses = model.wire(wire).unwrap().edge_uses();
    let edge = |usage| model.edge(model.edge_use(usage).unwrap().edge()).unwrap();
    let contact = |usage, parameter: Parameter| {
        let curve = model.curve(edge(usage).curve()).unwrap();
        let local = model.pcurve_parameter_at(usage, &parameter).unwrap();
        let uv = model
            .pcurve(model.edge_use(usage).unwrap().pcurve())
            .unwrap()
            .point_at(&local)
            .unwrap();
        let point = curve.point_at(&parameter).unwrap();
        SurfaceIntersectionBoundaryContact::new(curve.clone(), parameter, None, uv, point)
    };
    let half = Parameter::from((Real::one() / Real::from(2)).unwrap());
    let first = contact(uses[0], half.clone());
    let second = contact(uses[1], half.clone());
    let start = contact(uses[0], edge(uses[0]).domain().start().clone());
    let end = contact(uses[0], edge(uses[0]).domain().end().clone());
    let find = |contacts: &[_]| {
        model.locate_retained_contact_endpoint(face, Endpoint::Start, &[wire], contacts)
    };
    let duplicates = [first.clone(), first.clone()];
    #[cfg(feature = "dispatch-trace")]
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        use hyperreal::dispatch_trace;
        hypercurve::evaluate_under(policy, || {
            dispatch_trace::reset();
            dispatch_trace::with_recording(|| find(&duplicates)).unwrap();
            // Compare both visits with both trim limits, even after a match.
            assert_eq!(
                dispatch_trace::take_trace().path_count(
                    "hyperlimit",
                    "compare_reals",
                    "exact-rational"
                ),
                4
            );
        })
        .certified()
        .unwrap();
    }
    let Ok((
        owner,
        FaceSplitEndpointLocation::Edge {
            edge: id,
            parameter,
            pcurve_split: Some(hit),
        },
    )) = find(&duplicates)
    else {
        panic!("one interior owner")
    };
    assert_eq!(owner, wire);
    assert_eq!(id, model.edge_use(uses[0]).unwrap().edge());
    assert_eq!(parameter.compare(&half).unwrap(), Ordering::Equal);
    assert_eq!(hit[0].0, uses[0]);
    assert!(
        hit[0]
            .1
            .spatial_point()
            .coincides_with(first.spatial_point())
            .unwrap()
    );
    for pair in [[first.clone(), second.clone()], [start.clone(), end]] {
        assert!(
            matches!(find(&pair), Err(TopologyEditError::FaceSplitEndpointAmbiguous { face: id, endpoint: Endpoint::Start }) if id==face)
        );
    }
    let mixed = [first, second, start.clone(), start];
    assert!(
        matches!(find(&mixed), Ok((w, FaceSplitEndpointLocation::Vertex(v))) if w==wire && v==edge(uses[0]).start())
    );
    assert!(
        matches!(find(&[]), Err(TopologyEditError::FaceSplitEndpointNotOnOuterBoundary { face: id, endpoint: Endpoint::Start }) if id==face)
    );
}

/// Two different parameters of one validated edge reach the same
/// point. Their exact UV coordinates distinguish the split witnesses.
#[cfg(test)]
#[test]
fn retained_contact_retraced_edge() {
    let (model, face, edge, visits) = crate::boolean_kernel::seam_tests::retraced_patch();
    let wire = model.face(face).unwrap().outer().unwrap();
    let usage = model.wire(wire).unwrap().edge_uses()[0];
    assert_eq!(model.edge_use(usage).unwrap().edge(), edge);
    let curve = model.curve(model.edge(edge).unwrap().curve()).unwrap();
    let mut contacts = visits.map(|parameter| {
        let local = model.pcurve_parameter_at(usage, &parameter).unwrap();
        let uv = model
            .pcurve(model.edge_use(usage).unwrap().pcurve())
            .unwrap()
            .point_at(&local)
            .unwrap();
        SurfaceIntersectionBoundaryContact::new(
            curve.clone(),
            parameter,
            None,
            uv,
            Point3::origin().into(),
        )
    });
    let locate =
        |hits: &[_]| model.locate_retained_contact_endpoint(face, Endpoint::Start, &[wire], hits);
    for _ in 0..2 {
        let repeated = [contacts[0].clone(), contacts[0].clone()];
        let (_, FaceSplitEndpointLocation::Edge { parameter, .. }) = locate(&repeated).unwrap()
        else {
            panic!("one interior visit")
        };
        assert_eq!(
            parameter.compare(contacts[0].parameter()).unwrap(),
            Ordering::Equal
        );
        assert!(matches!(
            locate(&contacts),
            Err(TopologyEditError::FaceSplitEndpointAmbiguous { face: id, endpoint: Endpoint::Start }) if id == face
        ));
        contacts.reverse();
    }
}
