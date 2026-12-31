//! Interior subdivision of a canonical edge across all of its directed uses.
//! Each half retains the same spatial carrier and a restricted parameter
//! interval. The pcurve halves follow wire traversal on each incident face.

use crate::reservation::{reserve_geometry_slot, reserved_geometry_buffer};
use crate::topology::*;

/// Copy a record family once with space for the known additions.
/// Reject count or layout overflow before allocation. A refused outer
/// buffer is exhaustion. Individual record clones can also allocate.
pub(super) fn copy_for_extension<T: Clone>(
    source: &[T],
    additional: usize,
) -> Result<Vec<T>, GeometryError> {
    let len = source
        .len()
        .checked_add(additional)
        .ok_or(GeometryError::Numeric(hyperreal::Problem::OutOfRange))?;
    let mut records = reserved_geometry_buffer(len)?;
    records.extend_from_slice(source);
    Ok(records)
}

impl ArenaModel {
    /// Splits one canonical edge and every incident edge use at an exact
    /// interior edge parameter.
    ///
    /// Both endpoints are excluded. The first canonical half keeps the edge
    /// ID. Each incident use keeps its ID on the first half in wire traversal
    /// order, which is the second canonical half for a reversed use. A shared
    /// pcurve stays intact. Only an unshared slot can hold the first trim.
    ///
    /// An invalid ID, failed strict comparison, unsupported chart split or
    /// refused staging buffer aborts the edit. [`ArenaModelBuilder`] validates
    /// the proposed arena before publication. A failed replay returns its
    /// validation report and leaves the original arena available for retry.
    pub fn split_edge(
        &self,
        edge_id: EdgeId,
        parameter: Parameter,
    ) -> Result<(Self, ArenaEdgeSplit), TopologyEditError> {
        crate::context::strict(|| self.split_edge_with_pcurve_parameter(edge_id, parameter, None))
    }

    /// Use a retained clip contact, when supplied, for the split vertex and
    /// its face-local parameter evidence. The attachment caller establishes
    /// that the contact belongs to this edge and use. Angular uses require a
    /// represented sweep fraction. Selected parameters may survive affine or
    /// coordinate transport without an independent Cartesian point.
    /// Borrow adjacency from the immutable source. Reserve the changed
    /// record families and expand only the incident wires. Discard staged
    /// records on a failed comparison, reservation or validation.
    pub(in crate::topology) fn split_edge_with_pcurve_parameter(
        &self,
        edge_id: EdgeId,
        parameter: Parameter,
        retained_contact: Option<(EdgeUseId, SurfaceIntersectionBoundaryContact)>,
    ) -> Result<(Self, ArenaEdgeSplit), TopologyEditError> {
        let edge = self
            .edge(edge_id)
            .ok_or(TopologyEditError::InvalidReference {
                kind: EntityKind::Edge,
                index: edge_id.index(),
            })?;
        if parameter.compare(edge.domain.start())? != std::cmp::Ordering::Greater
            || parameter.compare(edge.domain.end())? != std::cmp::Ordering::Less
        {
            return Err(GeometryError::InvalidParameterDomain.into());
        }
        let split_point = if let Some((_, contact)) = &retained_contact {
            contact.spatial_point().clone()
        } else {
            self.curve(edge.curve)
                .expect("validated edge curve ID")
                .point_at(&parameter)?
        };
        let vertex = VertexId::from_index(self.data.vertices.len())
            .ok_or(BuildError::CapacityExceeded(EntityKind::Vertex))?;
        let second = EdgeId::from_index(self.data.edges.len())
            .ok_or(BuildError::CapacityExceeded(EntityKind::Edge))?;
        let first_domain = ParameterRange::new(edge.domain.start().clone(), parameter.clone())?;
        let second_domain = ParameterRange::new(parameter.clone(), edge.domain.end().clone())?;
        let uses = self
            .uses_of_edge(edge_id)
            .expect("validated edge adjacency");

        // The clipper proved this preimage on the same canonical spatial
        // curve. Keep its affine expression for every incident pcurve, while
        // the edge domains keep their canonical root representative. Otherwise
        // equivalent atan/acos expressions can sever a shared UV contact.
        let affine_parameter = retained_contact
            .as_ref()
            .and_then(|(_, contact)| contact.affine_parameter())
            .cloned()
            .unwrap_or_else(|| parameter.clone());

        let mut pcurve_use_counts = reserved_geometry_buffer(self.data.pcurves.len())?;
        pcurve_use_counts.resize(self.data.pcurves.len(), 0_usize);
        for edge_use in &self.data.edge_uses {
            pcurve_use_counts[edge_use.pcurve.index()] += 1;
        }
        // A shared pcurve must keep its complete original record. Each
        // such occurrence therefore needs two new slots instead of one.
        let shared = uses
            .iter()
            .filter(|id| {
                let slot = self.data.edge_uses[id.index()].pcurve;
                pcurve_use_counts[slot.index()] > 1
            })
            .count();
        let additional = uses
            .len()
            .checked_add(shared)
            .ok_or(GeometryError::Numeric(hyperreal::Problem::OutOfRange))?;
        let mut pcurves = copy_for_extension(&self.data.pcurves, additional)?;
        let mut edge_uses = copy_for_extension(&self.data.edge_uses, uses.len())?;
        let mut split_uses = reserved_geometry_buffer(uses.len())?;
        for use_id in uses {
            let edge_use = self
                .edge_use(*use_id)
                .expect("validated edge-use adjacency");
            let pcurve = self
                .pcurve(edge_use.pcurve)
                .expect("validated edge-use pcurve ID");
            let (first_pcurve, second_pcurve) = match &edge_use.parameter_correspondence {
                ParameterCorrespondence::AngularSweep => {
                    let parameter = parameter
                        .try_real()
                        .ok_or(GeometryError::UnrepresentableParameter)?;
                    let arc = pcurve
                        .circular_arc()
                        .ok_or(GeometryError::UnsupportedPcurveContour)?;
                    let (start, end) = match edge_use.direction {
                        Direction::Forward => (
                            edge.domain.represented_start()?,
                            edge.domain.represented_end()?,
                        ),
                        Direction::Reversed => (
                            edge.domain.represented_end()?,
                            edge.domain.represented_start()?,
                        ),
                    };
                    let fraction =
                        ((parameter - start) / (end - start)).map_err(GeometryError::Numeric)?;
                    let fragments = if let Some((_, contact)) = retained_contact
                        .as_ref()
                        .filter(|(retained_use, _)| retained_use == use_id)
                    {
                        arc.split_at_retained_sweep_point(
                            &fraction,
                            contact
                                .pcurve_point()
                                .coordinates()
                                .cloned()
                                .ok_or(GeometryError::UnsupportedPcurveContour)?,
                        )
                    } else {
                        arc.split_at_sweep_fraction(&fraction)
                    };
                    let (first, second) = resolve_planar_classification(
                        crate::error::classified(fragments).map_err(GeometryError::from)?,
                    )?;
                    (
                        Pcurve::new(Curve2::try_from(first).map_err(crate::GeometryError::from)?),
                        Pcurve::new(Curve2::try_from(second).map_err(crate::GeometryError::from)?),
                    )
                }
                ParameterCorrespondence::Affine { .. }
                | ParameterCorrespondence::Coordinate { .. } => {
                    let pcurve_parameter = edge_use.parameter_correspondence.pcurve_parameter(
                        pcurve,
                        &edge.domain,
                        edge_use.direction,
                        &affine_parameter,
                    )?;
                    // A midpoint of an irrational edge domain can still have
                    // an exact rational pcurve parameter. Retain that scalar
                    // proof before interpolation grows a redundant quotient
                    // into each UV coordinate and obstructs archive replay.
                    let pcurve_parameter = pcurve_parameter
                        .try_real()
                        .and_then(Real::exact_rational_normal_form)
                        .map(|value| Parameter::from(Real::new(value)))
                        .unwrap_or(pcurve_parameter);
                    pcurve.split_at(&pcurve_parameter)?
                }
            };
            let (first_edge, first_half_domain, second_edge, second_half_domain) =
                match edge_use.direction {
                    Direction::Forward => (edge_id, &first_domain, second, &second_domain),
                    Direction::Reversed => (second, &second_domain, edge_id, &first_domain),
                };
            let first_correspondence = split_parameter_correspondence(
                &edge_use.parameter_correspondence,
                &first_pcurve,
                first_half_domain,
                edge_use.direction,
            )?;
            let second_correspondence = split_parameter_correspondence(
                &edge_use.parameter_correspondence,
                &second_pcurve,
                second_half_domain,
                edge_use.direction,
            )?;
            let first_pcurve_id = if pcurve_use_counts[edge_use.pcurve.index()] == 1 {
                pcurves[edge_use.pcurve.index()] = first_pcurve;
                edge_use.pcurve
            } else {
                let id = PcurveId::from_index(pcurves.len())
                    .ok_or(BuildError::CapacityExceeded(EntityKind::Pcurve))?;
                pcurves.push(first_pcurve);
                id
            };
            let second_pcurve_id = PcurveId::from_index(pcurves.len())
                .ok_or(BuildError::CapacityExceeded(EntityKind::Pcurve))?;
            pcurves.push(second_pcurve);
            edge_uses[use_id.index()] = EdgeUse {
                edge: first_edge,
                direction: edge_use.direction,
                pcurve: first_pcurve_id,
                parameter_correspondence: first_correspondence,
                image_certificate: true,
            };
            let continuation = EdgeUseId::from_index(edge_uses.len())
                .ok_or(BuildError::CapacityExceeded(EntityKind::EdgeUse))?;
            edge_uses.push(EdgeUse {
                edge: second_edge,
                direction: edge_use.direction,
                pcurve: second_pcurve_id,
                parameter_correspondence: second_correspondence,
                image_certificate: true,
            });
            split_uses.push((*use_id, continuation));
        }

        drop(pcurve_use_counts);
        let mut vertices = copy_for_extension(&self.data.vertices, 1)?;
        let mut edges = copy_for_extension(&self.data.edges, 1)?;
        vertices.push(Vertex { point: split_point });
        edges[edge_id.index()] = Edge {
            start: edge.start,
            end: vertex,
            curve: edge.curve,
            domain: first_domain,
            // The source endpoints were already validated and the new shared
            // endpoint is either evaluated from this curve or retained from
            // certified boundary-contact evidence.
            endpoint_certificate: true,
        };
        edges.push(Edge {
            start: vertex,
            end: edge.end,
            curve: edge.curve,
            domain: second_domain,
            endpoint_certificate: true,
        });

        // The source owns one wire per use. Several occurrences on
        // the same wire update the same staged cycle. Inserting directly
        // after each source use preserves traversal even in reverse.
        let mut replacements: Vec<(WireId, Wire)> = reserved_geometry_buffer(uses.len())?;
        for &(source, continuation) in &split_uses {
            let owner = self.wire_of_edge_use(source).expect("validated use owner");
            let wire = if let Some((_, wire)) = replacements.iter_mut().find(|(id, _)| *id == owner)
            {
                wire
            } else {
                let original = self.wire(owner).expect("validated wire");
                replacements.push((
                    owner,
                    Wire {
                        edge_uses: copy_for_extension(original.edge_uses(), 1)?,
                        // Exact restrictions preserve wire simplicity,
                        // orientation and nesting, including selected endpoints.
                        simplicity_certificate: true,
                    },
                ));
                &mut replacements.last_mut().expect("just inserted").1
            };
            let position = wire
                .edge_uses
                .iter()
                .position(|id| *id == source)
                .expect("validated occurrence");
            reserve_geometry_slot(&mut wire.edge_uses)?;
            wire.edge_uses.insert(position + 1, continuation);
        }
        let validated = self
            .replay_subdivision(transfer::Subdivision {
                vertices: &vertices,
                pcurves: &pcurves,
                edges: &edges,
                edge_uses: &edge_uses,
                replacements: &replacements,
                ..self.subdivision()
            })
            .map_err(TopologyEditError::Validation)?;
        Ok((
            validated,
            ArenaEdgeSplit {
                vertex,
                first: edge_id,
                second,
                edge_uses: split_uses,
            },
        ))
    }
}

#[cfg(test)]
mod retained_contact_tests {
    //! Subdivision with a selected boundary point lacking Cartesian coordinates.

    use super::*;

    /// Select the unique interior zero of t⁵ + t − 1 without a stored scalar.
    fn selected_cut() -> Parameter {
        let selected = hypercurve::BezierAlgebraicParameter2::try_isolate(
            hypercurve::BezierParameterPolynomial::try_new_power_basis(vec![
                (-1).into(),
                1.into(),
                0.into(),
                0.into(),
                0.into(),
                1.into(),
            ])
            .unwrap(),
            hypercurve::BezierParameterInterval::try_new(0.into(), 1.into()).unwrap(),
        )
        .unwrap();
        let parameter = Parameter::from(hypercurve::BezierParameter2::Algebraic(selected));
        assert!(parameter.try_real().is_none());
        parameter
    }

    /// A quintic cut through two quarter walls preserves their area
    /// and shell certificate. Refuse the contour, reassembly and rectangle
    /// buffers independently before retrying the original queries.
    #[test]
    fn selected_cone_ruling_reassembly_retry() {
        use crate::reservation::{with_refused_layout, with_refused_reservation};
        let (source, _) = crate::construction::cone_frustum(5.into(), 2.into(), 6.into()).unwrap();
        let edge = source
            .edges()
            .find(|(_, e)| source.curve(e.curve).unwrap().kind() == Curve3Kind::Line)
            .unwrap()
            .0;
        let (split, _) = source.split_edge(edge, selected_cut()).unwrap();
        let mut walls = 0;
        for (id, face) in split.faces() {
            if split.wire(face.outer().unwrap()).unwrap().edge_uses.len() != 5 {
                continue;
            }
            walls += 1;
            let area = || split.face_area(id);
            let denied = Err(QueryError::Geometry(GeometryError::Numeric(
                hyperreal::Problem::Exhausted,
            )));
            for skip in 0..2 {
                assert_eq!(with_refused_reservation::<Segment2, _>(skip, area), denied);
                assert_eq!(with_refused_reservation::<Curve2, _>(skip, area), denied);
            }
            let target = (Real::from(21) * Real::from(5).sqrt().unwrap() * Real::pi()
                / Real::from(4))
            .unwrap();
            assert_eq!(
                decided_model_order(compare_reals(
                    &area().unwrap(),
                    &target,
                    crate::STRICT_PREDICATES
                ))
                .unwrap(),
                std::cmp::Ordering::Equal
            );
        }
        assert_eq!(walls, 2);
        let mut builder = ArenaModelBuilder::new();
        split.append_to_builder(&mut builder).unwrap();
        let certify = || builder.certified_cone_frustum_shell(ShellId(0));
        let denied = BuildError::Geometry(GeometryError::Numeric(hyperreal::Problem::Exhausted));
        assert_eq!(
            with_refused_layout::<LineSeg2, _>(Some(5), 0, certify).unwrap_err(),
            denied
        );
        for skip in 0..2 {
            assert_eq!(
                with_refused_layout::<Real, _>(Some(8), skip, certify).unwrap_err(),
                denied
            );
        }
        assert!(certify().unwrap().is_some());
    }

    /// Split both incident uses at the isolated root of t⁵ + t − 1, then
    /// validate the same point and deterministic archive after reload.
    #[test]
    fn selected_boundary_contact_splits_all_incident_uses_and_replays() {
        let (model, _) = crate::construction::cuboid(
            Point3::origin(),
            Point3::new(2.into(), 3.into(), 4.into()),
        )
        .unwrap();
        let parameter = selected_cut();
        let edge_id = EdgeId::from_index(0).unwrap();
        let edge = model.edge(edge_id).unwrap();
        let use_id = model.uses_of_edge(edge_id).unwrap()[0];
        let edge_use = model.edge_use(use_id).unwrap();
        let local = model.pcurve_parameter_at(use_id, &parameter).unwrap();
        let uv = model
            .pcurve(edge_use.pcurve())
            .unwrap()
            .point_at(&local)
            .unwrap();
        let curve = model.curve(edge.curve()).unwrap().clone();
        let expected = curve.point_at(&parameter).unwrap();
        assert!(expected.try_coordinates().is_none());
        let contact = SurfaceIntersectionBoundaryContact::new(
            curve,
            parameter.clone(),
            Some(parameter.clone()),
            uv,
            expected.clone(),
        );
        let (split, details) = model
            .split_edge_with_pcurve_parameter(edge_id, parameter.clone(), Some((use_id, contact)))
            .unwrap();
        assert!(
            split
                .vertex(details.vertex)
                .unwrap()
                .point()
                .coincides_with(&expected)
                .unwrap()
        );
        assert_eq!(details.edge_uses.len(), 2);
        assert_eq!(
            split
                .edge(edge_id)
                .unwrap()
                .domain()
                .end()
                .compare(&parameter)
                .unwrap(),
            std::cmp::Ordering::Equal
        );
        let text = split.to_json().unwrap();
        let replay =
            crate::persistence::ImportedModel::from_json(&text, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap();
        assert!(
            replay
                .vertex(details.vertex)
                .unwrap()
                .point()
                .coincides_with(&expected)
                .unwrap()
        );
        assert_eq!(replay.to_json().unwrap(), text);
    }
    /// A second split inside a selected restriction must preserve its
    /// original parameter law in both directions after cold admission.
    #[test]
    fn selected_edge_repeated_subdivision() {
        let cube =
            crate::builder::cuboid(Point3::origin(), Point3::new(2.into(), 3.into(), 4.into()))
                .unwrap();
        let root = selected_cut();
        let half = (Real::one() / Real::from(2)).unwrap();
        let smaller = root.affine_image(&half, &Real::zero()).unwrap();
        let larger = root.affine_image(&half, &half).unwrap();
        let edge = cube.model().edges().next().unwrap();
        let reload = |model: &crate::Model| {
            let text = model.to_json().unwrap();
            let result = crate::RawModel::from_json(&text, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
                .unwrap();
            assert_eq!(result.to_json().unwrap(), text);
            assert_eq!(
                result.solids().next().unwrap().volume().unwrap(),
                Real::from(24)
            );
            result
        };
        let first = edge.split(root.clone()).unwrap();
        let mut current = reload(first.model());
        for (index, value) in [
            (first.details().first().index(), smaller),
            (first.details().second().index(), larger),
        ] {
            let original = current.edges().nth(index).unwrap();
            for usage in original.uses() {
                let local = usage.pcurve_parameter_at(&value).unwrap();
                let restored = usage.edge_parameter_at(&local).unwrap();
                assert_eq!(restored.compare(&value).unwrap(), std::cmp::Ordering::Equal);
            }
            let change = original.split(value.clone()).unwrap();
            let point = edge.curve().geometry().point_at(&value).unwrap();
            assert!(
                change
                    .details()
                    .vertex()
                    .point()
                    .coincides_with(&point)
                    .unwrap()
            );
            assert_eq!(change.details().edge_uses().len(), 2);
            current = reload(change.model());
        }
    }
}

/// Refuse one split buffer through the public edge reference. Every
/// failure must preserve the source revision for the same exact retry.
#[cfg(test)]
#[test]
fn edge_split_storage_retry() {
    use crate::reservation::with_refused_reservation;
    let cube = crate::builder::cuboid(Point3::origin(), Point3::new(2.into(), 3.into(), 4.into()))
        .unwrap();
    let model = cube.model();
    let before = model.to_json().unwrap();
    let edge = model.edges().next().unwrap();
    let half = (Real::one() / Real::from(2)).unwrap();
    let split = || edge.split(half.clone().into());
    let exhausted = |result| {
        assert!(matches!(
            result,
            Err(TopologyEditError::Geometry(GeometryError::Numeric(
                hyperreal::Problem::Exhausted
            )))
        ));
        assert_eq!(model.to_json().unwrap(), before);
    };
    exhausted(with_refused_reservation::<Vertex, _>(0, split));
    exhausted(with_refused_reservation::<Edge, _>(0, split));
    exhausted(with_refused_reservation::<usize, _>(0, split));
    exhausted(with_refused_reservation::<Pcurve, _>(0, split));
    exhausted(with_refused_reservation::<EdgeUse, _>(0, split));
    exhausted(with_refused_reservation::<(EdgeUseId, EdgeUseId), _>(
        0, split,
    ));
    exhausted(with_refused_reservation::<(WireId, Wire), _>(0, split));
    for skip in 0..2 {
        exhausted(with_refused_reservation::<EdgeUseId, _>(skip, split));
    }
    let change = split().unwrap();
    let details = change.details();
    assert!(change.source_model().same_revision(model));
    assert_eq!(details.edge_uses().len(), 2);
    let expected = edge.curve().geometry().point_at(&half.into()).unwrap();
    assert!(details.vertex().point().coincides_with(&expected).unwrap());
    for (old, (first, second)) in edge.uses().zip(details.edge_uses()) {
        assert_eq!(old.index(), first.index());
        assert_eq!(first.direction(), old.direction());
        assert_eq!(second.direction(), old.direction());
        assert_eq!(first.wire(), second.wire());
        assert_eq!(first.pcurve().index(), old.pcurve().index());
        let halves = match old.direction() {
            Direction::Forward => [details.first(), details.second()],
            Direction::Reversed => [details.second(), details.first()],
        };
        assert_eq!([first.edge(), second.edge()], halves);
        let cycle = first.wire().edge_uses().collect::<Vec<_>>();
        assert!(cycle.windows(2).any(|pair| pair == [first, second]));
    }
    assert_eq!(model.to_json().unwrap(), before);
    let archive = change.model().to_json().unwrap();
    let cold = crate::RawModel::from_json(&archive, &crate::ArchiveLimits::default())
        .unwrap()
        .validate()
        .unwrap();
    assert_eq!(cold.to_json().unwrap(), archive);
    assert_eq!(
        cold.solids().next().unwrap().volume().unwrap(),
        Real::from(24)
    );
    let next = cold
        .edges()
        .next()
        .unwrap()
        .split((Real::one() / Real::from(4)).unwrap().into())
        .unwrap();
    assert_eq!(next.details().edge_uses().len(), 2);
    assert_eq!(
        next.model().solids().next().unwrap().volume().unwrap(),
        Real::from(24)
    );
}

/// Sharing an identical chart across two independent cubes must keep
/// the other cube's use and the original full pcurve intact.
#[cfg(test)]
#[test]
fn edge_split_shared_pcurve() {
    let (cube, _) =
        crate::construction::cuboid(Point3::origin(), Point3::new(2.into(), 3.into(), 4.into()))
            .unwrap();
    let mut builder = ArenaModelBuilder::new();
    cube.append_to_builder(&mut builder).unwrap();
    cube.append_to_builder(&mut builder).unwrap();
    let edge = cube.edges().next().unwrap().0;
    let usage = cube.uses_of_edge(edge).unwrap()[0];
    let shared = cube.edge_use(usage).unwrap().pcurve();
    let other = EdgeUseId::from_index(usage.index() + cube.counts().edge_uses).unwrap();
    builder.edge_uses[other.index()].pcurve = shared;
    let model = builder
        .finish()
        .unwrap()
        .to_raw()
        .unwrap()
        .validate()
        .unwrap();
    let half = Parameter::from((Real::one() / Real::from(2)).unwrap());
    let (result, split) = model.split_edge(edge, half).unwrap();
    assert_eq!(result.counts().pcurves, model.counts().pcurves + 3);
    assert_eq!(split.edge_uses[0].0, usage);
    assert_ne!(result.edge_use(usage).unwrap().pcurve(), shared);
    assert_eq!(result.edge_use(other).unwrap().pcurve(), shared);
    for (id, wire) in model.wires() {
        if !wire
            .edge_uses()
            .iter()
            .any(|&u| model.edge_use(u).unwrap().edge() == edge)
        {
            assert_eq!(wire.edge_uses(), result.wire(id).unwrap().edge_uses());
        }
    }
    let replay = result.to_raw().unwrap().validate().unwrap();
    assert_eq!(replay.to_json().unwrap(), result.to_json().unwrap());
    for (id, _) in replay.solids() {
        assert_eq!(replay.solid_volume(id).unwrap(), Real::from(24));
    }
}

/// An unattached edge has no wire or pcurve to subdivide. Its two
/// canonical pieces still retain the original spatial parameter.
#[cfg(test)]
#[test]
fn edge_split_free_curve() {
    let mut builder = ArenaModelBuilder::new();
    let a = Point3::origin();
    let b = Point3::new(2.into(), 0.into(), 0.into());
    let start = builder.vertex(a.clone().into()).unwrap();
    let end = builder.vertex(b.clone().into()).unwrap();
    let line = Curve3::line(a, b).unwrap();
    let domain = line.domain().clone();
    let curve = builder.curve(line).unwrap();
    let edge = builder.edge(start, end, curve, domain).unwrap();
    let model = builder.finish().unwrap();
    for t in [-1, 0, 1, 2] {
        assert!(matches!(
            model.split_edge(edge, Real::from(t).into()),
            Err(TopologyEditError::Geometry(
                GeometryError::InvalidParameterDomain
            ))
        ));
    }
    let (output, details) = model
        .split_edge(edge, (Real::one() / Real::from(2)).unwrap().into())
        .unwrap();
    assert!(details.edge_uses.is_empty());
    for piece in [details.first, details.second] {
        assert_eq!(output.edge(piece).unwrap().curve(), curve);
        assert!(output.uses_of_edge(piece).unwrap().is_empty());
    }
    assert_eq!(
        output
            .vertex(details.vertex)
            .unwrap()
            .point()
            .try_coordinates(),
        Some(&Point3::new(1.into(), 0.into(), 0.into()))
    );
    assert!(matches!(
        copy_for_extension(&[edge], usize::MAX),
        Err(GeometryError::Numeric(hyperreal::Problem::OutOfRange))
    ));
}

/// Count strict rational and certified ordering decisions during a warm
/// public split. The cylinder exercises the angular chart on its cap.
#[cfg(all(test, feature = "dispatch-trace"))]
#[test]
fn edge_split_dispatch() {
    use hypercurve::PredicatePolicy;
    use hyperreal::dispatch_trace;
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        hypercurve::evaluate_under(policy, || {
            for (body, t, rational, certified) in [
                (
                    crate::builder::cuboid(
                        Point3::origin(),
                        Point3::new(2.into(), 3.into(), 4.into()),
                    )
                    .unwrap(),
                    (Real::one() / Real::from(2)).unwrap(),
                    224,
                    0,
                ),
                (
                    crate::builder::cylinder(2.into(), 3.into()).unwrap(),
                    (Real::pi() / Real::from(4)).unwrap(),
                    151,
                    101,
                ),
                (
                    crate::builder::torus(3.into(), 1.into()).unwrap(),
                    (Real::pi() / Real::from(4)).unwrap(),
                    214,
                    483,
                ),
            ] {
                let edge = body.model().edges().next().unwrap();
                let run = || edge.split(t.clone().into()).unwrap();
                let _warm = run();
                dispatch_trace::reset();
                let split = dispatch_trace::with_recording(run);
                let trace = dispatch_trace::take_trace();
                assert_eq!(split.details().edge_uses().len(), 2);
                assert_eq!(
                    trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
                    rational
                );
                assert_eq!(
                    trace.path_count("hyperlimit", "compare_reals", "certified-real-ordering"),
                    certified
                );
            }
        })
        .certified()
        .unwrap();
    }
}
