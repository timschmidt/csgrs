//! Interior subdivision of a canonical edge across all of its directed uses.
//! Each half retains the same spatial carrier and a restricted parameter
//! interval. The pcurve halves follow wire traversal on each incident face.

use crate::topology::*;

impl ArenaModel {
    /// Splits one canonical edge and every incident edge use at an exact
    /// interior edge parameter.
    ///
    /// The source edge ID is retained for its first canonical half. A vertex,
    /// second edge, split pcurves, and continuation edge uses are appended.
    /// Every owning wire is updated in traversal order, then the entire
    /// snapshot is replayed through [`ArenaModelBuilder`] before publication.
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
            })?
            .clone();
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
            .expect("validated edge adjacency")
            .to_vec();

        // The clipper proved this preimage on the same canonical spatial
        // curve. Keep its affine expression for every incident pcurve, while
        // the edge domains keep their canonical root representative. Otherwise
        // equivalent atan/acos expressions can sever a shared UV contact.
        let affine_parameter = retained_contact
            .as_ref()
            .and_then(|(_, contact)| contact.affine_parameter())
            .cloned()
            .unwrap_or_else(|| parameter.clone());

        /// Prepared chart subdivisions for one incident use, before topology mutation.
        struct UseSplit {
            /// Original directed occurrence, reused for the first piece in wire order.
            use_id: EdgeUseId,
            /// Source pcurve slot, replaceable only for a singly used pcurve.
            original_pcurve: PcurveId,
            /// Pcurve restriction traversed before the split vertex.
            first_pcurve: Pcurve,
            /// Pcurve restriction traversed after the split vertex.
            second_pcurve: Pcurve,
            /// Canonical half traversed first by this occurrence.
            first_edge: EdgeId,
            /// Canonical half traversed second by this occurrence.
            second_edge: EdgeId,
            /// Orientation retained by both occurrences.
            direction: Direction,
            /// Chart map for the first traversal interval.
            first_correspondence: ParameterCorrespondence,
            /// Chart map for the continuation interval.
            second_correspondence: ParameterCorrespondence,
        }

        let mut splits = Vec::with_capacity(uses.len());
        for use_id in &uses {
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
                    if let Some((_, contact)) = retained_contact
                        .as_ref()
                        .filter(|(retained_use, _)| retained_use == use_id)
                    {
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
                        let fraction = ((parameter - start) / (end - start))
                            .map_err(GeometryError::Numeric)?;
                        let (first, second) = match crate::error::classified(
                            arc.split_at_retained_sweep_point(
                                &fraction,
                                contact
                                    .pcurve_point()
                                    .coordinates()
                                    .cloned()
                                    .ok_or(GeometryError::UnsupportedPcurveContour)?,
                            ),
                        )
                        .map_err(GeometryError::from)?
                        {
                            Classification::Decided(fragments) => fragments,
                            Classification::Uncertain(reason) => {
                                return Err(
                                    GeometryError::PlanarClassificationUnresolved(reason).into()
                                );
                            }
                        };
                        (
                            Pcurve::new(Curve2::from(first)),
                            Pcurve::new(Curve2::from(second)),
                        )
                    } else {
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
                        let fraction = ((parameter - start) / (end - start))
                            .map_err(GeometryError::Numeric)?;
                        let (first, second) =
                            match crate::error::classified(arc.split_at_sweep_fraction(&fraction))
                                .map_err(GeometryError::from)?
                            {
                                Classification::Decided(fragments) => fragments,
                                Classification::Uncertain(reason) => {
                                    return Err(GeometryError::PlanarClassificationUnresolved(
                                        reason,
                                    )
                                    .into());
                                }
                            };
                        (
                            Pcurve::new(Curve2::from(first)),
                            Pcurve::new(Curve2::from(second)),
                        )
                    }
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
                        .map(|value| Parameter::from_real(Real::new(value)))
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
            splits.push(UseSplit {
                use_id: *use_id,
                original_pcurve: edge_use.pcurve,
                first_pcurve,
                second_pcurve,
                first_edge,
                second_edge,
                direction: edge_use.direction,
                first_correspondence,
                second_correspondence,
            });
        }

        let mut staged = self.clone();
        let data = Arc::make_mut(&mut staged.data);
        data.vertices.push(Vertex { point: split_point });
        data.edges[edge_id.index()] = Edge {
            start: edge.start,
            end: vertex,
            curve: edge.curve,
            domain: first_domain,
            // The source endpoints were already validated and the new shared
            // endpoint is either evaluated from this curve or retained from
            // certified boundary-contact evidence.
            endpoint_certificate: true,
        };
        data.edges.push(Edge {
            start: vertex,
            end: edge.end,
            curve: edge.curve,
            domain: second_domain,
            endpoint_certificate: true,
        });

        let mut pcurve_use_counts = vec![0_usize; data.pcurves.len()];
        for edge_use in &data.edge_uses {
            pcurve_use_counts[edge_use.pcurve.index()] += 1;
        }
        let mut split_uses = Vec::with_capacity(splits.len());
        for split in splits {
            let first_pcurve_id = if pcurve_use_counts[split.original_pcurve.index()] == 1 {
                data.pcurves[split.original_pcurve.index()] = split.first_pcurve;
                split.original_pcurve
            } else {
                let id = PcurveId::from_index(data.pcurves.len())
                    .ok_or(BuildError::CapacityExceeded(EntityKind::Pcurve))?;
                data.pcurves.push(split.first_pcurve);
                id
            };
            let second_pcurve_id = PcurveId::from_index(data.pcurves.len())
                .ok_or(BuildError::CapacityExceeded(EntityKind::Pcurve))?;
            data.pcurves.push(split.second_pcurve);
            data.edge_uses[split.use_id.index()] = EdgeUse {
                edge: split.first_edge,
                direction: split.direction,
                pcurve: first_pcurve_id,
                parameter_correspondence: split.first_correspondence,
                image_certificate: true,
            };
            let continuation = EdgeUseId::from_index(data.edge_uses.len())
                .ok_or(BuildError::CapacityExceeded(EntityKind::EdgeUse))?;
            data.edge_uses.push(EdgeUse {
                edge: split.second_edge,
                direction: split.direction,
                pcurve: second_pcurve_id,
                parameter_correspondence: split.second_correspondence,
                image_certificate: true,
            });
            split_uses.push((split.use_id, continuation));
        }
        for wire in &mut data.wires {
            let mut expanded = Vec::with_capacity(wire.edge_uses.len() + split_uses.len());
            for edge_use in &wire.edge_uses {
                expanded.push(*edge_use);
                if let Some((_, continuation)) =
                    split_uses.iter().find(|(source, _)| source == edge_use)
                {
                    expanded.push(*continuation);
                }
            }
            if expanded.len() != wire.edge_uses.len() {
                // Exact subdivision partitions each old directed pcurve into
                // two consecutive restrictions with the same complete image.
                // Simplicity, orientation and nesting therefore remain proved
                // by the validated source wire, without scalar endpoint views.
                wire.simplicity_certificate = true;
            }
            wire.edge_uses = expanded;
        }
        reset_model_caches(data);
        let validated = staged
            .revalidated()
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

    /// Split both incident uses at the isolated root of t⁵ + t − 1, then
    /// validate the same point and deterministic archive after reload.
    #[test]
    fn selected_boundary_contact_splits_all_incident_uses_and_replays() {
        let (model, _) = crate::construction::cuboid(
            Point3::origin(),
            Point3::new(2.into(), 3.into(), 4.into()),
        )
        .unwrap();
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
        let parameter = Parameter::from_bezier(hypercurve::BezierParameter2::Algebraic(selected));
        assert!(parameter.try_real().is_none());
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
}
