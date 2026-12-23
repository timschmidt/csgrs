//! Recover complete spatial connectors and the corresponding wall trims.
//! Spatial and surface parameters need not agree, even on a single edge.

use super::super::chart::exact_intervals_tile;
use crate::reservation::{collect_geometry, geometry_entry, geometry_table, push_geometry};
use crate::topology::*;

/// Require one simple undirected path between disjoint cap vertex sets.
/// A third incidence is a branch. Remove vertices while walking from the
/// unique lower endpoint. An interior cap hit, a return to a removed
/// vertex or leftover components (including cycles) invalidate the path.
/// The incidence map is the only scratch storage and can fail to grow.
fn connected_cap_pair(
    edges: impl Iterator<Item = (VertexId, VertexId)>,
    lower_vertices: &HashSet<VertexId>,
    upper_vertices: &HashSet<VertexId>,
) -> Result<Option<(VertexId, VertexId)>, BuildError> {
    let mut adjacency = HashMap::<VertexId, [Option<VertexId>; 2]>::new();
    for (a, b) in edges {
        for (vertex, neighbor) in [(a, b), (b, a)] {
            let slots = geometry_entry(&mut adjacency, vertex)?.or_default();
            let Some(slot) = slots.iter_mut().find(|slot| slot.is_none()) else {
                return Ok(None);
            };
            *slot = Some(neighbor);
        }
    }
    let Some(lower) = adjacency
        .keys()
        .copied()
        .find(|v| lower_vertices.contains(v))
    else {
        return Ok(None);
    };
    let Some([Some(mut current), None]) = adjacency.remove(&lower) else {
        return Ok(None);
    };
    let mut previous = lower;
    loop {
        if lower_vertices.contains(&current) {
            return Ok(None);
        }
        let incident = adjacency.remove(&current);
        if upper_vertices.contains(&current) {
            return Ok(
                (incident == Some([Some(previous), None]) && adjacency.is_empty())
                    .then_some((lower, current)),
            );
        }
        let Some([Some(a), Some(b)]) = incident else {
            return Ok(None);
        };
        let next = if a == previous { b } else { a };
        previous = current;
        current = next;
    }
}

impl ArenaModelBuilder {
    /// Group Bézier edges by spatial source. A connector must tile a
    /// contiguous source interval and a contiguous wall interval, with one
    /// connected chain from lower to upper cap. Restrict the spatial curve
    /// before testing endpoints and orient it toward the upper cap. Keep
    /// the wall bounds in the separate surface chart. Discard incomplete
    /// chains and propagate unresolved comparisons or restrictions.
    pub(super) fn complete_tensor_path_chains(
        &self,
        faces: &[FaceId],
        shell_faces: &HashSet<FaceId>,
        lower_vertices: &HashSet<VertexId>,
        upper_vertices: &HashSet<VertexId>,
    ) -> Result<Vec<TensorPathChain>, BuildError> {
        let mut groups = HashMap::<Curve3Id, Vec<(EdgeId, Real, Real)>>::new();
        for edge_id in self.shell_edge_set(faces)? {
            let edge = self.edge_ref(edge_id)?;
            if self.curve_ref(edge.curve)?.kind() != Curve3Kind::RationalBezier {
                continue;
            }
            let Some((start, end)) = self.tensor_path_boundary_interval(edge_id, shell_faces)?
            else {
                continue;
            };
            push_geometry(
                geometry_entry(&mut groups, edge.curve)?.or_default(),
                (edge_id, start, end),
            )?;
        }

        let mut chains = Vec::new();
        for (curve_id, segments) in groups {
            let curve = self.curve_ref(curve_id)?;
            let edge_intervals = collect_geometry(segments.iter().map(|(edge, _, _)| {
                let domain = &self.edge_ref(*edge)?.domain;
                Ok::<_, BuildError>((domain.represented_start()?, domain.represented_end()?))
            }))?;
            // Edge parameters and the wall's v coordinate can select
            // different subintervals. Prove each tiling in its own chart.
            let curve = if exact_intervals_tile(
                &edge_intervals,
                curve.domain().represented_start()?,
                curve.domain().represented_end()?,
            )? {
                curve.clone()
            } else {
                let Some((start, end)) = self.tiled_interval_bounds(&edge_intervals)? else {
                    continue;
                };
                curve.subcurve(&start, &end)?
            };
            let parameter_intervals =
                geometry_table(segments.iter().map(|(_, start, end)| (start, end)))?;
            let Some((parameter_start, parameter_end)) =
                self.tiled_interval_bounds(&parameter_intervals)?
            else {
                continue;
            };

            // All references were checked while reading the spatial intervals.
            let endpoints = segments.iter().map(|(id, _, _)| {
                let edge = &self.edges[id.index()];
                (edge.start, edge.end)
            });
            let Some((lower, upper)) =
                connected_cap_pair(endpoints, lower_vertices, upper_vertices)?
            else {
                continue;
            };
            let lower_point = self.vertex_ref(lower)?.represented_point()?;
            let upper_point = self.vertex_ref(upper)?.represented_point()?;
            let curve_start = curve.evaluate_real(curve.domain().represented_start()?)?;
            let curve_end = curve.evaluate_real(curve.domain().represented_end()?)?;
            let curve = if points_equal(&curve_start, lower_point)?
                && points_equal(&curve_end, upper_point)?
            {
                curve
            } else if points_equal(&curve_start, upper_point)?
                && points_equal(&curve_end, lower_point)?
            {
                curve.reversed()?
            } else {
                continue;
            };
            push_geometry(
                &mut chains,
                TensorPathChain {
                    lower,
                    upper,
                    curve,
                    parameter_start,
                    parameter_end,
                },
            )?;
        }
        Ok(chains)
    }

    /// Collect the increasing v interval of a straight pcurve at u = 0
    /// or u = 1 on a tensor wall. Ignore unrelated uses. Require agreement
    /// among qualifying uses in this shell. Missing or inconsistent bounds
    /// give `None` and undecided equalities propagate.
    fn tensor_path_boundary_interval(
        &self,
        edge: EdgeId,
        shell_faces: &HashSet<FaceId>,
    ) -> Result<Option<(Real, Real)>, BuildError> {
        let mut interval = None;
        for edge_use in &self.edge_uses_by_edge[edge.index()] {
            let Some(wire) = self.edge_use_wire[edge_use.index()] else {
                continue;
            };
            let Some(face_id) = self.wire_face[wire.index()] else {
                continue;
            };
            if !shell_faces.contains(&face_id)
                || self.surface_ref(self.face_ref(face_id)?.surface)?.kind()
                    != SurfaceKind::RationalBezier
            {
                continue;
            }
            let edge_use = self.edge_use_ref(*edge_use)?;
            let Some(line) = self.pcurve_ref(edge_use.pcurve)?.line_segment() else {
                continue;
            };
            let on_path_boundary = real_values_equal(line.start().x(), line.end().x())?
                && (real_values_equal(line.start().x(), &Real::zero())?
                    || real_values_equal(line.start().x(), &Real::one())?);
            if !on_path_boundary {
                continue;
            }
            let order = decided_model_order(compare_reals(
                line.start().y(),
                line.end().y(),
                crate::STRICT_PREDICATES,
            ))?;
            if order == std::cmp::Ordering::Equal {
                continue;
            }
            let candidate = if order == std::cmp::Ordering::Less {
                (line.start().y().clone(), line.end().y().clone())
            } else {
                (line.end().y().clone(), line.start().y().clone())
            };
            if let Some((start, end)) = &interval {
                if !real_values_equal(start, &candidate.0)?
                    || !real_values_equal(end, &candidate.1)?
                {
                    return Ok(None);
                }
            } else {
                interval = Some(candidate);
            }
        }
        Ok(interval)
    }

    /// Bound a nonempty collection of increasing intervals and require a
    /// single unbroken chain. Check every start before the ends to keep
    /// the comparison order used for tensor wall trims.
    fn tiled_interval_bounds(
        &self,
        intervals: &[(&Real, &Real)],
    ) -> Result<Option<(Real, Real)>, BuildError> {
        let Some((&(first, last), rest)) = intervals.split_first() else {
            return Ok(None);
        };
        let start = rest
            .iter()
            .try_fold(first.clone(), |min, (a, _)| minimum_real(&min, a))?;
        let end = rest
            .iter()
            .try_fold(last.clone(), |max, (_, b)| maximum_real(&max, b))?;
        Ok(exact_intervals_tile(intervals, &start, &end)?.then_some((start, end)))
    }
}

#[cfg(test)]
mod tests {
    //! Exercise path incidence independently of geometric endpoint equality.
    use super::*;

    /// Subdivision and reversal preserve a path. A disjoint cycle can
    /// satisfy every local degree check and must still be rejected.
    #[test]
    fn sweep_storage_chain_incidence() {
        let [a, b, c, d, e, f] = [0, 1, 2, 3, 4, 5].map(|i| VertexId::from_index(i).unwrap());
        let run = |edges: &[(VertexId, VertexId)]| {
            connected_cap_pair(
                edges.iter().copied(),
                &HashSet::from([a]),
                &HashSet::from([c]),
            )
        };
        let path = [(c, b), (a, b)];
        assert_eq!(
            crate::reservation::with_refused_reservation::<(VertexId, [Option<VertexId>; 2]), _>(
                0,
                || run(&path)
            ),
            Err(BuildError::Geometry(GeometryError::Numeric(
                hyperreal::Problem::Exhausted
            )))
        );
        assert_eq!(run(&path).unwrap(), Some((a, c)));
        assert_eq!(
            run(&[(a, b), (b, c), (d, e), (e, f), (f, d)]).unwrap(),
            None
        );
        assert_eq!(run(&[(a, b), (b, c), (b, d)]).unwrap(), None);
        assert_eq!(run(&[(a, b), (b, c), (d, d)]).unwrap(), None);
        assert_eq!(run(&[(a, b), (b, c), (d, e), (e, d)]).unwrap(), None);
        assert_eq!(run(&[(a, b), (c, d)]).unwrap(), None);
    }
}
