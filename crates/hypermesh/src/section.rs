//! Oriented horizontal sections, retaining source edges and interpolation parameters.

use std::collections::HashMap;

use hyperlattice::{Point3, Real};

use crate::context::DecisionContext;
use crate::error::{reserve_more, reserved};
use crate::point_interner::PointInterner;
use crate::predicate::classify_real;
use crate::storage_hash::reserve_entries;
use crate::{
    Classification, HypermeshError, HypermeshResult, MeshContext, MeshOutcome, TriangleMesh,
};

/// Source of a horizontal-section endpoint in the input mesh.
#[derive(Clone, Debug)]
pub enum SectionPointSource {
    /// An original vertex classified on the section plane.
    Vertex(
        /// Index in the input mesh's position table.
        usize,
    ),
    /// A point interpolated on a source edge in increasing vertex-index order.
    Edge {
        /// Source edge endpoints.
        vertices: [usize; 2],
        /// Exact affine parameter from the first endpoint to the second.
        parameter: Real,
    },
}

/// Exact endpoint together with the construction that produced it.
#[derive(Clone, Debug)]
pub struct SectionPoint3 {
    /// Cartesian section position with the requested Z coordinate. A source
    /// vertex supplies its original X and Y. Its own Z can differ if the
    /// selected policy classified its signed height as approximately zero.
    pub position: Point3,
    /// Source vertex or edge parameter.
    pub source: SectionPointSource,
}

/// Which one-sided section includes an edge lying in the section plane.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SectionSide {
    /// A transverse face contributes to both one-sided sections.
    Both,
    /// The third vertex of a face with an on-plane edge is above the plane.
    Above,
    /// The third vertex of a face with an on-plane edge is below the plane.
    Below,
}

/// Directed face/plane intersection. Direction is `+Z cross face_normal`.
#[derive(Clone, Debug)]
pub struct SectionSegment3 {
    /// Directed endpoints, retaining source construction evidence.
    pub endpoints: [SectionPoint3; 2],
    /// Input triangle responsible for this segment.
    pub triangle: usize,
    /// One-sided incidence at an on-plane mesh edge.
    pub side: SectionSide,
}

/// Directed chain of indices into [`MeshSectionZ::segments`].
#[derive(Clone, Debug)]
pub struct SectionChain3 {
    /// Consecutive directed segments, including their multiplicities.
    pub segments: Vec<usize>,
    /// Whether the last endpoint equals the first under the selected policy.
    pub closed: bool,
}

/// Horizontal section of oriented indexed triangle geometry.
///
/// This is an intersection record, not a filled region or a manifoldness
/// certificate. A planar consumer applies its winding rule separately to
/// the closed contours from above and below, then takes their union. Keeping
/// the limits separate avoids counting an on-plane shared edge twice.
/// Coplanar triangles retain their orientation and source indices. Isolated
/// point contacts are omitted. Open sheets are accepted.
///
/// Source indices refer to the mesh passed to [`TriangleMesh::slice_z`].
/// Bounds on precision do not bound total work or retained bytes. This
/// routine has no internal work budget or cancellation mechanism.
#[derive(Clone, Debug)]
pub struct MeshSectionZ {
    /// Directed intersection segments and construction witnesses.
    pub segments: Vec<SectionSegment3>,
    /// Closed chains approached from larger Z values.
    pub above: Vec<SectionChain3>,
    /// Closed chains approached from smaller Z values.
    pub below: Vec<SectionChain3>,
    /// Remaining directed chains after removing segments used in either filled
    /// limit. A residual wire can itself be closed.
    pub wires: Vec<SectionChain3>,
    /// Triangles lying entirely in the plane, in input order.
    pub coplanar_triangles: Vec<usize>,
}

/// Source name within a single horizontal slice. Each edge has at most one
/// transverse crossing at the selected height.
#[derive(Clone, Copy, Debug, Eq, Hash, PartialEq)]
enum PointIdentity {
    /// Point classified on the plane at an original vertex.
    Vertex(
        /// Input position index.
        usize,
    ),
    /// Point interpolated between source vertices on opposite sides.
    Edge(
        /// Input position indices in increasing order.
        [usize; 2],
    ),
}

impl SectionPoint3 {
    /// Recover the source lookup key without re-evaluating an edge parameter.
    fn identity(&self) -> PointIdentity {
        match self.source {
            SectionPointSource::Vertex(index) => PointIdentity::Vertex(index),
            SectionPointSource::Edge { vertices, .. } => PointIdentity::Edge(vertices),
        }
    }
}

impl TriangleMesh {
    /// Intersects oriented triangle faces with `Z = z`, preserving direction,
    /// source-edge parameters, coplanar faces and aggregate predicate certainty.
    ///
    /// Closed chains are decomposed without reversing any directed segment;
    /// therefore duplicate and opposite traversals retain their signed winding.
    /// At an attached open branch, extract directed cycles before returning the
    /// remaining wires. On-plane edges belong to their one-sided limit. Invalid
    /// indices and unresolved predicates fail before publishing a section.
    /// When direct subtraction obscures the extent of a transverse edge, its
    /// opposite signed heights justify a plane-relative reciprocal. Scalar
    /// construction errors retain the source edge and underlying problem.
    /// Required segment, topology and source-index tables report refused growth.
    /// Scalar construction and cloning can allocate separately.
    pub fn slice_z(
        &self,
        context: &MeshContext,
        z: &Real,
    ) -> HypermeshResult<MeshOutcome<MeshSectionZ>> {
        let decisions = DecisionContext::new(context);
        let mut segments = Vec::new();
        let mut coplanar_triangles = Vec::new();
        let mut crossings = HashMap::<[usize; 2], SectionPoint3>::new();
        for (triangle_index, triangle) in self.triangles.iter().enumerate() {
            let indices = triangle.indices();
            let points = self.triangle_points(*triangle)?;
            let [a, b, c] = points.map(|p| classify_real(&decisions, &(&p.z - z)));
            let signs = [a?, b?, c?];
            if signs.iter().all(|side| *side == Classification::On) {
                reserve_more(&mut coplanar_triangles, 1, "coplanar section triangles")?;
                coplanar_triangles.push(triangle_index);
                continue;
            }
            let vertex = |index: usize| SectionPoint3 {
                position: Point3::new(points[index].x.clone(), points[index].y.clone(), z.clone()),
                source: SectionPointSource::Vertex(indices[index]),
            };
            let mut on_edge = None;
            for [a, b, c] in [[0, 1, 2], [1, 2, 0], [2, 0, 1]] {
                if signs[a] == Classification::On && signs[b] == Classification::On {
                    on_edge = Some(if signs[c] == Classification::Positive {
                        ([vertex(a), vertex(b)], SectionSide::Above)
                    } else {
                        ([vertex(b), vertex(a)], SectionSide::Below)
                    });
                    break;
                }
            }
            let (endpoints, side) = if let Some(edge) = on_edge {
                edge
            } else if signs.contains(&Classification::Positive)
                && signs.contains(&Classification::Negative)
            {
                let mut start = None;
                let mut end = None;
                for [a, b] in [[0, 1], [1, 2], [2, 0]] {
                    if signs[a] == Classification::On {
                        if signs[b] == Classification::Positive {
                            end = Some(vertex(a));
                        } else {
                            start = Some(vertex(a));
                        }
                    } else if matches!(
                        (signs[a], signs[b]),
                        (Classification::Positive, Classification::Negative)
                            | (Classification::Negative, Classification::Positive)
                    ) {
                        let mut edge = [indices[a], indices[b]];
                        edge.sort_unstable();
                        let point = if let Some(point) = crossings.get(&edge) {
                            point.clone()
                        } else {
                            let [first, second] = edge.map(|i| &self.positions[i]);
                            let parameter =
                                crossing_parameter(&decisions, edge, &first.z, &second.z, z)?;
                            let mut position = first.lerp(second, &parameter);
                            // Incidence is known by construction; retain that exact coordinate.
                            position.z = z.clone();
                            let point = SectionPoint3 {
                                position,
                                source: SectionPointSource::Edge {
                                    vertices: edge,
                                    parameter,
                                },
                            };
                            reserve_entries(&mut crossings, 1, "section edge crossings")?;
                            crossings.insert(edge, point.clone());
                            point
                        };
                        if signs[a] == Classification::Positive {
                            start = Some(point);
                        } else {
                            end = Some(point);
                        }
                    }
                }
                let (Some(start), Some(end)) = (start, end) else {
                    return Err(HypermeshError::SurfaceArrangementFailed {
                        reason: "transverse section is missing a directed endpoint",
                    });
                };
                ([start, end], SectionSide::Both)
            } else {
                // No positive-length intersection (disjoint or one vertex contact).
                continue;
            };
            reserve_more(&mut segments, 1, "section segments")?;
            segments.push(SectionSegment3 {
                endpoints,
                triangle: triangle_index,
                side,
            });
        }

        // Construction identity proves reuse, but distinct source indices do
        // not prove distinct coordinates (e.g. unindexed triangle soups).
        let mut interner = PointInterner::<()>::try_with_capacity(segments.len(), false, false)?;
        let mut identities = HashMap::new();
        let mut positions = Vec::new();
        let mut edges = reserved(segments.len(), "section endpoint indices")?;
        for segment in &segments {
            let [a, b] = segment.endpoints.each_ref().map(|point| {
                let identity = point.identity();
                if let Some(&index) = identities.get(&identity) {
                    return Ok(index);
                }
                let index =
                    interner.intern_cloned(&decisions, &mut positions, &point.position, None)?;
                reserve_entries(&mut identities, 1, "section point identities")?;
                identities.insert(identity, index);
                Ok::<_, HypermeshError>(index)
            });
            edges.push([a?, b?]);
        }
        let mut above = chains(&edges, positions.len(), |i| {
            segments[i].side != SectionSide::Below
        })?;
        above.retain(|chain| chain.closed);
        let mut below = chains(&edges, positions.len(), |i| {
            segments[i].side != SectionSide::Above
        })?;
        below.retain(|chain| chain.closed);
        let mut filled = reserved(segments.len(), "filled section segments")?;
        filled.resize(segments.len(), false);
        for chain in above.iter().chain(&below) {
            for &segment in &chain.segments {
                filled[segment] = true;
            }
        }
        let wires = chains(&edges, positions.len(), |i| !filled[i])?;
        Ok(decisions.finish(MeshSectionZ {
            segments,
            above,
            below,
            wires,
            coplanar_triangles,
        }))
    }
}

/// Return the affine parameter from the first vertex to the second. The caller
/// has classified their heights on opposite sides of the slicing plane.
/// Consume the direct reciprocal receipt only when using its value. An
/// unresolved sign or a zero refusal supplies no evidence for the alternative
/// construction. The independently classified displacements establish that
/// the plane-relative sum is nonzero and carry their own qualification.
fn crossing_parameter(
    decisions: &DecisionContext,
    vertices: [usize; 2],
    first: &Real,
    second: &Real,
    plane: &Real,
) -> HypermeshResult<Real> {
    let error = |source| HypermeshError::SectionEdgeScalar { vertices, source };
    match hyperlimit::reciprocal_real(&(second - first), decisions.policy()) {
        hyperlimit::PredicateOutcome::Unknown { .. }
        | hyperlimit::PredicateOutcome::Decided {
            value: Err(hyperreal::Problem::DivideByZero | hyperreal::Problem::UnknownZero),
            ..
        } => {}
        direct => {
            let reciprocal = decisions
                .decide(direct, "section edge reciprocal")?
                .map_err(error)?;
            return Ok((plane - first) * reciprocal);
        }
    }
    // Subtract the plane in the same operand order used for classification.
    let from_first = -(first - plane);
    let span = (second - plane) + &from_first;
    Ok(from_first * span.inverse_ref_assuming_nonzero().map_err(error)?)
}

/// Partition selected directed edges with distinct endpoints into simple
/// cycles and open trails. Consume outgoing edges in reverse input order,
/// preserving direction, multiplicity and original segment indices. A repeated
/// vertex closes the suffix of the current walk. At a dead end, return only
/// the exhausted suffix as a wire and resume at the nearest pending branch.
/// The remaining open edges contain no directed cycle. Branching can admit
/// several valid decompositions.
fn chains(
    edges: &[[usize; 2]],
    points: usize,
    selected: impl Fn(usize) -> bool,
) -> HypermeshResult<Vec<SectionChain3>> {
    let mut outgoing = reserved(points, "section outgoing lists")?;
    outgoing.resize_with(points, Vec::new);
    for (i, &[a, b]) in edges.iter().enumerate() {
        if a != b && selected(i) {
            reserve_more(&mut outgoing[a], 1, "section outgoing edges")?;
            outgoing[a].push(i);
        }
    }
    let mut chains = Vec::new();
    for start in 0..points {
        if outgoing[start].is_empty() {
            continue;
        }
        let mut vertices = reserved(1, "section walk vertices")?;
        vertices.push(start);
        let mut path = Vec::new();
        let mut visits = HashMap::new();
        reserve_entries(&mut visits, 1, "section walk visits")?;
        visits.insert(start, 0);
        let mut current = start;
        loop {
            while let Some(segment) = outgoing[current].pop() {
                let next = edges[segment][1];
                reserve_more(&mut path, 1, "section walk edges")?;
                path.push(segment);
                if let Some(&at) = visits.get(&next) {
                    reserve_more(&mut chains, 1, "section chains")?;
                    chains.push(SectionChain3 {
                        segments: take_suffix(&mut path, at)?,
                        closed: true,
                    });
                    for vertex in vertices.drain(at + 1..) {
                        visits.remove(&vertex);
                    }
                } else {
                    reserve_entries(&mut visits, 1, "section walk visits")?;
                    visits.insert(next, vertices.len());
                    reserve_more(&mut vertices, 1, "section walk vertices")?;
                    vertices.push(next);
                }
                current = next;
            }
            // At a dead end an earlier vertex may still close a cycle through
            // the prefix. Release only the suffix beyond that branch.
            let Some(at) = vertices.iter().rposition(|&v| !outgoing[v].is_empty()) else {
                if !path.is_empty() {
                    reserve_more(&mut chains, 1, "section chains")?;
                    chains.push(SectionChain3 {
                        segments: path,
                        closed: false,
                    });
                }
                break;
            };
            reserve_more(&mut chains, 1, "section chains")?;
            chains.push(SectionChain3 {
                segments: take_suffix(&mut path, at)?,
                closed: false,
            });
            for vertex in vertices.drain(at + 1..) {
                visits.remove(&vertex);
            }
            current = vertices[at];
        }
    }
    Ok(chains)
}

/// Detach an exhausted trail or closed cycle in traversal order. Reserve the
/// exact suffix length before shortening the active walk.
fn take_suffix(path: &mut Vec<usize>, at: usize) -> HypermeshResult<Vec<usize>> {
    let mut suffix = reserved(path.len() - at, "section chain segments")?;
    suffix.extend(path.drain(at..));
    Ok(suffix)
}

/// Directed section topology, source parameters and one-sided incidence regressions.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::{MeshCertainty, PredicatePolicy, Triangle};

    /// Refuse each allocation of a walk with a directed cycle, an attached
    /// wire and a disconnected edge. Retry with the same edge IDs until all
    /// allocations succeed and check the resulting directed partition.
    #[test]
    fn chain_storage_refusals_leave_input_retryable() {
        let edges = [[0, 1], [1, 2], [2, 0], [1, 3], [4, 5]];
        for skip in 0.. {
            let (result, refused) =
                crate::test_allocation::try_refuse(None, skip, || chains(&edges, 6, |_| true));
            if refused.is_some() {
                assert!(matches!(
                    result,
                    Err(HypermeshError::ReservationFailed { .. })
                ));
            } else {
                let chains = result.unwrap();
                assert_eq!(chains.len(), 3);
                assert_eq!(
                    (chains[0].closed, chains[0].segments.as_slice()),
                    (false, &[3][..])
                );
                assert_eq!(
                    (chains[1].closed, chains[1].segments.as_slice()),
                    (true, &[0, 1, 2][..])
                );
                assert_eq!(
                    (chains[2].closed, chains[2].segments.as_slice()),
                    (false, &[4][..])
                );
                assert!(skip > 0);
                break;
            }
        }
    }

    /// Enumerate every subgraph of the four-vertex complete digraph and
    /// every submultigraph selected from two copies of each three-vertex arc.
    /// Verify conservation, directed continuity and that the residual open
    /// edges have no cycle by computing their transitive closure.
    #[test]
    fn directed_chains_conserve_edges_and_extract_cycles_before_wires() {
        for (points, copies) in [(4, 1), (3, 2)] {
            let mut edges = Vec::new();
            for a in 0..points {
                for b in 0..points {
                    if a != b {
                        edges.extend(std::iter::repeat_n([a, b], copies));
                    }
                }
            }
            for mask in 0..(1 << edges.len()) {
                let selected = |i: usize| mask & (1usize << i) != 0;
                let mut seen = vec![false; edges.len()];
                let mut reaches = [[false; 4]; 4];
                for chain in chains(&edges, points, selected).unwrap() {
                    let start = edges[chain.segments[0]][0];
                    let mut current = start;
                    for i in chain.segments {
                        let [a, b] = edges[i];
                        assert_eq!(current, a);
                        assert!(selected(i) && !seen[i]);
                        seen[i] = true;
                        if !chain.closed {
                            reaches[a][b] = true;
                        }
                        current = b;
                    }
                    assert_eq!(chain.closed, current == start);
                }
                assert!(
                    seen.into_iter()
                        .enumerate()
                        .all(|(i, used)| used == selected(i))
                );
                for k in 0..points {
                    for i in 0..points {
                        for j in 0..points {
                            reaches[i][j] |= reaches[i][k] && reaches[k][j];
                        }
                    }
                }
                assert!(
                    (0..points).all(|i| !reaches[i][i]),
                    "open edges still contain a cycle, mask {mask}"
                );
            }
        }
    }

    /// Verify directed endpoints, exact source-edge interpolation and open wire classification.
    #[test]
    fn transverse_section_retains_exact_source_parameters_and_direction() {
        let context = MeshContext::new(PredicatePolicy::STRICT);
        let mesh = TriangleMesh::new(
            vec![
                Point3::new(0.into(), 0.into(), (-1).into()),
                Point3::new(2.into(), 0.into(), 1.into()),
                Point3::new(0.into(), 2.into(), 1.into()),
            ],
            vec![Triangle::new(0, 1, 2)],
        );
        let result = mesh.slice_z(&context, &Real::zero()).unwrap();
        assert_eq!(result.certainty, MeshCertainty::Certified);
        let section = result.value;
        assert_eq!(section.segments.len(), 1);
        assert!(section.above.is_empty() && section.below.is_empty());
        assert_eq!(section.wires.len(), 1);
        let segment = &section.segments[0];
        assert_eq!(segment.triangle, 0);
        assert_eq!(segment.side, SectionSide::Both);
        assert_eq!(
            segment.endpoints[0].position,
            Point3::new(0.into(), 1.into(), 0.into())
        );
        assert_eq!(
            segment.endpoints[1].position,
            Point3::new(1.into(), 0.into(), 0.into())
        );
        for endpoint in &segment.endpoints {
            let SectionPointSource::Edge {
                vertices,
                parameter,
            } = &endpoint.source
            else {
                panic!("missing source edge");
            };
            assert_eq!(parameter, &(Real::one() / Real::from(2)).unwrap());
            assert_eq!(
                mesh.positions[vertices[0]].lerp(&mesh.positions[vertices[1]], parameter),
                endpoint.position
            );
        }
    }

    /// Intersect an edge straddling pi at signed heights ±e·2^-1536. The
    /// unshifted height difference loses the common origin in its scalar form.
    /// Verify the affine parameter from the lower-index endpoint in both orders.
    #[test]
    fn translated_tiny_crossing_preserves_exact_parameter_and_wire() {
        let height = Real::pi();
        let step = Real::e() * Real::from(2).powi_i64(-1536).unwrap();
        for sign in [1, -1] {
            let dz = &step * Real::from(sign);
            let mesh = TriangleMesh::new(
                vec![
                    Point3::new(0.into(), 0.into(), &height - &dz),
                    Point3::new(2.into(), 0.into(), &height + &dz),
                    Point3::new(0.into(), 1.into(), height.clone()),
                ],
                vec![Triangle::new(0, 1, 2)],
            );
            for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
                let result = mesh.slice_z(&MeshContext::new(policy), &height).unwrap();
                assert_eq!(result.certainty, MeshCertainty::Certified);
                let section = result.value;
                assert!(section.above.is_empty() && section.below.is_empty());
                assert!(section.coplanar_triangles.is_empty());
                assert_eq!(section.wires.len(), 1);
                assert!(!section.wires[0].closed);
                assert_eq!(section.wires[0].segments, [0]);
                assert_eq!(section.segments.len(), 1);
                let segment = &section.segments[0];
                assert_eq!(segment.side, SectionSide::Both);
                let i = usize::from(sign > 0);
                let midpoint = &segment.endpoints[i];
                assert_eq!(
                    midpoint.position.x.exact_rational_normal_form(),
                    Some(1.into())
                );
                assert_eq!(
                    midpoint.position.y.exact_rational_normal_form(),
                    Some(0.into())
                );
                assert_eq!(midpoint.position.z, height);
                let SectionPointSource::Edge {
                    vertices,
                    parameter,
                } = &midpoint.source
                else {
                    panic!("missing transverse edge source");
                };
                assert_eq!(vertices, &[0, 1]);
                assert_eq!(
                    parameter.exact_rational_normal_form(),
                    Some(hyperreal::Rational::fraction(1, 2).unwrap())
                );
                assert_eq!(segment.endpoints[1 - i].position, mesh.positions[2]);
                assert!(matches!(
                    segment.endpoints[1 - i].source,
                    SectionPointSource::Vertex(2)
                ));
            }
        }
    }

    /// Flip the off-plane vertex and require the assigned side and traversal to flip together.
    #[test]
    fn on_plane_edge_has_one_sided_incidence() {
        let context = MeshContext::new(PredicatePolicy::STRICT);
        for (height, side, direction) in [
            (1, SectionSide::Above, [0, 1]),
            (-1, SectionSide::Below, [1, 0]),
        ] {
            let mesh = TriangleMesh::new(
                vec![
                    Point3::origin(),
                    Point3::new(2.into(), 0.into(), 0.into()),
                    Point3::new(0.into(), 1.into(), height.into()),
                ],
                vec![Triangle::new(0, 1, 2)],
            );
            let section = mesh.slice_z(&context, &Real::zero()).unwrap().value;
            assert_eq!(section.segments[0].side, side);
            for (endpoint, index) in section.segments[0].endpoints.iter().zip(direction) {
                assert_eq!(endpoint.position, mesh.positions[index]);
                assert!(matches!(endpoint.source, SectionPointSource::Vertex(i) if i == index));
            }
        }
    }
}
