//! Convex planar shell proof after exact cancellation of coplanar subdivisions.
use crate::reservation::{insert_geometry, reserved_geometry_buffer};
use crate::topology::*;
use std::cmp::Ordering;

impl ArenaModelBuilder {
    /// Local face admission proves simple, correctly oriented material and
    /// holes. Within each oriented plane, internal opposite edge uses cancel
    /// as complete images. If the remaining boundary is one convex polygon,
    /// additivity of winding proves multiplicity one inside and zero outside:
    /// all component face windings are nonnegative in that same orientation.
    /// Curved internal edges therefore need no chordal approximation or edit.
    ///
    /// Require one straight outer loop per plane after cancellation.
    /// Borrow its represented points for the quadratic convexity test.
    /// Only exposed vertex IDs enter the final half-space tests. On each
    /// plane any proved outside vertex defeats the certificate, even if
    /// a different vertex has an undecided side. Missing coordinates,
    /// unresolved decisions and refused storage propagate as build errors.
    pub(in crate::topology) fn certify_partitioned_convex_planar_shell(
        &self,
        shell: ShellId,
    ) -> Result<bool, BuildError> {
        let faces = &self.shell_ref(shell)?.faces;
        if faces.iter().any(|face| {
            self.surfaces[self.faces[face.index()].surface.index()].kind() != SurfaceKind::Plane
        }) {
            return Ok(false);
        }
        let groups = self.planar_face_groups(faces)?;
        let mut planes = reserved_geometry_buffer(groups.len())?;
        let mut vertices = HashSet::new();
        let order = |value: Real| {
            decided_model_order(compare_reals(
                &value,
                &Real::zero(),
                crate::STRICT_PREDICATES,
            ))
        };
        for group in groups {
            let first = self.face_ref(faces[group[0]])?;
            let surface = self.surface_ref(first.surface)?;
            let origin = surface.plane_origin().expect("prevalidated plane");
            let (u, v) = surface.plane_directions().expect("prevalidated plane");
            let normal = if first.orientation == Orientation::Forward {
                u.cross(v)
            } else {
                -u.cross(v)
            };
            for index in &group {
                let face = self.face_ref(faces[*index])?;
                let (u, v) = self
                    .surface_ref(face.surface)?
                    .plane_directions()
                    .expect("prevalidated plane");
                let local = if face.orientation == Orientation::Forward {
                    u.cross(v)
                } else {
                    -u.cross(v)
                };
                if order(normal.dot(&local))? != Ordering::Greater {
                    return Ok(false);
                }
            }
            let Some(boundaries) = self.cap_boundary_use_loops(faces, &group)? else {
                return Ok(false);
            };
            let [boundary] = boundaries.as_slice() else {
                return Ok(false);
            };
            if boundary.len() < 3 {
                return Ok(false);
            }
            let mut points = reserved_geometry_buffer::<&Point3>(boundary.len())?;
            for edge_use in boundary {
                let edge = self.edge_ref(self.edge_use_ref(*edge_use)?.edge)?;
                if self.curve_ref(edge.curve)?.kind() != Curve3Kind::Line {
                    return Ok(false);
                }
                let vertex = self.directed_vertices(*edge_use)?.0;
                insert_geometry(&mut vertices, vertex)?;
                let point = self.vertex_ref(vertex)?.represented_point()?;
                for &previous in &points {
                    if points_equal(previous, point)? {
                        return Ok(false);
                    }
                }
                points.push(point);
            }
            // Every edge supports this polygon on its material side. Together
            // with distinct vertices and positive area, this proves the entire
            // simple convex boundary, including arbitrary collinear splits.
            let mut positive = false;
            for index in 0..points.len() {
                let start = points[index];
                let direction = points[(index + 1) % points.len()] - start;
                for &point in &points {
                    match order(normal.dot(&direction.cross(&(point - start))))? {
                        Ordering::Less => return Ok(false),
                        Ordering::Greater => positive = true,
                        Ordering::Equal => {}
                    }
                }
            }
            if !positive {
                return Ok(false);
            }
            planes.push((origin, normal));
        }
        for (origin, normal) in planes {
            if self.any_vertex_proves(vertices.iter().copied(), |vertex| {
                Ok(
                    order(normal.dot(&(vertex.represented_point()? - origin)))?
                        == Ordering::Greater,
                )
            })? {
                return Ok(false);
            }
        }
        Ok(true)
    }
}

/// Admission and mutation tests for partitioned box shells.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::reservation::{with_refused_layout, with_refused_reservation};

    /// Partition the second operand's box faces with a radius-five cylinder,
    /// retaining the original material and curved subdivision edges.
    fn partitioned_box() -> ArenaModel {
        let p = |x: i32, y: i32, z: i32| Point3::new(x.into(), y.into(), z.into());
        let (cylinder, cylinder_id) = crate::construction::cylinder(5.into(), 6.into()).unwrap();
        let (tool, tool_id) = crate::construction::cuboid(p(0, -20, -20), p(20, 20, 5)).unwrap();
        crate::boolean_kernel::intersection_graph(&cylinder, cylinder_id, &tool, tool_id)
            .unwrap()
            .partition_second_faces()
            .unwrap()
            .0
    }

    /// Drop solid ownership and import the locally admitted shell into
    /// a fresh builder so no prior solid certificate can decide the test.
    fn shell_builder(mut model: ArenaModel) -> ArenaModelBuilder {
        Arc::make_mut(&mut model.data).solids.clear();
        let mut builder = ArenaModelBuilder::new();
        assert!(model.append_to_builder(&mut builder).unwrap().is_empty());
        builder
    }

    /// Count the strict comparisons in a warm convex proof. Either ambient
    /// policy must preserve its exact certificate and the same decisions.
    #[cfg(feature = "dispatch-trace")]
    fn check_convex_dispatch(prove: impl Fn() -> Result<bool, BuildError>, comparisons: u64) {
        use hypercurve::PredicatePolicy;
        use hyperreal::dispatch_trace;
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            hypercurve::evaluate_under(policy, || {
                assert!(prove().unwrap());
                dispatch_trace::reset();
                assert!(dispatch_trace::with_recording(&prove).unwrap());
                assert_eq!(
                    dispatch_trace::take_trace().path_count(
                        "hyperlimit",
                        "compare_reals",
                        "exact-rational"
                    ),
                    comparisons
                );
            })
            .certified()
            .unwrap();
        }
    }

    /// Mirror the standard set's growth for distinct IDs on this target.
    /// Refuse every growth, then leave the next refusal for a probe after
    /// the proof to catch temporary sets or growth on shared vertices.
    fn check_vertex_storage(count: u32, prove: impl Fn() -> Result<bool, BuildError>) {
        let mut ids = HashSet::new();
        let mut growths = 0;
        for id in 0..count {
            if ids.len() == ids.capacity() {
                assert_eq!(
                    with_refused_reservation::<VertexId, _>(growths, &prove),
                    Err(BuildError::Geometry(GeometryError::Numeric(
                        hyperreal::Problem::Exhausted
                    )))
                );
                growths += 1;
            }
            ids.insert(VertexId(id));
        }
        with_refused_reservation::<VertexId, _>(growths, || {
            assert!(prove().unwrap());
            assert_eq!(
                crate::reservation::reserved_geometry_buffer::<VertexId>(1),
                Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
            );
        });
    }

    /// The six faces share one set of eight vertices. Deny each growth
    /// and check that repeated incidences never allocate a second set.
    #[test]
    fn convex_storage_shared_vertices() {
        let (model, _) = crate::construction::cuboid(
            Point3::origin(),
            Point3::new(2.into(), 3.into(), 4.into()),
        )
        .unwrap();
        let builder = shell_builder(model);
        let prove = || builder.certify_convex_planar_shell(ShellId(0));
        #[cfg(feature = "dispatch-trace")]
        check_convex_dispatch(prove, 72);
        check_vertex_storage(8, prove);
    }

    /// Reject the support table, each of the six polygons and vertex set
    /// growth. A refused proof cannot claim the shell or skip to a fallback.
    #[test]
    fn convex_storage_partitioned_cover() {
        let source = partitioned_box();
        let archive = source.to_json().unwrap();
        let mut builder = shell_builder(source);
        let shell = ShellId(0);
        let prove = || builder.certify_partitioned_convex_planar_shell(shell);
        #[cfg(feature = "dispatch-trace")]
        check_convex_dispatch(prove, 576);
        let exhausted = BuildError::Geometry(GeometryError::Numeric(hyperreal::Problem::Exhausted));
        for skip in 0..6 {
            assert_eq!(
                with_refused_reservation::<&Point3, _>(skip, prove),
                Err(exhausted.clone())
            );
        }
        // The six polygons have 36 directed sides. Euler's formula
        // gives 18 - 6 + 2 distinct exposed vertices after cancellation.
        check_vertex_storage(14, prove);
        assert_eq!(
            with_refused_layout::<(&Point3, Vector3), _>(Some(6), 0, || builder
                .solid(shell, Vec::new())),
            Err(exhausted.clone())
        );
        assert_eq!(builder.shell_solid, [None]);
        assert!(builder.solids.is_empty() && builder.solid_certificates.is_empty());
        builder.solid(shell, Vec::new()).unwrap();
        assert_eq!(builder.finish().unwrap().to_json().unwrap(), archive);
        let replay = || {
            crate::RawModel::from_json(&archive, &crate::ArchiveLimits::default())
                .unwrap()
                .validate()
        };
        assert!(matches!(
            with_refused_layout::<&Point3, _>(Some(10), 0, replay),
            Err(crate::PersistenceError::Build(error)) if error == exhausted
        ));
        let restored = replay().unwrap();
        assert_eq!(restored.to_json().unwrap(), archive);
        assert_eq!(
            compare_reals(
                &restored.solids().next().unwrap().volume().unwrap(),
                &Real::from(20_000),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
    }

    /// Require the grouped convex proof and the original box volume after
    /// the unsplit convex recognizer declines the partitioned faces.
    #[test]
    fn axial_partitioned_caps_admit_by_complete_oriented_cover() {
        let model = partitioned_box();
        let mut builder = shell_builder(model);
        let shell = ShellId(0);
        assert!(!builder.certify_convex_planar_shell(shell).unwrap());
        assert!(
            builder
                .certify_partitioned_convex_planar_shell(shell)
                .unwrap()
        );
        let solid = builder.solid(shell, Vec::new()).unwrap();
        let model = builder.finish().unwrap();
        assert_eq!(
            compare_reals(
                &model.solid_volume(solid).unwrap(),
                &Real::from(20_000),
                crate::STRICT_PREDICATES
            )
            .value(),
            Some(Ordering::Equal)
        );
    }

    /// Removing a cap face leaves one use of each incident edge.
    /// Duplicating it gives three. Any affected edge may be reported
    /// first. Reversing the face alone defeats the oriented cover.
    #[test]
    fn axial_partitioned_cover_rejects_missing_duplicate_and_opposed_faces() {
        let model = partitioned_box();
        let shell = ShellId(0);
        let baseline = shell_builder(model.clone());
        let group = baseline
            .planar_face_groups(&baseline.shells[0].faces)
            .unwrap()
            .into_iter()
            .find(|group| group.len() > 1)
            .unwrap();
        let face = baseline.shells[0].faces[group[0]];
        let affected = baseline.face_edge_set(face).unwrap();

        let mut missing = shell_builder(model.clone());
        missing.shells[0]
            .faces
            .retain(|candidate| *candidate != face);
        assert!(matches!(
            missing.solid(shell, Vec::new()),
            Err(BuildError::NonManifoldSolidEdge { edge, uses: 1 }) if affected.contains(&edge)
        ));

        let mut duplicate = shell_builder(model.clone());
        duplicate.shells[0].faces.push(face);
        assert!(matches!(
            duplicate.solid(shell, Vec::new()),
            Err(BuildError::NonManifoldSolidEdge { edge, uses: 3 }) if affected.contains(&edge)
        ));

        let mut opposed = shell_builder(model);
        opposed.faces[face.index()].orientation = match opposed.faces[face.index()].orientation {
            Orientation::Forward => Orientation::Reversed,
            Orientation::Reversed => Orientation::Forward,
        };
        assert!(
            !opposed
                .certify_partitioned_convex_planar_shell(shell)
                .unwrap()
        );
    }
}
