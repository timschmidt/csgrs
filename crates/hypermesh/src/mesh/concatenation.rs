//! Structural mesh composition with checked indices and buffer capacities.

use super::*;

use crate::error::add_capacity;

impl TriangleMesh {
    /// Concatenates complete position and triangle buffers in input order.
    ///
    /// Every source index is validated before rebasing. Open surfaces, unused
    /// vertices, duplicate triangles and winding multiplicity are preserved;
    /// this operation neither computes a Boolean union nor validates topology.
    /// Existing closed-PWN facts are transferred only when every nonempty
    /// input has one for its current buffers, preserving the weakest certainty.
    /// Construction qualifications include empty inputs too. With no inputs
    /// the empty mesh starts at declared coordinates with no predicate use.
    ///
    /// Count and inline byte overflow return [`HypermeshError::CapacityOverflow`].
    /// If either addressable buffer cannot be reserved, [`HypermeshError::ReservationFailed`]
    /// identifies it. Scalar clones and shared-buffer conversion can still allocate
    /// infallibly. The operation has no total-work or heap-byte limit.
    pub fn try_concatenate(meshes: &[Self]) -> HypermeshResult<Self> {
        let mut position_count = 0;
        let mut triangle_count = 0;
        let mut pwn_certainty = Some(MeshCertainty::Certified);
        for mesh in meshes {
            mesh.validate_triangle_indices()?;
            position_count = add_capacity::<Point3>(
                position_count,
                mesh.positions.len(),
                "mesh concatenation positions",
            )?;
            triangle_count = add_capacity::<Triangle>(
                triangle_count,
                mesh.triangles.len(),
                "mesh concatenation triangles",
            )?;
            if mesh.positions.is_empty() && mesh.triangles.is_empty() {
                continue;
            }
            let source = mesh
                .geometry_facts()
                .and_then(|facts| facts.valid_pwn.certainty());
            pwn_certainty = match (pwn_certainty, source) {
                (Some(MeshCertainty::Certified), Some(MeshCertainty::Certified)) => {
                    Some(MeshCertainty::Certified)
                }
                (Some(_), Some(_)) => Some(MeshCertainty::Approximate512Consumed),
                _ => None,
            };
        }
        let mut positions = reserved(position_count, "mesh concatenation position reservation")?;
        let mut triangles = reserved(triangle_count, "mesh concatenation triangle reservation")?;
        for mesh in meshes {
            let base = positions.len();
            positions.extend(mesh.positions.iter().cloned());
            // Each index is below this input's length and every accumulated
            // position count fits the platform byte limit, so rebasing fits.
            triangles.extend(mesh.triangles.iter().map(|triangle| {
                Triangle::new(base + triangle.v0, base + triangle.v1, base + triangle.v2)
            }));
        }
        let evidence = meshes.iter().fold(
            crate::ConstructionEvidence::DECLARED_COORDINATES,
            |evidence, mesh| evidence.combine(mesh.construction_evidence()),
        );
        let result = Self::from_construction(positions, triangles, evidence);
        if !result.triangles.is_empty()
            && let Some(certainty) = pwn_certainty
        {
            result.facts.valid_pwn.record(certainty);
        }
        Ok(result)
    }
}

#[cfg(test)]
mod tests {
    //! Structural composition, checked capacities and retained-proof identity witnesses.
    use super::*;

    /// One open triangle with valid unit-coordinate index rows.
    fn open() -> TriangleMesh {
        TriangleMesh::new(
            vec![
                Point3::origin(),
                Point3::new(1.into(), 0.into(), 0.into()),
                Point3::new(0.into(), 1.into(), 0.into()),
            ],
            vec![Triangle::new(0, 1, 2)],
        )
    }

    /// Outward-wound unit-axis tetrahedron, initially without a retained PWN proof.
    fn tetrahedron() -> TriangleMesh {
        TriangleMesh::new(
            vec![
                Point3::origin(),
                Point3::new(1.into(), 0.into(), 0.into()),
                Point3::new(0.into(), 1.into(), 0.into()),
                Point3::new(0.into(), 0.into(), 1.into()),
            ],
            vec![
                Triangle::new(0, 2, 1),
                Triangle::new(0, 1, 3),
                Triangle::new(0, 3, 2),
                Triangle::new(1, 2, 3),
            ],
        )
    }

    /// Open triangles and unused positions keep exact source order and rebased
    /// indices without a PWN fact; no inputs produces two empty buffers.
    #[test]
    fn open_buffers_and_unused_points_preserve_exact_order_and_multiplicity() {
        let source = open();
        let point = TriangleMesh::new(vec![Point3::new(Real::pi(), 0.into(), 0.into())], vec![]);
        let result =
            TriangleMesh::try_concatenate(&[source.clone(), point.clone(), source.clone()])
                .unwrap();
        assert_eq!(
            &result.positions[..],
            [
                &source.positions[..],
                &point.positions[..],
                &source.positions[..]
            ]
            .concat()
        );
        assert_eq!(
            &result.triangles[..],
            &[Triangle::new(0, 1, 2), Triangle::new(4, 5, 6)]
        );
        assert_eq!(result.facts.valid_pwn.certainty(), None);
        let empty = TriangleMesh::try_concatenate(&[]).unwrap();
        assert!(empty.positions.is_empty() && empty.triangles.is_empty());
    }

    /// Missing and maximal indices fail before rebasing in either source order,
    /// retaining the source-local index and position count.
    #[test]
    fn invalid_source_indices_cannot_alias_another_input_or_wrap() {
        for index in [1, usize::MAX] {
            let malformed =
                TriangleMesh::new(vec![Point3::origin()], vec![Triangle::new(0, index, 0)]);
            for inputs in [[open(), malformed.clone()], [malformed, open()]] {
                assert_eq!(
                    TriangleMesh::try_concatenate(&inputs),
                    Err(HypermeshError::VertexIndexOutOfBounds {
                        index,
                        vertex_count: 1
                    })
                );
            }
        }
    }

    /// Addition, inline-byte multiplication and the isize bound yield the same
    /// typed capacity error before any reservation is attempted.
    #[test]
    fn count_and_byte_overflow_are_typed_before_reservation() {
        for (total, additional) in [
            (usize::MAX, 1),
            (0, usize::MAX),
            (isize::MAX as usize / std::mem::size_of::<Point3>(), 1),
        ] {
            assert_eq!(
                add_capacity::<Point3>(total, additional, "test positions"),
                Err(HypermeshError::CapacityOverflow {
                    operation: "test positions"
                })
            );
        }
    }

    /// Even an empty operand can carry sampling or approximation history.
    /// Check all 24 reachable qualification states on each side, including
    /// copy-on-write detachment from an otherwise identical empty buffer.
    #[test]
    fn concatenation_inherits_empty_and_nonempty_construction_history() {
        use crate::ConstructionEvidence;
        let build = |state: u8, empty: bool| {
            let mut evidence = ConstructionEvidence::DECLARED_COORDINATES;
            if state & 1 != 0 {
                evidence = evidence.with_sampling();
            }
            if state & 2 != 0 {
                evidence = evidence.with_coordinate_projection();
            }
            if state & 4 != 0 {
                evidence = evidence.with_predicate_certainty(MeshCertainty::Approximate512Consumed);
            }
            if state & 8 != 0 {
                evidence = evidence.combine(ConstructionEvidence::UNTRACKED);
            }
            let mut mesh = if empty {
                TriangleMesh::from_construction(vec![], vec![], evidence)
            } else {
                let source = tetrahedron();
                TriangleMesh::from_construction(
                    source.positions.to_vec(),
                    source.triangles.to_vec(),
                    evidence,
                )
            };
            if state & 16 != 0 {
                let _ = Arc::make_mut(&mut mesh.positions);
            }
            mesh
        };
        for left in 0..24 {
            for right in 0..24 {
                let mesh = TriangleMesh::try_concatenate(&[build(left, false), build(right, true)])
                    .unwrap();
                let flags = left | right;
                let evidence = mesh.construction_evidence();
                assert_eq!(mesh.as_ref().construction_evidence(), evidence);
                assert_eq!(evidence.source_sampled(), flags & 1 != 0);
                assert_eq!(evidence.coordinates_projected(), flags & 2 != 0);
                assert_eq!(evidence.approximate_512_consumed(), flags & 4 != 0);
                assert_eq!(evidence.source_history_missing(), flags >= 8);
                assert_eq!(evidence.buffers_changed(), flags & 16 != 0);
                assert_eq!(
                    evidence.predicate_certainty(),
                    match flags {
                        0..=3 => Some(MeshCertainty::Certified),
                        4..=7 => Some(MeshCertainty::Approximate512Consumed),
                        _ => None,
                    }
                );
            }
        }
    }

    /// Mixed proof certainty stays approximate until a fresh strict polygon-soup
    /// proof succeeds; strict consumption never treats the weaker fact as a proof.
    #[test]
    fn concatenation_preserves_weakest_pwn_fact_and_allows_new_strict_proof() {
        let strict_context = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
        let strict = tetrahedron();
        strict.validate_closed_pwn(&strict_context).unwrap();
        let approximate =
            tetrahedron().with_valid_pwn_certainty(MeshCertainty::Approximate512Consumed);
        let result = TriangleMesh::try_concatenate(&[strict, approximate]).unwrap();
        assert_eq!(
            result.facts.valid_pwn.certainty(),
            Some(MeshCertainty::Approximate512Consumed)
        );
        let decisions = DecisionContext::new(&strict_context);
        assert!(!result.facts.valid_pwn.consume(&decisions));
        assert_eq!(decisions.certainty(), MeshCertainty::Certified);
        let proof = polygon_soup(&strict_context, &[result.as_ref()]).unwrap();
        assert_eq!(proof.certainty, MeshCertainty::Certified);
        assert_eq!(
            result.facts.valid_pwn.certainty(),
            Some(MeshCertainty::Certified)
        );
    }

    /// Position/index mutation invalidates retained proof reuse or fails index
    /// checks, while a canonical empty prefix preserves an unchanged source proof.
    #[test]
    fn edited_sources_do_not_transfer_stale_pwn_facts() {
        let context = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
        let original = tetrahedron();
        polygon_soup(&context, &[original.as_ref()]).unwrap();
        let mut edited = original.clone();
        Arc::make_mut(&mut edited.positions)[3] = Point3::origin();
        let result = TriangleMesh::try_concatenate(&[edited]).unwrap();
        assert_eq!(result.facts.valid_pwn.certainty(), None);
        assert!(matches!(
            polygon_soup(&context, &[result.as_ref()]),
            Err(HypermeshError::DegenerateTriangle { .. })
        ));
        let mut edited = original.clone();
        Arc::make_mut(&mut edited.triangles)[0].v0 = usize::MAX;
        assert!(matches!(
            TriangleMesh::try_concatenate(&[edited]),
            Err(HypermeshError::VertexIndexOutOfBounds { .. })
        ));
        let preserved =
            TriangleMesh::try_concatenate(&[TriangleMesh::new(vec![], vec![]), original]).unwrap();
        assert_eq!(
            preserved.facts.valid_pwn.certainty(),
            Some(MeshCertainty::Certified)
        );
    }
}
