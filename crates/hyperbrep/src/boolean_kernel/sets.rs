//! Finite regularized unions over the native single-solid kernel.
//!
//! Intersection distributes over both input unions. Difference distributes
//! over the minuend union and subtracts the subtrahend bodies successively.
//! Normalize the resulting union so overlapping selections are never counted
//! as separate material. Pairs share no arrangement.

use super::*;

/// One connected solid and the immutable revision that owns its index.
type Component = (ArenaModel, SolidId);

/// Apply a regularized operation to two finite solid selections. Validate both
/// selections before applying empty identities. A pairwise kernel error aborts
/// the operation before any partial union or difference can be returned.
/// Intersection tests every input pair. Successive differences can split
/// each surviving component again. The strict scope inherits solver limits
/// but places no separate cap on pair count or intermediate solids.
/// Refused component storage returns numeric exhaustion through
/// [`BooleanError::Geometry`]. Discard the accumulated prefix on failure.
pub(crate) fn boolean(
    first: &ArenaModel,
    first_solids: &[SolidId],
    second: &ArenaModel,
    second_solids: &[SolidId],
    operation: BooleanOperation,
) -> Result<ArenaBooleanResult, BooleanError> {
    crate::context::strict(|| {
        // These IDs come from validated model-bound selections. Keep the
        // private boundary checked too, including before an empty identity.
        for (model, solids) in [(first, first_solids), (second, second_solids)] {
            for &solid in solids {
                if model.solid(solid).is_none() {
                    return Err(QueryError::InvalidReference {
                        kind: crate::EntityKind::Solid,
                        index: solid.index(),
                    }
                    .into());
                }
            }
        }
        if let ([a], [b]) = (first_solids, second_solids) {
            return pair(first, *a, second, *b, operation);
        }
        let components = match operation {
            BooleanOperation::Union => {
                let inputs = first_solids
                    .iter()
                    .map(|&id| (first.clone(), id))
                    .chain(second_solids.iter().map(|&id| (second.clone(), id)));
                return pack(normalize(inputs)?);
            }
            BooleanOperation::Intersection => {
                let mut result = Vec::new();
                for &a in first_solids {
                    for &b in second_solids {
                        append_result(&mut result, pair(first, a, second, b, operation)?)?;
                    }
                }
                result
            }
            BooleanOperation::Difference => {
                let mut result = Vec::new();
                for &a in first_solids {
                    let mut remaining = geometry_vec([(first.clone(), a)])?;
                    let mut next = Vec::new();
                    for &b in second_solids {
                        for (model, solid) in remaining.drain(..) {
                            append_result(&mut next, pair(&model, solid, second, b, operation)?)?;
                        }
                        std::mem::swap(&mut remaining, &mut next);
                        if remaining.is_empty() {
                            break;
                        }
                    }
                    append_geometry(&mut result, remaining)?;
                }
                result
            }
        };
        pack(normalize(components)?)
    })
}

/// Dispatch a pair of validated solid indices to the strict single-solid kernel.
fn pair(
    a: &ArenaModel,
    a_id: SolidId,
    b: &ArenaModel,
    b_id: SolidId,
    operation: BooleanOperation,
) -> Result<ArenaBooleanResult, BooleanError> {
    match operation {
        BooleanOperation::Union => super::union(a, a_id, b, b_id),
        BooleanOperation::Intersection => super::intersection(a, a_id, b, b_id),
        BooleanOperation::Difference => super::difference(a, a_id, b, b_id),
    }
}

/// Move a pair result directly into the current pass. Every appended
/// index stays paired with its revision, even when one cut creates
/// several pieces. Discard the pass if the buffer cannot grow.
fn append_result(
    target: &mut Vec<Component>,
    result: ArenaBooleanResult,
) -> Result<(), GeometryError> {
    match result {
        ArenaBooleanResult::Empty => {}
        ArenaBooleanResult::Solid { model, solid } => push_geometry(target, (model, solid))?,
        ArenaBooleanResult::Solids { model, solids } => {
            for id in solids {
                push_geometry(target, (model.clone(), id))?;
            }
        }
    }
    Ok(())
}

/// Return canonical empty, reuse a single component, or import multiple
/// components into a common validated revision.
pub(super) fn pack(mut components: Vec<Component>) -> Result<ArenaBooleanResult, BooleanError> {
    if components.is_empty() {
        return Ok(ArenaBooleanResult::Empty);
    }
    if components.len() == 1 {
        let (model, solid) = components.pop().expect("one component");
        return Ok(ArenaBooleanResult::Solid { model, solid });
    }
    merge_owned_solids(components)
}

/// Accumulate the union into separate connected components. Retain originals
/// when strictly separated or proved separate by the pair kernel. Only a
/// matching revision and index permit deduplication without geometry tests.
/// A connected pair union replaces both components for subsequent tests.
fn normalize(
    components: impl IntoIterator<Item = Component>,
) -> Result<Vec<Component>, BooleanError> {
    let mut separate: Vec<Component> = Vec::new();
    for mut candidate in components {
        let mut i = 0;
        while i < separate.len() {
            let (model, solid) = &separate[i];
            if model.same_snapshot(&candidate.0) && *solid == candidate.1 {
                separate.remove(i);
                continue;
            }
            if let (Some(a), Some(b)) = (
                solid_bounds(model, *solid)?,
                solid_bounds(&candidate.0, candidate.1)?,
            ) && aabbs_strictly_separated(&a, &b)?
            {
                i += 1;
                continue;
            }
            match super::union(model, *solid, &candidate.0, candidate.1)? {
                ArenaBooleanResult::Solid { model, solid } => {
                    candidate = (model, solid);
                    separate.remove(i);
                    // Earlier components are separate from both inputs by the
                    // loop invariant, hence also from their union. Continue at
                    // this index (the next component moved here after removal).
                }
                ArenaBooleanResult::Solids { solids, .. } if solids.len() == 2 => {
                    // The inputs are connected. A two-component union proves
                    // their original complete sets remain separate; retain the
                    // original representations and source identities.
                    i += 1;
                }
                ArenaBooleanResult::Solids { solids, .. } => {
                    return Err(BooleanError::InvalidUnionComponentCount {
                        count: solids.len(),
                    });
                }
                ArenaBooleanResult::Empty => {
                    return Err(BooleanError::InvalidUnionComponentCount { count: 0 });
                }
            }
        }
        push_geometry(&mut separate, candidate)?;
    }
    Ok(separate)
}

/// Enclose a validated solid for separation testing. A one-solid revision
/// reuses its model box, which can include sheets and standalone geometry.
/// For multiple solids, only faces of the requested solid contribute.
pub(super) fn solid_bounds(
    model: &ArenaModel,
    solid: SolidId,
) -> Result<Option<Aabb>, BooleanError> {
    if model.counts().solids == 1 {
        return Ok(model.bounds()?);
    }
    let mut bounds = None;
    for face in solid_faces(model, solid)? {
        let Some(face_bounds) = certified_face_bounds(model, face)? else {
            return Ok(None);
        };
        bounds = Some(match bounds {
            None => face_bounds,
            Some(current) => union_aabbs(&current, &face_bounds)?,
        });
    }
    Ok(bounds)
}

#[cfg(test)]
/// Selection validity, checked component storage and reuse across operations.
mod tests {
    use super::*;

    /// Each operation rejects an out-of-range index on either side of empty.
    #[test]
    fn invalid_private_selection_is_not_hidden_by_empty() {
        let (model, _) = crate::construction::sphere(Real::one()).unwrap();
        let empty = ArenaModelBuilder::new().finish().unwrap();
        let invalid = SolidId::from_index(1).unwrap();
        for operation in [
            BooleanOperation::Union,
            BooleanOperation::Intersection,
            BooleanOperation::Difference,
        ] {
            for result in [
                boolean(&model, &[invalid], &empty, &[], operation),
                boolean(&empty, &[], &model, &[invalid], operation),
            ] {
                assert!(matches!(
                    result,
                    Err(BooleanError::Query(QueryError::InvalidReference {
                        kind: crate::EntityKind::Solid,
                        index: 1
                    }))
                ));
            }
        }
    }

    /// Full-height slab over an integer interval with cross section four.
    fn block(lo: i32, hi: i32) -> crate::BodySet {
        crate::builder::cuboid(
            Point3::new(lo.into(), 0.into(), 0.into()),
            Point3::new(hi.into(), 2.into(), 2.into()),
        )
        .unwrap()
    }

    /// Exercise each component accumulator on a box cut by two disjoint
    /// slabs. After refusal both complete operands must remain reusable.
    #[test]
    fn component_storage_retry() {
        use crate::reservation::with_refused_reservation;
        let a = block(0, 9);
        let b = crate::boolean::union(&block(1, 2), &block(4, 6)).unwrap();
        let archive = || (a.model().to_json().unwrap(), b.model().to_json().unwrap());
        let before = archive();
        // Include growth after the first cut, and the independent list
        // used to normalize the result of intersection and difference.
        for (operation, reservations, bodies) in [
            (BooleanOperation::Union, 1, 1),
            (BooleanOperation::Intersection, 2, 2),
            (BooleanOperation::Difference, 4, 3),
        ] {
            let run = || crate::boolean::boolean(&a, &b, operation);
            for skip in 0..reservations {
                assert!(matches!(
                    with_refused_reservation::<Component, _>(skip, run),
                    Err(BooleanError::Geometry(GeometryError::Numeric(
                        hyperreal::Problem::Exhausted
                    )))
                ));
                assert_eq!(archive(), before);
            }
            let result = run().unwrap();
            assert_eq!(result.len(), bodies);
            for x in 0..9 {
                let cut = matches!(x, 1 | 4 | 5);
                let expected = match operation {
                    BooleanOperation::Union => true,
                    BooleanOperation::Intersection => cut,
                    BooleanOperation::Difference => !cut,
                };
                let probe = Point3::new(
                    (Real::from(2 * x + 1) / Real::from(2)).unwrap(),
                    Real::one(),
                    Real::one(),
                );
                let owners = result
                    .bodies()
                    .filter(|s| {
                        s.classify_point(&probe).unwrap() == crate::SolidPointLocation::Inside
                    })
                    .count();
                assert_eq!(owners, usize::from(expected));
            }
        }
    }

    /// Both revision identity and an empty operand preserve a selection
    /// that may exclude siblings. Refusal must never widen that selection.
    #[test]
    fn component_identity_storage_retry() {
        use crate::reservation::with_refused_reservation;
        let pair = crate::boolean::union(&block(0, 1), &block(3, 4)).unwrap();
        let one = crate::BodySet::from_solid(pair.bodies().nth(1).unwrap());
        let empty = crate::BodySet::empty();
        for other in [&one, &empty] {
            let run = || crate::boolean::union(&one, other);
            assert!(matches!(
                with_refused_reservation::<SolidId, _>(0, run),
                Err(BooleanError::Geometry(GeometryError::Numeric(
                    hyperreal::Problem::Exhausted
                )))
            ));
            let result = run().unwrap();
            assert!(result.model().same_revision(pair.model()));
            assert_eq!(result.len(), 1);
            assert_eq!(result.bodies().next(), pair.bodies().nth(1));
        }
    }

    /// The two cutters leave three disconnected boxes. Pin the warmed
    /// comparison counts for all three operations in both outer policies.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn component_dispatch() {
        use hypercurve::PredicatePolicy;
        use hyperreal::dispatch_trace;
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            hypercurve::evaluate_under(policy, || {
                for (operation, count) in [
                    (BooleanOperation::Difference, 2915),
                    (BooleanOperation::Union, 1307),
                    (BooleanOperation::Intersection, 1393),
                ] {
                    let a = block(0, 9);
                    let b = crate::boolean::union(&block(1, 2), &block(4, 6)).unwrap();
                    let run = || crate::boolean::boolean(&a, &b, operation).unwrap();
                    let warm = run();
                    dispatch_trace::reset();
                    let result = dispatch_trace::with_recording(run);
                    let trace = dispatch_trace::take_trace();
                    assert_eq!(
                        trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
                        count
                    );
                    assert_eq!(
                        trace.path_count("hyperlimit", "compare_reals", "certified-real-ordering"),
                        0
                    );
                    assert_eq!(
                        result.model().to_json().unwrap(),
                        warm.model().to_json().unwrap()
                    );
                }
            })
            .certified()
            .unwrap();
        }
    }
}
