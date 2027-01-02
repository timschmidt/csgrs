//! Solve signed winding equations between open sides of an arrangement.
//!
//! The graphs for all sectors and for transverse crossings use this same
//! solver independently. Geometric seeds fix absolute loop counts. Each
//! directed edge adds its signed jump, including all traversals on a
//! coincident span. Conflicting equations disable that connected component
//! so the caller can fall back to direct classification. Resource and
//! arithmetic failures leave prior winding evidence and validity intact.
//!
//! The builder supplies reciprocal links, one shared loop numbering and
//! at most one aggregate term per loop. The solver assigns signed counts
//! before the caller applies any fill rule. An unreached face has no
//! winding evidence, even when all known neighbors have zero winding.

use crate::policy::check_curve_work;
use crate::storage::require_slots;
use crate::{CurveError, CurveResult, storage};
use std::collections::{HashMap, VecDeque};

/// One directed equation between local edge sides in the winding graph.
#[derive(Clone, Copy, Debug)]
pub(super) struct RegularizedFaceAdjacency {
    /// Destination side, indexed by twice the edge ID plus one for the right.
    pub(super) face: usize,
    /// Index of the shared winding change used in both directions.
    pub(super) jump: usize,
    /// Positive one from right to left, negative one in reverse, zero for a link within a face.
    pub(super) direction: i8,
}

/// Per-loop winding change across a boundary in the right-to-left direction.
#[derive(Clone, Debug)]
pub(super) enum RegularizedWindingJump {
    /// Adjacent sectors agree or all coincident traversals cancel per loop.
    Zero,
    /// Cross one non-overlapped split with a unit winding change.
    Single(
        /// Source loop that owns the split.
        usize,
    ),
    /// Cross all coincident traversals together.
    Aggregate(
        /// Nonzero (loop index, signed multiplicity) pairs relative to the group's reference edge.
        Vec<(usize, i32)>,
    ),
}

/// Per-loop winding numbers of one arrangement face, stored sparsely.
///
/// A dense vector costs one entry for every source loop on each reached
/// face. A sparse copy needs only the loops with nonzero winding there.
/// Entries are nonzero and sorted by loop, so equality is structural.
#[derive(Debug, PartialEq, Eq)]
pub(super) struct LoopWindings {
    /// Number of source loops, including those absent from the sparse data.
    loop_count: usize,
    /// Strictly increasing loop indices paired with nonzero signed windings.
    entries: Vec<(usize, i32)>,
}

impl LoopWindings {
    /// Keep unknown faces distinct from a certified zero winding.
    /// Reserve the full table before either graph can consume it.
    pub(super) fn unknown_faces(count: usize) -> crate::ExactCurveResult<Vec<Option<Self>>> {
        let mut faces = super::boolean_workspace(count)?;
        faces.resize_with(count, || None);
        Ok(faces)
    }

    /// Keep the source dimension but reserve slots only for nonzero
    /// windings. Enumerating the dense seed keeps loop IDs in sorted order.
    fn from_dense(windings: &[i32]) -> CurveResult<Self> {
        let nonzero = windings
            .iter()
            .copied()
            .enumerate()
            .filter(|(_, value)| *value != 0);
        let mut entries = require_slots(storage::workspace(nonzero.clone().count()))?;
        entries.extend(nonzero);
        Ok(Self {
            loop_count: windings.len(),
            entries,
        })
    }

    /// Copy only occupied entries for the next directed jump. The source
    /// remains available to other neighbors if allocation fails.
    fn copy_for_jump(&self) -> CurveResult<Self> {
        Ok(Self {
            loop_count: self.loop_count,
            entries: require_slots(storage::copy(&self.entries))?,
        })
    }

    /// Restore zero entries so tests can compare against explicit face sums.
    #[cfg(test)]
    fn to_dense(&self) -> Vec<i32> {
        let mut dense = vec![0; self.loop_count];
        for &(loop_index, winding) in &self.entries {
            dense[loop_index] = winding;
        }
        dense
    }

    /// Return the source dimension for validation before applying a fill rule.
    pub(super) const fn loop_count(&self) -> usize {
        self.loop_count
    }

    /// Nonzero `(loop, winding)` entries in loop order.
    pub(super) fn entries(&self) -> &[(usize, i32)] {
        &self.entries
    }

    /// Cross a signed jump and retain only nonzero entries. Reversing
    /// `i32::MIN` needs an extra bit, so narrow only the resulting winding.
    /// A missing loop, unrepresentable sum or refused insertion leaves
    /// this vector unchanged.
    fn apply_jump(
        &mut self,
        loop_index: usize,
        delta: i32,
        direction: i8,
    ) -> Result<(), CurveError> {
        if loop_index >= self.loop_count {
            return Err(CurveError::Topology(
                "regularized arrangement edge references a missing loop".into(),
            ));
        }
        let position = self
            .entries
            .binary_search_by_key(&loop_index, |&(index, _)| index);
        let current = position.map_or(0, |index| self.entries[index].1);
        let sum = i64::from(current) + i64::from(delta) * i64::from(direction);
        let winding = i32::try_from(sum).map_err(|_| {
            CurveError::Topology("regularized arrangement winding overflowed i32".into())
        })?;
        match (position, winding) {
            (Ok(index), 0) => {
                self.entries.remove(index);
            }
            (Ok(index), _) => self.entries[index].1 = winding,
            (Err(_), 0) => {}
            (Err(index), _) => {
                require_slots(storage::reserve_for_append(&mut self.entries, 1))?;
                self.entries.insert(index, (loop_index, winding));
            }
        }
        Ok(())
    }
}

/// Schedule a newly reached face exactly once. Reserve both slots before
/// changing either collection so the queue always names a staged vector.
fn stage_face(
    staged: &mut HashMap<usize, LoopWindings>,
    queue: &mut VecDeque<usize>,
    face: usize,
    winding: LoopWindings,
) -> CurveResult<()> {
    if staged.len() == staged.capacity() {
        require_slots(storage::reserve(1, |n| staged.try_reserve(n)))?;
    }
    if queue.len() == queue.capacity() {
        require_slots(storage::reserve(1, |n| queue.try_reserve(n)))?;
    }
    staged.insert(face, winding);
    queue.push_back(face);
    Ok(())
}

/// Propagate seeds through enabled face equations as one transaction.
/// Return the first conflicting face without publishing any staged winding.
/// Inconsistent storage, missing references and unrepresentable sums are
/// topology errors. Refused storage or work drops the staged component.
/// Success publishes newly reached faces and returns `None`.
fn propagate_regularized_face_windings(
    face_windings: &mut [Option<LoopWindings>],
    equation_faces_valid: &[bool],
    adjacency: &[Vec<RegularizedFaceAdjacency>],
    jumps: &[RegularizedWindingJump],
    seeds: &[(usize, &[i32])],
) -> Result<Option<usize>, CurveError> {
    check_curve_work()?;
    // Stage a complete propagation before publishing it. These sparse
    // equations are an accelerator over the authoritative geometric side
    // classifier, and contact-sector graphs can conservatively join distinct
    // local faces. A contradictory component must therefore decline the
    // acceleration without leaving a partially assigned winding graph.
    if equation_faces_valid.len() != face_windings.len() || adjacency.len() != face_windings.len() {
        return Err(CurveError::Topology(
            "regularized arrangement face storage is inconsistent".into(),
        ));
    }
    // Stage only the faces this propagation reaches; the arrangement can hold
    // far more faces than one seed's component.
    let mut staged = HashMap::<usize, LoopWindings>::new();
    let mut queue = VecDeque::new();
    for &(face, dense) in seeds {
        let Some(published) = face_windings.get(face) else {
            return Err(CurveError::Topology(
                "regularized arrangement referenced a missing face".into(),
            ));
        };
        if !equation_faces_valid[face] {
            continue;
        }
        let winding = LoopWindings::from_dense(dense)?;
        match staged.get(&face).or(published.as_ref()) {
            Some(existing) if existing != &winding => {
                check_curve_work()?;
                return Ok(Some(face));
            }
            Some(_) => {}
            None => stage_face(&mut staged, &mut queue, face, winding)?,
        }
    }
    while let Some(face) = queue.pop_front() {
        check_curve_work()?;
        for edge in &adjacency[face] {
            if edge.face >= face_windings.len() {
                return Err(CurveError::Topology(
                    "regularized arrangement referenced a missing face".into(),
                ));
            }
            if !equation_faces_valid[edge.face] {
                continue;
            }
            let mut target = staged[&face].copy_for_jump()?;
            let jump = jumps.get(edge.jump).ok_or_else(|| {
                CurveError::Topology("regularized arrangement references a missing jump".into())
            })?;
            let mut apply = |loop_index: usize, delta: i32| {
                target.apply_jump(loop_index, delta, edge.direction)
            };
            match jump {
                RegularizedWindingJump::Zero => {}
                RegularizedWindingJump::Single(loop_index) => apply(*loop_index, 1)?,
                RegularizedWindingJump::Aggregate(components) => {
                    for &(loop_index, delta) in components {
                        apply(loop_index, delta)?;
                    }
                }
            }
            match staged.get(&edge.face).or(face_windings[edge.face].as_ref()) {
                Some(existing) if existing != &target => {
                    check_curve_work()?;
                    return Ok(Some(edge.face));
                }
                Some(_) => {}
                None => stage_face(&mut staged, &mut queue, edge.face, target)?,
            }
        }
    }
    check_curve_work()?;
    for (face, staged) in staged {
        let published = &mut face_windings[face];
        if published.is_none() {
            *published = Some(staged);
        }
    }
    Ok(None)
}

/// Propagate one exterior seed or both sides of a geometric decision.
/// Disable only components contradicted by the new evidence. Return true
/// if callers need to recompute derived actions after losing a component.
/// New assignments alone return false. Seeds on disabled faces are ignored.
/// A failed retry restores the original validity flags and leaves every
/// prior winding intact, including the component about to be disabled.
pub(super) fn seed_regularized_face_windings<const N: usize>(
    face_windings: &mut [Option<LoopWindings>],
    equation_faces_valid: &mut [bool],
    adjacency: &[Vec<RegularizedFaceAdjacency>],
    jumps: &[RegularizedWindingJump],
    seeds: [(usize, &[i32]); N],
) -> CurveResult<bool> {
    // Record only previously enabled faces. This list gives the traversal
    // order and identifies exactly which flags to restore on error.
    let mut disabled = Vec::new();
    let result = (|| {
        while let Some(conflict) = propagate_regularized_face_windings(
            face_windings,
            equation_faces_valid,
            adjacency,
            jumps,
            &seeds,
        )? {
            let mut cursor = disabled.len();
            require_slots(storage::push(&mut disabled, conflict))?;
            equation_faces_valid[conflict] = false;
            while cursor < disabled.len() {
                check_curve_work()?;
                let face = disabled[cursor];
                cursor += 1;
                for edge in &adjacency[face] {
                    let enabled = equation_faces_valid.get_mut(edge.face).ok_or_else(|| {
                        CurveError::Topology(
                            "regularized arrangement referenced a missing face".into(),
                        )
                    })?;
                    if *enabled {
                        require_slots(storage::push(&mut disabled, edge.face))?;
                        *enabled = false;
                    }
                }
            }
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "regularization-face-winding",
                "contradictory-component-disabled",
            );
        }
        Ok(!disabled.is_empty())
    })();
    for face in disabled {
        if result.is_ok() {
            face_windings[face] = None;
        } else {
            equation_faces_valid[face] = true;
        }
    }
    result
}

/// Check signed jumps, atomic publication and recovery of independent faces.
#[cfg(test)]
mod regularized_face_winding_tests {
    use super::{
        LoopWindings, RegularizedFaceAdjacency, RegularizedWindingJump,
        propagate_regularized_face_windings, seed_regularized_face_windings,
    };

    /// Prepare faces while distinguishing an unknown face from an all-zero one.
    fn sparse(windings: Vec<Option<Vec<i32>>>) -> Vec<Option<LoopWindings>> {
        windings
            .into_iter()
            .map(|windings| windings.map(|windings| LoopWindings::from_dense(&windings).unwrap()))
            .collect()
    }

    /// Expand each known face for assertions in source-loop order.
    fn dense(windings: &[Option<LoopWindings>]) -> Vec<Option<Vec<i32>>> {
        windings
            .iter()
            .map(|windings| windings.as_ref().map(LoopWindings::to_dense))
            .collect()
    }

    /// Connect face zero on the left to face one on the right with a unit
    /// jump for loop zero. Both directions reference the same jump.
    fn one_boundary_adjacency() -> (
        Vec<Vec<RegularizedFaceAdjacency>>,
        Vec<RegularizedWindingJump>,
    ) {
        (
            vec![
                vec![RegularizedFaceAdjacency {
                    face: 1,
                    jump: 0,
                    direction: -1,
                }],
                vec![RegularizedFaceAdjacency {
                    face: 0,
                    jump: 0,
                    direction: 1,
                }],
            ],
            vec![RegularizedWindingJump::Single(0)],
        )
    }

    /// A zero right winding determines a left winding of one and closes the cycle.
    #[test]
    fn winding_propagation_publishes_only_a_consistent_component() {
        let (adjacency, jumps) = one_boundary_adjacency();
        let mut windings = sparse(vec![None, None]);
        let valid = vec![true; 2];
        assert_eq!(
            propagate_regularized_face_windings(
                &mut windings,
                &valid,
                &adjacency,
                &jumps,
                &[(1, &[0])],
            )
            .unwrap(),
            None,
        );
        assert_eq!(dense(&windings), vec![Some(vec![1]), Some(vec![0])]);
    }

    /// Reversing a jump of −2³¹ needs one extra bit even when both face
    /// windings fit. Either seed must recover the same two faces, including
    /// cancellation to a sparse zero and a second loop of opposite sign.
    #[test]
    fn aggregate_winding_reverses_the_minimum_jump_exactly() {
        let (adjacency, _) = one_boundary_adjacency();
        let jumps = [RegularizedWindingJump::Aggregate(vec![
            (0, i32::MIN),
            (1, 1),
        ])];
        for (left, right) in [(i32::MIN, 0), (-1, i32::MAX)] {
            let expected = sparse(vec![Some(vec![left, 0]), Some(vec![right, -1])]);
            for seed in 0..2 {
                let mut faces = vec![None, None];
                let mut valid = [true; 2];
                assert!(
                    !seed_regularized_face_windings(
                        &mut faces,
                        &mut valid,
                        &adjacency,
                        &jumps,
                        [(seed, &expected[seed].as_ref().unwrap().to_dense())],
                    )
                    .unwrap()
                );
                assert_eq!(faces, expected);
                assert_eq!(valid, [true; 2]);
            }
        }
    }

    /// An unrepresentable neighboring face is an arithmetic error. Publishing
    /// a clamped value or disabling the component would hide the failure.
    #[test]
    fn aggregate_winding_overflow_leaves_the_component_retryable() {
        let (adjacency, _) = one_boundary_adjacency();
        let jumps = [RegularizedWindingJump::Aggregate(vec![(0, i32::MIN)])];
        let mut faces = vec![None, None];
        let mut valid = [true; 2];
        for (seed, value) in [(0, 0), (1, -1)] {
            assert!(matches!(
                seed_regularized_face_windings(
                    &mut faces,
                    &mut valid,
                    &adjacency,
                    &jumps,
                    [(seed, &[value])],
                ),
                Err(super::CurveError::Topology(message)) if message.contains("overflow")
            ));
            assert_eq!(faces, [None, None]);
            assert_eq!(valid, [true; 2]);
        }
        assert!(
            !seed_regularized_face_windings(
                &mut faces,
                &mut valid,
                &adjacency,
                &jumps,
                [(1, &[0])],
            )
            .unwrap()
        );
        assert_eq!(dense(&faces), [Some(vec![i32::MIN]), Some(vec![0])]);
    }

    /// Two incompatible seeds in one pass must leave both faces unpublished.
    #[test]
    fn contradictory_winding_propagation_is_transactional() {
        let (adjacency, jumps) = one_boundary_adjacency();
        let mut windings = sparse(vec![None, None]);
        let valid = vec![true; 2];
        assert_eq!(
            propagate_regularized_face_windings(
                &mut windings,
                &valid,
                &adjacency,
                &jumps,
                &[(0, &[0]), (1, &[0])],
            )
            .unwrap(),
            Some(1),
        );
        assert_eq!(dense(&windings), vec![None, None]);
    }

    /// A fresh seed contradicting a published face clears both connected faces.
    #[test]
    fn contradictory_winding_accelerator_is_disabled() {
        let (adjacency, jumps) = one_boundary_adjacency();
        let mut windings = sparse(vec![Some(vec![1]), Some(vec![0])]);
        let mut valid = vec![true; 2];
        assert!(
            seed_regularized_face_windings(
                &mut windings,
                &mut valid,
                &adjacency,
                &jumps,
                [(0, &[0])],
            )
            .unwrap()
        );
        assert_eq!(valid, vec![false, false]);
        assert_eq!(dense(&windings), vec![None, None]);
    }

    /// A denied scope must leave an unseeded component available for retry.
    #[test]
    fn winding_seed_requires_work() {
        let (adjacency, jumps) = one_boundary_adjacency();
        let mut faces = vec![None, None];
        let mut valid = [true; 2];
        crate::test_support::after_denial(|| {
            assert_eq!(
                seed_regularized_face_windings(
                    &mut faces,
                    &mut valid,
                    &adjacency,
                    &jumps,
                    [(1, &[0])]
                ),
                Err(crate::CurveError::UncertainFiniteCurveProjection {
                    reason: crate::UncertaintyReason::BudgetExhausted
                }),
            );
        });
        assert_eq!(faces, [None, None]);
        assert_eq!(valid, [true; 2]);
        assert_eq!(
            seed_regularized_face_windings(&mut faces, &mut valid, &adjacency, &jumps, [(1, &[0])]),
            Ok(false)
        );
        assert_eq!(dense(&faces), [Some(vec![1]), Some(vec![0])]);
    }

    /// Sparse storage belongs to the complete propagation. A refused
    /// nonzero entry must not silently become a zero winding or a conflict.
    #[test]
    fn refused_sparse_seed_leaves_both_faces_unknown() {
        let (adjacency, jumps) = one_boundary_adjacency();
        let mut faces = vec![None, None];
        let mut valid = [true; 2];
        // Nonzero seed, staged map, queue and the two directed copies.
        // With a zero seed, the third one-slot request inserts loop zero.
        for (value, requests) in [(3, 5), (0, 4)] {
            for skip in 0..requests {
                let refused = crate::storage::with_refused_workspace(1, skip, || {
                    seed_regularized_face_windings(
                        &mut faces,
                        &mut valid,
                        &adjacency,
                        &jumps,
                        [(1, &[value])],
                    )
                });
                assert_eq!(
                    refused,
                    Err(crate::CurveError::StorageUnavailable),
                    "seed {value}, request {skip}"
                );
                assert_eq!(faces, [None, None]);
                assert_eq!(valid, [true; 2]);
            }
        }
        for policy in [
            crate::PredicatePolicy::STRICT,
            crate::PredicatePolicy::APPROXIMATE_512,
        ] {
            let token = crate::CancellationToken::new();
            let attempt = crate::evaluate_with_cancellable_budget(
                policy,
                crate::WorkBudget::UNLIMITED,
                &token,
                || {
                    // Interrupt the return jump, after both faces were staged.
                    let result =
                        crate::storage::interrupt_workspace(1, 4, Some(token.clone()), || {
                            seed_regularized_face_windings(
                                &mut faces,
                                &mut valid,
                                &adjacency,
                                &jumps,
                                [(1, &[3])],
                            )
                        });
                    assert_eq!(
                        result,
                        Err(crate::CurveError::UncertainFiniteCurveProjection {
                            reason: crate::UncertaintyReason::BudgetExhausted
                        })
                    );
                },
            );
            assert_eq!(
                attempt.result.unwrap_err().kind(),
                crate::WorkKind::Cancellation
            );
            assert_eq!(faces, [None, None]);
            assert_eq!(valid, [true; 2]);
        }
        assert_eq!(
            seed_regularized_face_windings(&mut faces, &mut valid, &adjacency, &jumps, [(1, &[3])]),
            Ok(false)
        );
        assert_eq!(dense(&faces), [Some(vec![4]), Some(vec![3])]);
    }

    /// Reseeding must preserve the signed unit jump on an unrelated component.
    #[test]
    fn contradiction_preserves_independent_winding_components() {
        let (mut adjacency, jumps) = one_boundary_adjacency();
        adjacency.extend([
            vec![RegularizedFaceAdjacency {
                face: 3,
                jump: 0,
                direction: -1,
            }],
            vec![RegularizedFaceAdjacency {
                face: 2,
                jump: 0,
                direction: 1,
            }],
        ]);
        let mut windings = sparse(vec![Some(vec![1]), Some(vec![0]), None, None]);
        let mut valid = vec![true; 4];
        // The first seed conflicts with a known component. On retry the
        // other component overflows. Neither change may be published.
        let error = seed_regularized_face_windings(
            &mut windings,
            &mut valid,
            &adjacency,
            &jumps,
            [(0, &[0]), (3, &[i32::MAX])],
        )
        .unwrap_err();
        assert!(
            matches!(error, super::CurveError::Topology(message) if message.contains("overflow"))
        );
        assert_eq!(valid, [true; 4]);
        assert_eq!(dense(&windings), [Some(vec![1]), Some(vec![0]), None, None]);
        // Refuse the component list, then the seed on the next component
        // after the two original faces have been marked for removal.
        for skip in 0..2 {
            let refused = crate::storage::with_refused_workspace(1, skip, || {
                seed_regularized_face_windings(
                    &mut windings,
                    &mut valid,
                    &adjacency,
                    &jumps,
                    [(0, &[0]), (3, &[3])],
                )
            });
            assert_eq!(refused, Err(crate::CurveError::StorageUnavailable));
            assert_eq!(valid, [true; 4]);
            assert_eq!(dense(&windings), [Some(vec![1]), Some(vec![0]), None, None]);
        }
        // Only the second component has a nonzero seed. Cancel while
        // copying it, after both flags on the first component changed.
        for policy in [
            crate::PredicatePolicy::STRICT,
            crate::PredicatePolicy::APPROXIMATE_512,
        ] {
            let token = crate::CancellationToken::new();
            let attempt = crate::evaluate_with_cancellable_budget(
                policy,
                crate::WorkBudget::UNLIMITED,
                &token,
                || {
                    let result = crate::storage::interrupt_workspace_for::<(usize, i32), _>(
                        1,
                        0,
                        Some(token.clone()),
                        || {
                            seed_regularized_face_windings(
                                &mut windings,
                                &mut valid,
                                &adjacency,
                                &jumps,
                                [(0, &[0]), (3, &[3])],
                            )
                        },
                    );
                    assert_eq!(
                        result,
                        Err(crate::CurveError::UncertainFiniteCurveProjection {
                            reason: crate::UncertaintyReason::BudgetExhausted,
                        })
                    );
                },
            );
            assert_eq!(
                attempt.result.unwrap_err().kind(),
                crate::WorkKind::Cancellation
            );
            assert_eq!(valid, [true; 4]);
            assert_eq!(dense(&windings), [Some(vec![1]), Some(vec![0]), None, None]);
        }
        let mut retry = || {
            seed_regularized_face_windings(
                &mut windings,
                &mut valid,
                &adjacency,
                &jumps,
                [(0, &[0]), (3, &[3])],
            )
            .unwrap()
        };
        #[cfg(feature = "dispatch-trace")]
        {
            use hyperreal::dispatch_trace as trace;
            trace::reset();
            assert!(trace::with_recording(&mut retry));
            assert_eq!(
                trace::take_trace().path_count(
                    "hypercurve",
                    "regularization-face-winding",
                    "contradictory-component-disabled"
                ),
                1
            );
        }
        #[cfg(not(feature = "dispatch-trace"))]
        assert!(retry());
        assert_eq!(valid, vec![false, false, true, true]);
        assert_eq!(
            dense(&windings),
            vec![None, None, Some(vec![4]), Some(vec![3])]
        );
    }
}
