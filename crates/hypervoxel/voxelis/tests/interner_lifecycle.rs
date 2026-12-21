//! Slot admission, lifetime and accounting across legacy and canonical interning.
#![cfg(feature = "numeric_voxel_impls")]

use std::panic::{AssertUnwindSafe, catch_unwind};
use voxelis::{BlockId, VoxInterner};

/// Reserve the sentinel and an exact number of data slots.
fn store(slots: usize) -> VoxInterner<u8> {
    VoxInterner::with_memory_budget(VoxInterner::<u8>::node_size() * (slots + 1))
}

/// Edit two different octants, then release the complete shared tree.
/// The parent test checks the diagnostic output in fresh processes.
#[cfg(feature = "debug_trace_ref_counts")]
#[test]
fn trace_shared_subtree_edits() {
    use glam::IVec3;
    use voxelis::{
        MaxDepth,
        spatial::{VoxOpsBulkWrite, VoxOpsRead, VoxOpsWrite, VoxTree},
    };
    let mut store = store(16);
    let mut tree = VoxTree::new(MaxDepth::new(3));
    for address in [IVec3::ZERO, IVec3::splat(4)] {
        assert!(tree.set(&mut store, address, 7));
    }
    for address in [IVec3::ZERO, IVec3::splat(4)] {
        assert_eq!(tree.get(&store, address), Some(7));
    }
    assert_eq!(store.count_nodes(tree.get_root_id()), 7);
    tree.clear(&mut store);
    assert!(store.patterns_empty());
}

/// Reference updates stay visible in both modes. Recursive node output
/// during an edit requires an explicit request before the first trace.
#[cfg(all(feature = "debug_trace_ref_counts", not(target_family = "wasm")))]
#[test]
fn reference_trace_expands_subtrees_only_on_request() {
    for expand in [false, true] {
        let mut command = std::process::Command::new(std::env::current_exe().unwrap());
        command.args(["--exact", "trace_shared_subtree_edits", "--nocapture"]);
        command.env_remove("VOXELIS_TRACE_SUBTREES");
        if expand {
            command.env("VOXELIS_TRACE_SUBTREES", "1");
        }
        let output = command.output().unwrap();
        assert!(
            output.status.success(),
            "{}",
            String::from_utf8_lossy(&output.stderr)
        );
        let trace = String::from_utf8(output.stdout).unwrap();
        assert!(trace.contains("ref_count = 1 -> 0"));
        assert_eq!(trace.contains("Discovered nodes: 7"), expand);
        assert_eq!(trace.contains("Discovered nodes:"), expand);
    }
}

/// Rejecting a file slot must leave the next fresh or recycled slot available.
#[test]
fn legacy_slot_mismatch_preserves_capacity() {
    for branch in [false, true] {
        let mut store = store(1);
        for (requested, generation) in [(2, 0), (1, 1)] {
            assert!(
                catch_unwind(AssertUnwindSafe(|| {
                    if branch {
                        store.preallocate_branch_id(requested, 1, 1)
                    } else {
                        store.deserialize_leaf(requested, 3)
                    }
                }))
                .is_err()
            );
            let id = store.get_or_create_leaf(3);
            assert_eq!(id, BlockId::new_leaf(1, generation));
            store.dec_ref_recursive(&id);
            assert!(store.patterns_empty());
        }
    }
}

/// Only the empty sentinel and occupied slots of the current generation pass a lifetime check.
#[test]
fn slot_validity_tracks_allocation_and_reuse() {
    let mut store = store(2);
    assert!(store.is_valid_block_id(&BlockId::EMPTY));
    for invalid in [
        BlockId::new_leaf(1, 0),
        BlockId::new_leaf(0, 0),
        BlockId::INVALID,
    ] {
        assert!(!store.is_valid_block_id(&invalid));
    }
    let first = store.deserialize_leaf(1, 4);
    assert!(store.is_valid_block_id(&first));
    store.inc_ref(&first);
    store.dec_ref_recursive(&first);
    let successor = BlockId::new_leaf(1, 1);
    assert!(!store.is_valid_block_id(&first));
    assert!(!store.is_valid_block_id(&successor));
    assert_eq!(store.get_or_create_leaf(7), successor);
    assert!(store.is_valid_block_id(&successor));
    assert!(!store.is_valid_block_id(&first));
}

/// A copied ID can recur after a full generation cycle. A retained leaf
/// keeps its own slot and material throughout the same sequence of edits.
#[test]
fn generation_wrap_distinguishes_a_copy_from_an_owned_reference() {
    let mut store = store(2);
    let held = store.get_or_create_leaf(1);
    let first = store.get_or_create_leaf(2);
    for generation in 0..BlockId::MAX_GENERATION {
        let current = if generation == 0 {
            first
        } else {
            store.get_or_create_leaf(2)
        };
        assert_eq!(current.index(), first.index());
        assert_eq!(current.generation(), generation);
        assert_eq!(store.is_valid_block_id(&first), generation == 0);
        store.dec_ref_recursive(&current);
        assert!(!store.is_valid_block_id(&first));
    }
    let replacement = store.get_or_create_leaf(3);
    assert_eq!(replacement, first);
    assert_eq!(*store.get_value(&replacement), 3);
    assert_eq!(*store.get_value(&held), 1);
    assert_eq!(store.get_ref(&held), 1);
    #[cfg(feature = "memory_stats")]
    assert_eq!(store.stats().generations_overflows, 1);
    store.dec_ref_recursive(&held);
    store.dec_ref_recursive(&replacement);
    assert!(store.patterns_empty());
}

/// The sentinel is a live branch from the first snapshot onward.
#[cfg(feature = "memory_stats")]
#[test]
fn initial_peak_includes_empty_branch() {
    let stats = store(0).stats();
    assert_eq!((stats.alive_nodes, stats.max_alive_nodes), (1, 1));
    assert_eq!(
        (stats.patterns, stats.branch_nodes, stats.leaf_nodes),
        (1, 1, 0)
    );
}

/// Reserve a branch first, give it two edges to the same imported leaf, and
/// compare the counters with the actual table lengths before and after release.
#[cfg(feature = "memory_stats")]
#[test]
fn imported_graph_accounts_for_reservations_patterns_and_release() {
    let mut store = store(2);
    let branch = store.preallocate_branch_id(1, 3, 3);
    let reserved = store.stats();
    assert_eq!(
        (
            reserved.alive_nodes,
            reserved.branch_nodes,
            reserved.patterns
        ),
        (2, 2, 1)
    );
    let leaf = store.deserialize_leaf(2, 8);
    let mut children = [BlockId::EMPTY; 8];
    children[0] = leaf;
    children[1] = leaf;
    store.deserialize_branch(branch, children, 3, 3, 2);
    store.inc_ref(&branch);
    assert_eq!(store.get_ref(&leaf), 2);
    let full = store.stats();
    assert_eq!(
        full.patterns,
        store.branch_patterns().len() + store.leaf_patterns().len()
    );
    assert_eq!(
        (full.leaf_nodes, full.branch_nodes, full.max_alive_nodes),
        (1, 2, 3)
    );
    assert_eq!((full.total_cache_hits, full.total_cache_misses), (0, 0));
    store.dec_ref_recursive(&branch);
    let released = store.stats();
    assert_eq!(
        (
            released.patterns,
            released.branch_nodes,
            released.leaf_nodes
        ),
        (1, 1, 0)
    );
    assert_eq!(
        (
            released.total_allocations,
            released.total_deallocations,
            released.recycled_nodes
        ),
        (3, 2, 2)
    );
    assert!(store.patterns_empty());
}

/// Retiring private construction branches must preserve the sentinel and peer slots.
#[test]
fn uninterned_branches_release_without_removing_patterns() {
    let mut store = store(3);
    let peer = store.create_empty_branch();
    let leaf = store.get_or_create_leaf(8);
    let mut children = [BlockId::EMPTY; 8];
    children[1] = leaf;
    let branch = store.create_branch(children, 2, 2);
    store.dec_ref_recursive(&branch);
    assert!(store.patterns_empty());
    assert_eq!(store.get_ref(&peer), 1);
    assert!(store.dec_ref(&peer));
    assert_eq!(
        store
            .branch_patterns()
            .values()
            .copied()
            .collect::<Vec<_>>(),
        [BlockId::EMPTY]
    );
    #[cfg(feature = "memory_stats")]
    assert_eq!(store.stats().patterns, 1);
}

/// A later saturated octant cannot consume an earlier edge or publish a raw
/// branch. The earlier leaf starts with zero references pending installation.
#[test]
fn saturated_edges_leave_import_and_counts_available_for_retry() {
    let mut store = store(3);
    let leaf = store.deserialize_leaf(1, 1);
    let full = store.get_or_create_leaf(2);
    let branch = store.preallocate_branch_id(3, 7, 7);
    let mut children = [BlockId::EMPTY; 8];
    children[..3].copy_from_slice(&[leaf, leaf, full]);
    store.inc_ref_by(&full, u32::MAX - 1);
    for operation in 0..3 {
        assert!(
            catch_unwind(AssertUnwindSafe(|| match operation {
                0 => store.inc_child_refs(&children, 0),
                1 => store.inc_all_child_refs(&children),
                _ => store.deserialize_branch(branch, children, 7, 7, 0),
            }))
            .is_err()
        );
        assert_eq!(store.get_ref(&leaf), 0);
        assert_eq!(store.get_ref(&full), u32::MAX);
        assert!(store.is_valid_block_id(&leaf));
        assert_eq!(store.branch_patterns().len(), 1);
    }
    store.dec_ref_by(&full, u32::MAX - 1);
    store.deserialize_branch(branch, children, 7, 7, 0);
    store.inc_ref(&branch);
    assert_eq!(store.get_ref(&leaf), 2);
    assert_eq!(store.get_ref(&full), 2);
    store.dec_ref_recursive(&branch);
    store.dec_ref_recursive(&full);
    assert!(store.patterns_empty());
}

/// Completing a reservation twice would acquire its outgoing edges twice.
#[test]
fn raw_branch_completion_preserves_first_definition() {
    let mut store = store(2);
    let leaf = store.deserialize_leaf(1, 1);
    let branch = store.preallocate_branch_id(2, 1, 1);
    let mut children = [BlockId::EMPTY; 8];
    children[0] = leaf;
    store.deserialize_branch(branch, children, 1, 1, 0);
    store.inc_ref(&branch);
    assert!(
        catch_unwind(AssertUnwindSafe(
            || store.deserialize_branch(branch, children, 1, 1, 9)
        ))
        .is_err()
    );
    assert_eq!(store.get_ref(&leaf), 1);
    assert_eq!(*store.get_value(&branch), 0);
    store.dec_ref_recursive(&branch);
    assert!(store.patterns_empty());
}

/// Zero references are legal for a pending import. A release without an owner
/// must preserve the registered leaf so it can be retained and released later.
#[test]
fn unowned_import_cannot_be_released() {
    for recursive in [false, true] {
        let mut store = store(1);
        let leaf = store.deserialize_leaf(1, 4);
        assert!(
            catch_unwind(AssertUnwindSafe(|| {
                if recursive {
                    store.dec_ref_recursive(&leaf);
                } else {
                    store.dec_ref(&leaf);
                }
            }))
            .is_err()
        );
        assert_eq!(store.get_ref(&leaf), 0);
        store.inc_ref(&leaf);
        store.dec_ref_recursive(&leaf);
        assert!(store.patterns_empty());
    }
}

/// Inconsistent packed metadata or an unknown slot must fail before acquiring any edges.
#[test]
fn reserved_branch_checks_child_metadata_before_installation() {
    let mut store = store(2);
    let branch = store.preallocate_branch_id(1, 1, 1);
    let leaf = store.deserialize_leaf(2, 4);
    for (position, child, types, mask) in [
        (0, leaf, 0, 1),
        (1, leaf, 1, 1),
        (0, BlockId::new_branch(2, 0, 0, 0), 1, 1),
        (0, BlockId::INVALID, 1, 1),
    ] {
        let mut children = [BlockId::EMPTY; 8];
        children[position] = child;
        assert!(
            catch_unwind(AssertUnwindSafe(
                || store.deserialize_branch(branch, children, types, mask, 0)
            ))
            .is_err()
        );
        assert_eq!(store.get_ref(&leaf), 0);
        assert_eq!(store.branch_patterns().len(), 1);
    }
    let mut children = [BlockId::EMPTY; 8];
    children[0] = leaf;
    store.deserialize_branch(branch, children, 1, 1, 0);
    store.inc_ref(&branch);
    store.dec_ref_recursive(&branch);
    assert!(store.patterns_empty());
}

/// A balanced explicit reference to the permanent sentinel must never recycle slot zero.
#[test]
fn empty_sentinel_survives_balanced_references() {
    let mut store = store(1);
    for operation in 0..3 {
        store.inc_ref(&BlockId::EMPTY);
        match operation {
            0 => assert!(!store.dec_ref(&BlockId::EMPTY)),
            1 => store.dec_ref_by(&BlockId::EMPTY, 1),
            _ => store.dec_ref_recursive(&BlockId::EMPTY),
        }
        assert_eq!(store.get_ref(&BlockId::EMPTY), 0);
        assert!(store.patterns_empty());
    }
    assert_eq!(store.get_or_create_leaf(8).index(), 1);
}

/// The empty material has a permanent sentinel. Refusing it as a leaf leaves
/// both the raw and canonical paths able to use the only available data slot.
#[test]
fn empty_material_cannot_enter_the_leaf_table() {
    for indexed in [false, true] {
        let mut store = store(1);
        assert!(
            catch_unwind(AssertUnwindSafe(|| {
                if indexed {
                    store.deserialize_leaf(1, 0)
                } else {
                    store.get_or_create_leaf(0)
                }
            }))
            .is_err()
        );
        assert!(store.patterns_empty());
        assert_eq!(store.get_or_create_leaf(5), BlockId::new_leaf(1, 0));
    }
}
