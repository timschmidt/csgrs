//! Octree arity, implementation limits and fingerprint domains of the shared node store.

use crate::BlockId;

use super::Children;

/// Exclusive tree-depth limit used by the traversal stack and depth constructors.
pub const MAX_ALLOWED_DEPTH: usize = 7;
/// Eight octants per branch, one for each combination of axis bits.
pub const MAX_CHILDREN: usize = 8;
/// Fingerprint prefix for a single voxel value.
pub const NODE_TYPE_LEAF: u8 = 0;
/// Fingerprint prefix for a node defined by its children.
pub const NODE_TYPE_BRANCH: u8 = 1;

/// Select the branch interning table.
pub const PATTERNS_TYPE_BRANCH: usize = 0;
/// Select the material leaf interning table.
pub const PATTERNS_TYPE_LEAF: usize = 1;

/// Byte hashed for each absent octant of the canonical empty branch.
pub const CHILD_ABSENT: u8 = 0;

/// Maximum initial queue reservation when releasing roots. Larger frontiers grow on demand.
pub const PREALLOCATED_STACK_SIZE: usize = 32768;

/// Eight absent child handles used when assembling an empty branch.
pub const EMPTY_CHILD: Children = [const { BlockId::EMPTY }; MAX_CHILDREN];
