//! Exact voxel addresses and cell bounds.

use hyperreal::{Rational, Real};

use crate::{GridFrame, HypervoxelError, HypervoxelResult};

/// Integer address of a voxel cell at a specific depth.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct VoxelAddress {
    /// Depth of this address. Depth zero is the root cell.
    pub depth: u8,
    /// Integer coordinates at `depth`.
    pub xyz: [u64; 3],
}

impl VoxelAddress {
    /// Creates an address after checking it lies inside the complete tree.
    pub fn new(depth: u8, xyz: [u64; 3]) -> HypervoxelResult<Self> {
        if depth > crate::frame::MAX_ADDRESS_DEPTH {
            return Err(HypervoxelError::DepthTooLarge {
                depth: usize::from(depth),
                max_supported: crate::frame::MAX_ADDRESS_DEPTH,
            });
        }
        let cells = 1_u64 << depth;
        if xyz.iter().any(|&v| v >= cells) {
            return Err(HypervoxelError::AddressOverflow);
        }
        Ok(Self { depth, xyz })
    }

    /// Return the single cell at depth zero.
    pub fn root() -> Self {
        Self {
            depth: 0,
            xyz: [0, 0, 0],
        }
    }

    /// Validate the child index and parent, then append its three octant bits.
    /// Descending below the maximum address depth returns a depth error.
    pub fn child(self, child_index: u8) -> HypervoxelResult<Self> {
        if child_index >= 8 {
            return Err(HypervoxelError::InvalidChildIndex(child_index));
        }
        Self::new(self.depth, self.xyz)?;
        let x = (child_index & 0b001) as u64;
        let y = ((child_index & 0b010) >> 1) as u64;
        let z = ((child_index & 0b100) >> 2) as u64;
        Self::new(
            self.depth + 1,
            [
                self.xyz[0] * 2 + x,
                self.xyz[1] * 2 + y,
                self.xyz[2] * 2 + z,
            ],
        )
    }

    /// Returns the parent address, if this is not the root.
    pub fn parent(self) -> Option<Self> {
        (self.depth > 0).then(|| Self {
            depth: self.depth - 1,
            xyz: [self.xyz[0] / 2, self.xyz[1] / 2, self.xyz[2] / 2],
        })
    }

    /// Returns this address as a Morton/Z-order code at its own depth.
    ///
    /// Morton ordering is a storage key, not a geometric predicate. It is
    /// exposed here because SVO-DAG interning and chunk paging need a stable
    /// exact integer path code. Metric coordinates remain in [`Real`] cell
    /// bounds instead of being conflated with this layout code.
    pub fn morton_code(self) -> u64 {
        spread_morton_bits(self.xyz[0])
            | (spread_morton_bits(self.xyz[1]) << 1)
            | (spread_morton_bits(self.xyz[2]) << 2)
    }

    /// Decode the low `3 * depth` Morton bits, ignoring higher bits. Excess depth is rejected.
    pub fn from_morton_code(depth: u8, code: u64) -> HypervoxelResult<Self> {
        if depth > crate::frame::MAX_ADDRESS_DEPTH {
            return Self::new(depth, [0; 3]);
        }
        let used_bits = u32::from(depth) * 3;
        let code = code & ((1_u64 << used_bits) - 1);
        Self::new(
            depth,
            [
                compact_morton_bits(code),
                compact_morton_bits(code >> 1),
                compact_morton_bits(code >> 2),
            ],
        )
    }

    /// Validate the depth and coordinates, then return one octant per level,
    /// starting at the root. Within an octant, x, y and z use bits 0, 1 and 2.
    pub fn child_path(self) -> HypervoxelResult<Vec<u8>> {
        Self::new(self.depth, self.xyz)?;
        Ok((0..self.depth)
            .rev()
            .map(|level| {
                let x = ((self.xyz[0] >> level) & 1) as u8;
                let y = ((self.xyz[1] >> level) & 1) as u8;
                let z = ((self.xyz[2] >> level) & 1) as u8;
                x | (y << 1) | (z << 2)
            })
            .collect())
    }

    /// Reject an excessive path length before decoding. Otherwise append each
    /// octant in root-to-leaf order, rejecting the first index above seven.
    pub fn from_child_path(path: &[u8]) -> HypervoxelResult<Self> {
        if path.len() > usize::from(crate::frame::MAX_ADDRESS_DEPTH) {
            return Err(HypervoxelError::DepthTooLarge {
                depth: path.len(),
                max_supported: crate::frame::MAX_ADDRESS_DEPTH,
            });
        }
        let mut address = Self::root();
        for &child in path {
            address = address.child(child)?;
        }
        Ok(address)
    }

    /// Check the frame depth before validating all coordinates at the address's own level.
    pub(crate) fn validate_in_frame(self, frame: &GridFrame) -> HypervoxelResult<()> {
        if self.depth > frame.depth() {
            return Err(HypervoxelError::DepthOutsideFrame {
                depth: self.depth,
                frame_depth: frame.depth(),
            });
        }
        Self::new(self.depth, self.xyz).map(|_| ())
    }

    /// Compute the closed metric bounds of an in-frame cell at its own level.
    /// Reject excessive depth or coordinates outside that level before scaling.
    pub fn bounds(self, frame: &GridFrame) -> HypervoxelResult<CellBounds> {
        self.validate_in_frame(frame)?;
        let span = 1_u64 << (frame.depth() - self.depth);
        let mut min = frame.origin().clone();
        let mut max = frame.origin().clone();

        for axis in 0..3 {
            let fine_min = self.xyz[axis]
                .checked_mul(span)
                .ok_or(HypervoxelError::AddressOverflow)?;
            let fine_max = fine_min
                .checked_add(span)
                .ok_or(HypervoxelError::AddressOverflow)?;
            min[axis] = min[axis].clone() + frame.pitch(axis).clone() * Real::from(fine_min);
            max[axis] = max[axis].clone() + frame.pitch(axis).clone() * Real::from(fine_max);
        }

        Ok(CellBounds { min, max })
    }
}

/// Spread the low 21 coordinate bits into every third bit of a Morton word.
#[inline]
fn spread_morton_bits(mut value: u64) -> u64 {
    value &= 0x1f_ffff;
    value = (value | value << 32) & 0x001f_0000_0000_ffff;
    value = (value | value << 16) & 0x001f_0000_ff00_00ff;
    value = (value | value << 8) & 0x100f_00f0_0f00_f00f;
    value = (value | value << 4) & 0x10c3_0c30_c30c_30c3;
    (value | value << 2) & 0x1249_2492_4924_9249
}

/// Gather the 21 bits in Morton positions 0, 3, …, 60 into one coordinate.
#[inline]
fn compact_morton_bits(mut value: u64) -> u64 {
    value &= 0x1249_2492_4924_9249;
    value = (value ^ value >> 2) & 0x10c3_0c30_c30c_30c3;
    value = (value ^ value >> 4) & 0x100f_00f0_0f00_f00f;
    value = (value ^ value >> 8) & 0x001f_0000_ff00_00ff;
    value = (value ^ value >> 16) & 0x001f_0000_0000_ffff;
    (value ^ value >> 32) & 0x1f_ffff
}

/// Exact axis-aligned bounds of a voxel cell.
#[derive(Clone, Debug, PartialEq)]
pub struct CellBounds {
    /// Minimum exact corner.
    pub min: [Real; 3],
    /// Maximum exact corner.
    pub max: [Real; 3],
}

impl CellBounds {
    /// Returns the exact extent along one axis.
    ///
    /// # Panics
    ///
    /// Panics if `axis` is outside `0..3`.
    pub fn extent(&self, axis: usize) -> Real {
        self.max[axis].clone() - self.min[axis].clone()
    }

    /// Returns the exact center point.
    ///
    /// Center points are exact views over the grid frame. Rendering adapters may
    /// lower them to primitive floats, but that lowering is a lossy export edge
    /// rather than a topology predicate.
    pub fn center(&self) -> [Real; 3] {
        let half: Real = Rational::fraction(1, 2)
            .expect("positive literal denominator")
            .into();
        [
            (&self.min[0] + &self.max[0]) * &half,
            (&self.min[1] + &self.max[1]) * &half,
            (&self.min[2] + &self.max[2]) * &half,
        ]
    }

    /// Returns the eight exact corners in octant order.
    pub fn corners(&self) -> [[Real; 3]; 8] {
        [
            [
                self.min[0].clone(),
                self.min[1].clone(),
                self.min[2].clone(),
            ],
            [
                self.max[0].clone(),
                self.min[1].clone(),
                self.min[2].clone(),
            ],
            [
                self.min[0].clone(),
                self.max[1].clone(),
                self.min[2].clone(),
            ],
            [
                self.max[0].clone(),
                self.max[1].clone(),
                self.min[2].clone(),
            ],
            [
                self.min[0].clone(),
                self.min[1].clone(),
                self.max[2].clone(),
            ],
            [
                self.max[0].clone(),
                self.min[1].clone(),
                self.max[2].clone(),
            ],
            [
                self.min[0].clone(),
                self.max[1].clone(),
                self.max[2].clone(),
            ],
            [
                self.max[0].clone(),
                self.max[1].clone(),
                self.max[2].clone(),
            ],
        ]
    }
}
