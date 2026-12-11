//! Integer-grid segment and sweep queries.
//!
//! Segment queries sample a line between voxel addresses at uniform steps
//! along its longest axis. They report rounded addresses, so a geometric line
//! can cross additional cells between samples. Axis rays visit adjacent cells.

use crate::{
    HypervoxelError, HypervoxelResult, SparseVoxelGrid, VoxelAddress, VoxelAggregateFacts,
    VoxelCell,
};

/// Deterministic address-space segment trace.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct AddressSegmentTrace {
    /// Segment start address.
    pub start: VoxelAddress,
    /// Segment end address.
    pub end: VoxelAddress,
    /// Addresses visited by the integer-grid segment, including both endpoints.
    pub addresses: Vec<VoxelAddress>,
    /// Whether the segment was traced entirely in exact integer address space.
    pub exact_address_trace_ready: bool,
    /// Whether the trace includes the end address.
    pub reached_end: bool,
}

/// Sparse-grid sweep result along an address-space segment.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SegmentSweepQuery {
    /// Segment trace.
    pub trace: AddressSegmentTrace,
    /// Cells sampled along the trace in the same order as `trace.addresses`.
    pub cells: Vec<VoxelCell>,
    /// Conservative aggregate over sampled cells.
    pub aggregate: VoxelAggregateFacts,
    /// Whether every address-space sample was resolved to a cell value.
    pub exact_sweep_samples_ready: bool,
}

/// Axis-aligned address-space ray.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AddressRay {
    /// Ray start address.
    pub start: VoxelAddress,
    /// Axis index in `0..3`.
    pub axis: usize,
    /// Direction, either `1` or `-1`.
    pub direction: i8,
    /// Maximum number of moves after the start. A zero limit still visits the start.
    pub max_steps: u64,
}

/// Deterministic address-space ray trace.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct AddressRayTrace {
    /// Ray definition.
    pub ray: AddressRay,
    /// Addresses visited, including the start address.
    pub addresses: Vec<VoxelAddress>,
    /// Whether the ray stopped at the grid boundary.
    pub stopped_at_boundary: bool,
    /// Whether the ray stopped because `max_steps` was reached first.
    pub stopped_at_step_limit: bool,
    /// Whether the trace is exact address-space evidence.
    ///
    /// Each move changes one integer coordinate by one.
    pub exact_address_trace_ready: bool,
}

/// Sample a segment between valid addresses at the same depth, including both endpoints.
/// Allocate one address per unit of maximum coordinate displacement plus the start.
/// Round each interpolated displacement to the nearest integer, with ties away
/// from zero relative to the start. Reversing a segment can change the samples at ties.
/// A point segment yields one address. Mismatched depths or invalid endpoints return an error.
pub fn trace_address_segment(
    start: VoxelAddress,
    end: VoxelAddress,
) -> HypervoxelResult<AddressSegmentTrace> {
    if start.depth != end.depth {
        return Err(HypervoxelError::MismatchedAddressDepth {
            left: start.depth,
            right: end.depth,
        });
    }

    VoxelAddress::new(start.depth, start.xyz)?;
    VoxelAddress::new(end.depth, end.xyz)?;

    let delta = [
        end.xyz[0] as i128 - start.xyz[0] as i128,
        end.xyz[1] as i128 - start.xyz[1] as i128,
        end.xyz[2] as i128 - start.xyz[2] as i128,
    ];
    let steps = delta.iter().map(|v| v.unsigned_abs()).max().unwrap_or(0) as u64;
    let mut addresses = Vec::with_capacity(steps as usize + 1);
    if steps == 0 {
        addresses.push(start);
    } else {
        for step in 0..=steps {
            let xyz = [
                rounded_step(start.xyz[0], delta[0], step, steps)?,
                rounded_step(start.xyz[1], delta[1], step, steps)?,
                rounded_step(start.xyz[2], delta[2], step, steps)?,
            ];
            let address = VoxelAddress::new(start.depth, xyz)?;
            if addresses.last().copied() != Some(address) {
                addresses.push(address);
            }
        }
    }

    Ok(AddressSegmentTrace {
        start,
        end,
        addresses,
        exact_address_trace_ready: true,
        reached_end: true,
    })
}

/// Read each sampled address in order and aggregate the returned cells.
/// Absent entries supply the sparse grid’s empty value. Propagate trace and grid errors.
pub fn sweep_address_segment(
    grid: &SparseVoxelGrid,
    start: VoxelAddress,
    end: VoxelAddress,
) -> HypervoxelResult<SegmentSweepQuery> {
    let trace = trace_address_segment(start, end)?;
    let cells = trace
        .addresses
        .iter()
        .map(|address| grid.get(*address))
        .collect::<HypervoxelResult<Vec<_>>>()?;
    let aggregate = VoxelAggregateFacts::from_cells(cells.iter());
    Ok(SegmentSweepQuery {
        trace,
        cells,
        aggregate,
        exact_sweep_samples_ready: true,
    })
}

/// Traces an axis-aligned address-space ray until boundary or step limit.
///
/// An invalid axis or direction returns [`HypervoxelError::AddressOverflow`].
/// Reaching the boundary on the last allowed step records a boundary stop.
///
/// This is an integer-grid query helper, not continuous ray casting. Exact
/// shape/ray predicates belong in the geometry crates; this function provides
/// deterministic voxel-address traces for process fixtures and broad-phase
/// queries while keeping combinatorial grid facts separate from metric
/// geometry.
pub fn trace_address_ray(ray: AddressRay) -> HypervoxelResult<AddressRayTrace> {
    if ray.axis >= 3 || !matches!(ray.direction, -1 | 1) {
        return Err(HypervoxelError::AddressOverflow);
    }
    let start = VoxelAddress::new(ray.start.depth, ray.start.xyz)?;
    let cells = 1_u64 << start.depth;
    let cells_to_boundary = if ray.direction < 0 {
        start.xyz[ray.axis] + 1
    } else {
        cells - start.xyz[ray.axis]
    };
    let visited_capacity = ray.max_steps.saturating_add(1).min(cells_to_boundary) as usize;
    let mut addresses = Vec::with_capacity(visited_capacity);
    let mut current = start;
    let mut stopped_at_boundary = false;
    let mut stopped_at_step_limit = false;
    for step in 0..=ray.max_steps {
        addresses.push(current);
        let mut xyz = current.xyz;
        match ray.direction {
            -1 if xyz[ray.axis] == 0 => {
                stopped_at_boundary = true;
                break;
            }
            -1 => xyz[ray.axis] -= 1,
            1 if xyz[ray.axis] + 1 >= cells => {
                stopped_at_boundary = true;
                break;
            }
            1 => xyz[ray.axis] += 1,
            _ => unreachable!("direction validated above"),
        }
        if step == ray.max_steps {
            stopped_at_step_limit = true;
            break;
        }
        current = VoxelAddress::new(current.depth, xyz)?;
    }
    Ok(AddressRayTrace {
        ray,
        addresses,
        stopped_at_boundary,
        stopped_at_step_limit,
        exact_address_trace_ready: true,
    })
}

/// Round the signed displacement at `step / steps` and add it to the starting coordinate.
/// Halfway displacements round away from zero. The caller supplies a positive step count. Products and output conversion are checked.
fn rounded_step(start: u64, delta: i128, step: u64, steps: u64) -> HypervoxelResult<u64> {
    let numerator = delta
        .checked_mul(step as i128)
        .ok_or(HypervoxelError::AddressOverflow)?;
    let half = (steps / 2) as i128;
    let offset = if numerator >= 0 {
        (numerator + half) / steps as i128
    } else {
        (numerator - half) / steps as i128
    };
    let value = start as i128 + offset;
    u64::try_from(value).map_err(|_| HypervoxelError::AddressOverflow)
}
