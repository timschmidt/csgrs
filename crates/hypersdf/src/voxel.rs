//! Exact voxel-grid classification for `hypervoxel` consumers.

use core::cmp::Ordering;

use hyperlimit::{Point3, PredicateOutcome};
use hyperreal::Real;

use crate::policy::compare_reals_for_construction;
use crate::status::{SdfCellClassificationReport, SdfCellLocation};

/// Length unit declared for a voxel grid.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SdfVoxelLengthUnit {
    /// Coordinates have no declared physical unit.
    Unitless,
    /// Coordinate lengths are in meters.
    Meter,
    /// Coordinate lengths are in millimeters.
    Millimeter,
    /// Coordinate lengths are in micrometers.
    Micrometer,
    /// Coordinate lengths are in nanometers.
    Nanometer,
}

/// Exact axis-aligned voxel-cell grid requested from an SDF.
#[derive(Clone, Debug, PartialEq)]
pub struct SdfVoxelCellGrid {
    /// Lower corner of cell [0, 0, 0] in field coordinates.
    pub origin: Point3,
    /// Exact cell pitch on each axis. Classification requires strictly positive pitches.
    pub step: Point3,
    /// Numbers of cells along x, y and z.
    pub dimensions: [u32; 3],
    /// Unit label shared by the origin and pitches.
    pub units: SdfVoxelLengthUnit,
}

impl SdfVoxelCellGrid {
    /// Retain the supplied frame as unitless. Classification validates counts and pitches.
    pub const fn new(origin: Point3, step: Point3, dimensions: [u32; 3]) -> Self {
        Self {
            origin,
            step,
            dimensions,
            units: SdfVoxelLengthUnit::Unitless,
        }
    }

    /// Set the unit label without rescaling any coordinates.
    pub const fn with_units(mut self, units: SdfVoxelLengthUnit) -> Self {
        self.units = units;
        self
    }

    /// Compute the number of cells, rejecting zero dimensions or host index overflow.
    pub fn cell_count(&self) -> Result<usize, SdfVoxelGridError> {
        if self.dimensions.contains(&0) {
            return Err(SdfVoxelGridError::EmptyDimension);
        }
        let count = self
            .dimensions
            .iter()
            .try_fold(1_u64, |acc, dimension| {
                acc.checked_mul(u64::from(*dimension))
            })
            .ok_or(SdfVoxelGridError::TooManyCells)?;
        usize::try_from(count).map_err(|_| SdfVoxelGridError::TooManyCells)
    }

    /// Require a strict positive sign on each pitch, reporting the first failing axis.
    pub fn validate_positive_step(&self) -> Result<(), SdfVoxelGridError> {
        validate_positive(&self.step.x, 0)?;
        validate_positive(&self.step.y, 1)?;
        validate_positive(&self.step.z, 2)
    }

    /// Return log2 of the side count for a cubic power-of-two grid, including depth zero.
    pub fn hypervoxel_depth(&self) -> Option<u8> {
        let [nx, ny, nz] = self.dimensions;
        if nx != ny || nx != nz || !nx.is_power_of_two() {
            return None;
        }
        u8::try_from(nx.trailing_zeros()).ok()
    }

    /// Enumerate the rectangular grid with x changing fastest.
    fn indices(&self) -> impl Iterator<Item = [u32; 3]> {
        let [nx, ny, nz] = self.dimensions;
        (0..nz).flat_map(move |z| (0..ny).flat_map(move |y| (0..nx).map(move |x| [x, y, z])))
    }

    /// Construct the two exact opposite corners for an in-range cell index.
    fn cell_bounds(&self, x: u32, y: u32, z: u32) -> (Point3, Point3) {
        let min = Point3::new(
            &self.origin.x + &(&self.step.x * &Real::from(x)),
            &self.origin.y + &(&self.step.y * &Real::from(y)),
            &self.origin.z + &(&self.step.z * &Real::from(z)),
        );
        let max = Point3::new(
            &self.origin.x + &(&self.step.x * &Real::from(x + 1)),
            &self.origin.y + &(&self.step.y * &Real::from(y + 1)),
            &self.origin.z + &(&self.step.z * &Real::from(z + 1)),
        );
        (min, max)
    }
}

/// Frame validation or output allocation failure during voxel classification.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SdfVoxelGridError {
    /// At least one axis has no cells.
    EmptyDimension,
    /// The grid count overflows host indexing or its row buffer cannot be reserved.
    TooManyCells,
    /// A pitch was proved zero or negative.
    NonPositiveStep {
        /// Failing coordinate, numbered x = 0 through z = 2.
        axis: usize,
    },
    /// The strict comparison could not decide the pitch sign.
    UnknownStepSign {
        /// Failing coordinate, numbered x = 0 through z = 2.
        axis: usize,
    },
}

/// Conservative occupancy label exported toward voxel storage.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SdfVoxelOccupancy {
    /// The cell classification is certified outside.
    Empty,
    /// The cell classification is certified inside.
    Filled,
    /// The field classifier reported a certified boundary location.
    Boundary,
    /// The cell lacks a certified occupancy classification.
    Unknown,
}

impl SdfVoxelOccupancy {
    /// Map a location label to occupancy. The caller must qualify decided labels
    /// with the source report before publishing them as certified.
    pub const fn from_cell_location(location: SdfCellLocation) -> Self {
        match location {
            SdfCellLocation::ConservativeInside => Self::Filled,
            SdfCellLocation::Boundary => Self::Boundary,
            SdfCellLocation::ConservativeOutside => Self::Empty,
            SdfCellLocation::Unknown => Self::Unknown,
        }
    }
}

/// One classified voxel cell.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SdfVoxelCell {
    /// Cell address relative to the grid origin, in x, y, z order.
    pub index: [u32; 3],
    /// Conservative classification of this cell.
    pub occupancy: SdfVoxelOccupancy,
}

/// Classified cells for one exact grid.
#[derive(Clone, Debug, PartialEq)]
pub struct SdfVoxelBatch {
    /// Coordinate frame and dimensions to which these rows apply.
    pub grid: SdfVoxelCellGrid,
    /// Indexed occupancy records. Classification produces one per cell in x-fast order.
    pub cells: Vec<SdfVoxelCell>,
}

impl SdfVoxelBatch {
    /// Reserve the output and classify one closed cell at a time. Only certified
    /// source decisions can produce a definite occupancy row.
    pub(crate) fn classify(
        grid: SdfVoxelCellGrid,
        mut classify_cell: impl FnMut(&Point3, &Point3) -> SdfCellClassificationReport,
    ) -> Result<Self, SdfVoxelGridError> {
        let count = grid.cell_count()?;
        grid.validate_positive_step()?;
        let mut cells = Vec::new();
        cells
            .try_reserve_exact(count)
            .map_err(|_| SdfVoxelGridError::TooManyCells)?;
        for index @ [x, y, z] in grid.indices() {
            let (min, max) = grid.cell_bounds(x, y, z);
            let report = classify_cell(&min, &max);
            let occupancy = if report.evidence.is_certified() {
                SdfVoxelOccupancy::from_cell_location(report.location)
            } else {
                SdfVoxelOccupancy::Unknown
            };
            cells.push(SdfVoxelCell { index, occupancy });
        }
        Ok(Self { grid, cells })
    }

    /// Check that every index is in range and occurs exactly once. The original
    /// x-fast order needs no temporary storage. Shuffled rows use a visited
    /// flag per cell. Occupancy certainty is independent of spatial coverage.
    pub fn is_complete(&self) -> bool {
        if self.grid.cell_count().ok() != Some(self.cells.len()) {
            return false;
        }
        if self
            .cells
            .iter()
            .map(|cell| cell.index)
            .eq(self.grid.indices())
        {
            return true;
        }
        let [nx, ny, nz] = self.grid.dimensions;
        let mut visited = vec![false; self.cells.len()];
        self.cells.iter().all(|cell| {
            let [x, y, z] = cell.index;
            if x >= nx || y >= ny || z >= nz {
                return false;
            }
            let index = (z as usize * ny as usize + y as usize) * nx as usize + x as usize;
            !core::mem::replace(&mut visited[index], true)
        })
    }

    /// Return whether any stored row lacks definite occupancy.
    pub fn has_unknown(&self) -> bool {
        self.cells
            .iter()
            .any(|cell| cell.occupancy == SdfVoxelOccupancy::Unknown)
    }
}

/// Admit a single pitch under strict comparison, retaining the failing axis.
fn validate_positive(value: &Real, axis: usize) -> Result<(), SdfVoxelGridError> {
    match compare_reals_for_construction(value, &Real::zero()) {
        PredicateOutcome::Decided {
            value: Ordering::Greater,
            ..
        } => Ok(()),
        PredicateOutcome::Decided { .. } => Err(SdfVoxelGridError::NonPositiveStep { axis }),
        PredicateOutcome::Unknown { .. } => Err(SdfVoxelGridError::UnknownStepSign { axis }),
    }
}

/// Evidence qualification at the cell-to-occupancy boundary.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::status::{SdfEvidenceStatus, SdfMetricStatus};
    use hyperlimit::{Certainty, Escalation};

    /// The same inside label yields unknown or filled according to its source certainty.
    #[test]
    fn approximate_cell_evidence_never_becomes_definite_occupancy() {
        let grid = SdfVoxelCellGrid::new(
            Point3::new(Real::zero(), Real::zero(), Real::zero()),
            Point3::new(Real::one(), Real::one(), Real::one()),
            [1, 1, 1],
        );
        let report = SdfCellClassificationReport {
            min: Point3::new(Real::zero(), Real::zero(), Real::zero()),
            max: Point3::new(Real::one(), Real::one(), Real::one()),
            location: SdfCellLocation::ConservativeInside,
            metric_status: SdfMetricStatus::SignEquivalent,
            evidence: SdfEvidenceStatus::Approximate {
                stage: Escalation::Refined,
            },
        };
        let batch = SdfVoxelBatch::classify(grid.clone(), |_, _| report.clone()).unwrap();
        assert_eq!(batch.cells[0].occupancy, SdfVoxelOccupancy::Unknown);

        let report = SdfCellClassificationReport {
            min: Point3::new(Real::zero(), Real::zero(), Real::zero()),
            max: Point3::new(Real::one(), Real::one(), Real::one()),
            location: SdfCellLocation::ConservativeInside,
            metric_status: SdfMetricStatus::SignEquivalent,
            evidence: SdfEvidenceStatus::Certified {
                certainty: Certainty::Exact,
                stage: Escalation::Exact,
            },
        };
        let batch = SdfVoxelBatch::classify(grid, |_, _| report.clone()).unwrap();
        assert_eq!(batch.cells[0].occupancy, SdfVoxelOccupancy::Filled);
    }
}
