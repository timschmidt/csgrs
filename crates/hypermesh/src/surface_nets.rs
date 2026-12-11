//! Native-real Surface Nets over regular sampled scalar grids.
//!
//! This module constructs [`TriangleMesh`] coordinates directly from
//! [`hyperreal::Real`](crate::Real) samples. It therefore avoids a primitive
//! floating-point construction boundary, but it does not certify that a finite
//! sample grid captures the topology of the underlying continuous field. The
//! returned coordinates represent the sampled proposal. Its connectivity and
//! winding depend on the signs and comparisons consumed under the chosen policy.

use std::cmp::Ordering;
use std::error::Error;
use std::fmt;

use hyperlattice::{Point3, Real, Vector3};
use hyperlimit::{Certainty, PredicateOutcome, PredicatePolicy, Sign, TriangleDegeneracy};

use crate::HypermeshError;
use crate::context::{DecisionContext, MeshContext, MeshOutcome};
use crate::error::{reserve_more, reserved};
use crate::mesh::{Triangle, TriangleMesh};

/// Vacant entry in the table mapping a cell’s lower sample index to its single mesh vertex.
const NO_VERTEX: usize = usize::MAX;

/// Local corner offsets. The three low bits of each row index encode X, Y and Z.
const CUBE_CORNERS: [[u32; 3]; 8] = [
    [0, 0, 0],
    [1, 0, 0],
    [0, 1, 0],
    [1, 1, 0],
    [0, 0, 1],
    [1, 0, 1],
    [0, 1, 1],
    [1, 1, 1],
];

/// The twelve unit grid edges as corner pairs. This order fixes the sum order for the cell mean.
const CUBE_EDGES: [[usize; 2]; 12] = [
    [0b000, 0b001],
    [0b000, 0b010],
    [0b000, 0b100],
    [0b001, 0b011],
    [0b001, 0b101],
    [0b010, 0b011],
    [0b010, 0b110],
    [0b011, 0b111],
    [0b100, 0b101],
    [0b100, 0b110],
    [0b101, 0b111],
    [0b110, 0b111],
];

/// Borrowed regular scalar grid consumed by [`surface_nets`].
///
/// Samples use x-fast, then y, then z ordering. `origin` is sample `[0, 0, 0]`
/// and `step` is the exact world-space displacement for one grid index on each
/// axis. Values below zero are inside; exact zero follows the non-negative side
/// of the deterministic Surface Nets ownership rule.
#[derive(Clone, Copy, Debug)]
pub struct SurfaceNetsGrid<'a> {
    /// Exact world-space point at grid index `[0, 0, 0]`.
    pub origin: &'a Point3,
    /// Signed world displacement per index along X, Y and Z. Descending axes
    /// are supported. A zero step collapses that coordinate.
    pub step: &'a Vector3,
    /// Sample dimensions `[x, y, z]`; every dimension must be at least two.
    pub dimensions: [u32; 3],
    /// Shifted scalar values in x-fast, y-then-z order.
    pub values: &'a [Real],
}

impl<'a> SurfaceNetsGrid<'a> {
    /// Bundle the borrowed samples and placement without reading them. The
    /// extraction entry points validate dimensions and length before indexing.
    pub const fn new(
        origin: &'a Point3,
        step: &'a Vector3,
        dimensions: [u32; 3],
        values: &'a [Real],
    ) -> Self {
        Self {
            origin,
            step,
            dimensions,
            values,
        }
    }
}

/// Native-real Surface Nets construction result.
#[derive(Clone, Debug, PartialEq)]
pub struct SurfaceNetsOutput {
    /// One position per active cell, including cells with no emitted faces.
    /// Construction evidence records sampling and the weakest consumed predicate.
    pub mesh: TriangleMesh,
    /// Number of sample cells containing both inside and non-inside corners.
    pub active_cell_count: usize,
}

/// Failure reported while constructing a native-real Surface Nets proposal.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum SurfaceNetsError {
    /// Every grid dimension must contain at least two sample points.
    GridTooSmall {
        /// Rejected dimensions.
        dimensions: [u32; 3],
    },
    /// The declared grid point count overflowed the host address space.
    SampleCountOverflow {
        /// Rejected dimensions.
        dimensions: [u32; 3],
    },
    /// The value slice did not match the declared grid point count.
    SampleCountMismatch {
        /// Required number of values.
        expected: usize,
        /// Supplied number of values.
        actual: usize,
    },
    /// A sample sign could not be decided under the selected policy.
    UnknownSampleSign {
        /// Linear sample index.
        sample_index: usize,
    },
    /// An active cell edge could not produce its affine crossing parameter.
    EdgeInterpolation {
        /// Lower grid corner of the active cell.
        cell: [u32; 3],
        /// X-fast sample indices of the edge endpoints, in interpolation order.
        samples: [usize; 2],
        /// Native arithmetic failure from dividing by the sample difference.
        source: hyperreal::Problem,
    },
    /// The affine zero selected by qualified endpoint signs lies outside the closed edge.
    CrossingOutsideEdge {
        /// Lower grid corner of the cell containing the edge.
        cell: [u32; 3],
        /// X-fast sample indices of the edge endpoints in interpolation order.
        samples: [usize; 2],
    },
    /// A required grid, active-cell or output table could not grow.
    BufferStorage(
        /// Table-specific size or allocator diagnostic.
        HypermeshError,
    ),
    /// The active cell’s crossing points could not supply a centroid.
    VertexConstructionFailed {
        /// Grid cell whose proposal vertex failed.
        cell: [u32; 3],
    },
    /// A crossing edge did not find all four incident active-cell vertices.
    MissingIncidentVertex {
        /// Linear cell-corner index used for the missing lookup.
        sample_index: usize,
    },
    /// A construction predicate could not be decided under the selected policy.
    PredicateUndecided {
        /// Construction stage requiring the decision.
        operation: &'static str,
    },
    /// Surface Nets generated a geometrically degenerate triangle.
    DegenerateTriangle {
        /// Triangle ordinal in construction order.
        triangle_index: usize,
    },
}

impl fmt::Display for SurfaceNetsError {
    /// Describe the failed stage with its grid location or native cause when available.
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::GridTooSmall { dimensions } => write!(
                formatter,
                "Surface Nets grid dimensions must each be at least two; got {dimensions:?}"
            ),
            Self::SampleCountOverflow { dimensions } => write!(
                formatter,
                "Surface Nets grid point count overflows the host address space for {dimensions:?}"
            ),
            Self::SampleCountMismatch { expected, actual } => write!(
                formatter,
                "Surface Nets grid requires {expected} samples but received {actual}"
            ),
            Self::UnknownSampleSign { sample_index } => write!(
                formatter,
                "Surface Nets sample {sample_index} has no policy-authorized sign"
            ),
            Self::EdgeInterpolation {
                cell,
                samples,
                source,
            } => write!(
                formatter,
                "Surface Nets cell {cell:?} edge {samples:?} interpolation failed: {source}"
            ),
            Self::CrossingOutsideEdge { cell, samples } => write!(
                formatter,
                "Surface Nets cell {cell:?} has an affine zero outside edge {samples:?}"
            ),
            Self::BufferStorage(source) => {
                write!(formatter, "Surface Nets storage failed: {source}")
            }
            Self::VertexConstructionFailed { cell } => write!(
                formatter,
                "Surface Nets could not construct a proposal vertex for cell {cell:?}"
            ),
            Self::MissingIncidentVertex { sample_index } => write!(
                formatter,
                "Surface Nets crossing edge is missing incident cell vertex {sample_index}"
            ),
            Self::PredicateUndecided { operation } => {
                write!(
                    formatter,
                    "Surface Nets predicate was undecided during {operation}"
                )
            }
            Self::DegenerateTriangle { triangle_index } => write!(
                formatter,
                "Surface Nets generated degenerate triangle {triangle_index}"
            ),
        }
    }
}

impl Error for SurfaceNetsError {
    /// Expose the originating scalar or table reservation diagnostic.
    fn source(&self) -> Option<&(dyn Error + 'static)> {
        match self {
            Self::EdgeInterpolation { source, .. } => Some(source),
            Self::BufferStorage(source) => Some(source),
            _ => None,
        }
    }
}

/// Cell with both negative and non-negative classified samples and one retained vertex.
#[derive(Clone, Copy, Debug)]
struct ActiveCell {
    /// Lower corner in grid coordinates.
    index: [u32; 3],
    /// X-fast sample index of that corner, used to reach adjacent cells by stride.
    sample_index: usize,
}

/// Sample membership used for topology and the evidence available for edge interpolation.
#[derive(Clone, Copy)]
enum SampleSide {
    /// A certified negative sample.
    Inside,
    /// A certified positive or zero sample.
    Outside,
    /// Negative membership selected by the terminal policy.
    QualifiedInside,
    /// Positive or zero membership selected by the terminal policy.
    QualifiedOutside,
}

impl SampleSide {
    /// Membership selected for active cells, crossing candidates and winding.
    fn inside(self) -> bool {
        matches!(self, Self::Inside | Self::QualifiedInside)
    }

    /// Whether the raw scalar crossing requires an independent closed-edge check.
    fn qualified(self) -> bool {
        matches!(self, Self::QualifiedInside | Self::QualifiedOutside)
    }
}

/// Operation-local working tables shared by vertex estimation, face assembly and validation.
struct SurfaceNetsBuilder<'a> {
    /// Borrowed source samples and world placement.
    grid: SurfaceNetsGrid<'a>,
    /// One classified side and its local sign qualification per sample.
    sides: Vec<SampleSide>,
    /// Cell means in grid coordinates until face diagonals have been selected, then world positions.
    positions: Vec<Point3>,
    /// Two triangles per emitted crossing quad, in construction order.
    triangles: Vec<Triangle>,
    /// Position index at each active lower corner, with NO_VERTEX at unused samples.
    cell_to_vertex: Vec<usize>,
    /// Mixed cells in X-fast traversal order, parallel to the position rows.
    active_cells: Vec<ActiveCell>,
}

/// Constructs an exact-coordinate Surface Nets proposal over a sampled grid.
///
/// All interpolation, centroid, diagonal-selection, and triangle-degeneracy
/// decisions remain in native `Real` arithmetic. The returned
/// [`MeshOutcome::certainty`] describes only predicates consumed while building
/// the sampled proposal; it is not a certificate that the sample grid captures
/// the continuous field's topology.
///
/// A crossing along an axis omits its quad in that axis's final cell layer.
/// Its four incident cells must also exist along the two transverse axes.
/// Quad diagonals use squared distances in grid coordinates before applying
/// grid spacing. For an invertible placement, winding follows the negative to
/// non-negative transition in world coordinates. A singular placement retains
/// grid traversal for surviving faces and rejects degenerate triangles.
/// With certified endpoint signs, opposite membership bounds the affine crossing
/// to its edge. If either sign used a terminal approximation, the raw parameter
/// must independently pass a certified closed-edge check before contributing
/// to a cell mean. An exterior zero or an unresolved bound fails extraction.
/// Required table reservations return typed errors. Scalar arithmetic and
/// immutable mesh publication allocate separately. There
/// is no total-work or byte budget. Callers requiring a closed solid must
/// provide padding that keeps the level set away from the
/// sample-grid boundary or validate and reject the open result downstream.
pub fn surface_nets(
    context: &MeshContext,
    grid: SurfaceNetsGrid<'_>,
) -> Result<MeshOutcome<SurfaceNetsOutput>, SurfaceNetsError> {
    surface_nets_impl(context, grid, false)
}

/// Constructs a Surface Nets proposal for a standalone sampled grid.
///
/// Unlike [`surface_nets`]'s chunk ownership convention, this includes faces in
/// the final cell layer whenever all four incident cells are present. It does
/// not cap the grid boundary: validate required closed topology separately.
/// Numerical certainty describes the sampled proposal, not the continuous field.
pub fn surface_nets_standalone(
    context: &MeshContext,
    grid: SurfaceNetsGrid<'_>,
) -> Result<MeshOutcome<SurfaceNetsOutput>, SurfaceNetsError> {
    surface_nets_impl(context, grid, true)
}

/// Validate and sample signs once, then construct and check the complete mesh.
/// Publish vertices, faces and sampling evidence only after validation and orientation.
fn surface_nets_impl(
    context: &MeshContext,
    grid: SurfaceNetsGrid<'_>,
    include_final_layer: bool,
) -> Result<MeshOutcome<SurfaceNetsOutput>, SurfaceNetsError> {
    validate_grid(&grid)?;
    let decisions = DecisionContext::new(context);
    let sides = classify_samples(&decisions, grid.values)?;
    let mut cell_to_vertex = reserved(grid.values.len(), "Surface Nets cell index")
        .map_err(SurfaceNetsError::BufferStorage)?;
    cell_to_vertex.resize(grid.values.len(), NO_VERTEX);
    let mut builder = SurfaceNetsBuilder {
        grid,
        sides,
        positions: Vec::new(),
        triangles: Vec::new(),
        cell_to_vertex,
        active_cells: Vec::new(),
    };
    builder.estimate_vertices(decisions.policy())?;
    builder.build_faces(&decisions, include_final_layer)?;
    builder.transform_positions_to_world();
    builder.validate_triangles(&decisions)?;
    builder.orient_world_faces(&decisions)?;
    let active_cell_count = builder.active_cells.len();
    let mesh = TriangleMesh::from_construction(
        builder.positions,
        builder.triangles,
        crate::ConstructionEvidence::DECLARED_COORDINATES
            .with_sampling()
            .with_predicate_certainty(decisions.certainty()),
    );
    Ok(decisions.finish(SurfaceNetsOutput {
        mesh,
        active_cell_count,
    }))
}

/// Require at least two samples on every axis and an addressable product equal
/// to the supplied slice length. Signed world spacing is handled during placement.
fn validate_grid(grid: &SurfaceNetsGrid<'_>) -> Result<(), SurfaceNetsError> {
    if grid.dimensions.iter().any(|dimension| *dimension < 2) {
        return Err(SurfaceNetsError::GridTooSmall {
            dimensions: grid.dimensions,
        });
    }
    let expected = grid
        .dimensions
        .iter()
        .try_fold(1_usize, |count, dimension| {
            count.checked_mul(*dimension as usize)
        })
        .ok_or(SurfaceNetsError::SampleCountOverflow {
            dimensions: grid.dimensions,
        })?;
    if expected != grid.values.len() {
        return Err(SurfaceNetsError::SampleCountMismatch {
            expected,
            actual: grid.values.len(),
        });
    }
    Ok(())
}

/// Classify every shifted sample under the operation policy, retaining terminal
/// qualification. Only Negative is inside. The first unresolved sample reports its index.
fn classify_samples(
    decisions: &DecisionContext,
    values: &[Real],
) -> Result<Vec<SampleSide>, SurfaceNetsError> {
    let mut sides = reserved(values.len(), "Surface Nets sample signs")
        .map_err(SurfaceNetsError::BufferStorage)?;
    for (sample_index, value) in values.iter().enumerate() {
        let outcome = hyperlimit::classify_real_sign(value, decisions.policy());
        let qualified = matches!(
            outcome,
            PredicateOutcome::Decided {
                certainty: Certainty::Approximate,
                ..
            }
        );
        let sign = decisions
            .probe(outcome)
            .ok_or(SurfaceNetsError::UnknownSampleSign { sample_index })?;
        sides.push(match (sign == Sign::Negative, qualified) {
            (true, false) => SampleSide::Inside,
            (false, false) => SampleSide::Outside,
            (true, true) => SampleSide::QualifiedInside,
            (false, true) => SampleSide::QualifiedOutside,
        });
    }
    Ok(sides)
}

impl SurfaceNetsBuilder<'_> {
    /// Visit cells X-fast. For each cell with mixed membership, store one crossing
    /// mean and bind its lower corner to the corresponding position index.
    fn estimate_vertices(&mut self, policy: PredicatePolicy) -> Result<(), SurfaceNetsError> {
        let [nx, ny, nz] = self.grid.dimensions;
        for z in 0..(nz - 1) {
            for y in 0..(ny - 1) {
                for x in 0..(nx - 1) {
                    let cell = [x, y, z];
                    let corner_indices = CUBE_CORNERS.map(|corner| {
                        self.sample_index(x + corner[0], y + corner[1], z + corner[2])
                    });
                    let negative_count = corner_indices
                        .iter()
                        .filter(|index| self.sides[**index].inside())
                        .count();
                    if negative_count == 0 || negative_count == CUBE_CORNERS.len() {
                        continue;
                    }
                    let position = self.cell_vertex(cell, corner_indices, policy)?;
                    let sample_index = self.sample_index(x, y, z);
                    reserve_more(&mut self.positions, 1, "Surface Nets positions")
                        .map_err(SurfaceNetsError::BufferStorage)?;
                    reserve_more(&mut self.active_cells, 1, "Surface Nets active cells")
                        .map_err(SurfaceNetsError::BufferStorage)?;
                    self.cell_to_vertex[sample_index] = self.positions.len();
                    self.positions.push(position);
                    self.active_cells.push(ActiveCell {
                        index: cell,
                        sample_index,
                    });
                }
            }
        }
        Ok(())
    }

    /// Average the affine edge intersections in grid coordinates. Classified
    /// membership chooses edge pairs. The division uses their original scalar values
    /// and can fail even when the policy has chosen different memberships.
    /// Certified opposite memberships already prove the parameter bound.
    /// A qualified pair must independently establish containment before interpolation.
    fn cell_vertex(
        &self,
        cell: [u32; 3],
        corner_indices: [usize; 8],
        policy: PredicatePolicy,
    ) -> Result<Point3, SurfaceNetsError> {
        let mut intersections = reserved(CUBE_EDGES.len(), "Surface Nets cell crossings")
            .map_err(SurfaceNetsError::BufferStorage)?;
        for [first_corner, second_corner] in CUBE_EDGES {
            let first_index = corner_indices[first_corner];
            let second_index = corner_indices[second_corner];
            let first_side = self.sides[first_index];
            let second_side = self.sides[second_index];
            if first_side.inside() == second_side.inside() {
                continue;
            }
            let first_value = &self.grid.values[first_index];
            let second_value = &self.grid.values[second_index];
            let denominator = first_value.clone() - second_value.clone();
            let parameter = (first_value.clone() / denominator).map_err(|source| {
                SurfaceNetsError::EdgeInterpolation {
                    cell,
                    samples: [first_index, second_index],
                    source,
                }
            })?;
            if first_side.qualified() || second_side.qualified() {
                match hyperlimit::real_in_closed_interval(
                    &parameter,
                    &Real::zero(),
                    &Real::one(),
                    policy.certified_only(),
                )
                .value()
                {
                    Some(true) => {}
                    Some(false) => {
                        return Err(SurfaceNetsError::CrossingOutsideEdge {
                            cell,
                            samples: [first_index, second_index],
                        });
                    }
                    None => {
                        return Err(SurfaceNetsError::PredicateUndecided {
                            operation: "closed edge parameter",
                        });
                    }
                }
            }
            let first = grid_corner(cell, CUBE_CORNERS[first_corner]);
            let second = grid_corner(cell, CUBE_CORNERS[second_corner]);
            intersections.push(Vector3::from(first.lerp(&second, &parameter)));
        }
        Vector3::mean(&intersections)
            .map(Point3::from)
            .ok_or(SurfaceNetsError::VertexConstructionFailed { cell })
    }

    /// Visit each active lower corner and test its three forward grid edges.
    /// Emit a quad only when the ownership mode permits all four incident cells.
    fn build_faces(
        &mut self,
        decisions: &DecisionContext,
        include_final_layer: bool,
    ) -> Result<(), SurfaceNetsError> {
        let [nx, ny, nz] = self.grid.dimensions;
        let strides = [1_usize, nx as usize, (nx as usize) * (ny as usize)];
        for active_index in 0..self.active_cells.len() {
            let active = self.active_cells[active_index];
            let [x, y, z] = active.index;
            // Every active cell has its positive-axis sample in this grid,
            // including the last cell. The four incident cells lie behind
            // the edge on the other two axes. Only their lower boundaries
            // need exclusion; reserving a final layer for a neighboring chunk
            // would drop valid faces from this standalone grid.
            if y != 0 && z != 0 && (include_final_layer || x != nx - 2) {
                self.maybe_add_quad(
                    decisions,
                    active.sample_index,
                    strides[0],
                    strides[1],
                    strides[2],
                )?;
            }
            if x != 0 && z != 0 && (include_final_layer || y != ny - 2) {
                self.maybe_add_quad(
                    decisions,
                    active.sample_index,
                    strides[1],
                    strides[2],
                    strides[0],
                )?;
            }
            if x != 0 && y != 0 && (include_final_layer || z != nz - 2) {
                self.maybe_add_quad(
                    decisions,
                    active.sample_index,
                    strides[2],
                    strides[0],
                    strides[1],
                )?;
            }
        }
        Ok(())
    }

    /// Look up the four vertices around a sign change. Split along the strictly
    /// shorter grid-space diagonal, choosing the second diagonal on a tie. Orient
    /// both triangles toward the non-negative endpoint in grid coordinates.
    fn maybe_add_quad(
        &mut self,
        decisions: &DecisionContext,
        first_sample: usize,
        axis_stride: usize,
        second_axis_stride: usize,
        third_axis_stride: usize,
    ) -> Result<(), SurfaceNetsError> {
        let second_sample = first_sample + axis_stride;
        let negative_face = match (
            self.sides[first_sample].inside(),
            self.sides[second_sample].inside(),
        ) {
            (true, false) => false,
            (false, true) => true,
            _ => return Ok(()),
        };
        let cell_samples = [
            first_sample,
            first_sample - second_axis_stride,
            first_sample - third_axis_stride,
            first_sample - second_axis_stride - third_axis_stride,
        ];
        let vertices = cell_samples.map(|sample_index| {
            let vertex = self.cell_to_vertex[sample_index];
            (vertex != NO_VERTEX)
                .then_some(vertex)
                .ok_or(SurfaceNetsError::MissingIncidentVertex { sample_index })
        });
        let [first, second, third, fourth] = vertices;
        let [first, second, third, fourth] = [first?, second?, third?, fourth?];
        let first_diagonal = squared_distance(&self.positions[first], &self.positions[fourth]);
        let second_diagonal = squared_distance(&self.positions[second], &self.positions[third]);
        let first_is_shorter = decisions
            .probe(hyperlimit::compare_reals(
                &first_diagonal,
                &second_diagonal,
                decisions.policy(),
            ))
            .map(|ordering| ordering == Ordering::Less)
            .ok_or(SurfaceNetsError::PredicateUndecided {
                operation: "quad diagonal selection",
            })?;
        let triangles = if first_is_shorter {
            if negative_face {
                [[first, fourth, second], [first, third, fourth]]
            } else {
                [[first, second, fourth], [first, fourth, third]]
            }
        } else if negative_face {
            [[second, third, fourth], [second, first, third]]
        } else {
            [[second, fourth, third], [second, third, first]]
        };
        reserve_more(&mut self.triangles, 2, "Surface Nets triangles")
            .map_err(SurfaceNetsError::BufferStorage)?;
        for [a, b, c] in triangles {
            self.triangles.push(Triangle::new(a, b, c));
        }
        Ok(())
    }

    /// Apply origin plus signed componentwise spacing after every quad uses the grid metric.
    fn transform_positions_to_world(&mut self) {
        for position in &mut self.positions {
            *position = Point3::new(
                self.grid.origin.x.clone() + self.grid.step[0].clone() * position.x.clone(),
                self.grid.origin.y.clone() + self.grid.step[1].clone() * position.y.clone(),
                self.grid.origin.z.clone() + self.grid.step[2].clone() * position.z.clone(),
            );
        }
    }

    /// Check world-space triangle degeneracy under the active policy in output
    /// order. A decided collapse identifies the first affected triangle.
    fn validate_triangles(&self, decisions: &DecisionContext) -> Result<(), SurfaceNetsError> {
        for (triangle_index, triangle) in self.triangles.iter().enumerate() {
            let [first, second, third] = triangle.indices();
            let degeneracy = decisions
                .probe(hyperlimit::classify_triangle3_degeneracy(
                    &self.positions[first],
                    &self.positions[second],
                    &self.positions[third],
                    decisions.policy(),
                ))
                .ok_or(SurfaceNetsError::PredicateUndecided {
                    operation: "triangle degeneracy validation",
                })?;
            if degeneracy == TriangleDegeneracy::Degenerate {
                return Err(SurfaceNetsError::DegenerateTriangle { triangle_index });
            }
        }
        Ok(())
    }

    /// Reverse each triangle when the diagonal grid-to-world map reverses orientation.
    /// A singular map retains the surviving triangles' grid traversal. An empty
    /// face list needs no orientation decision.
    fn orient_world_faces(&mut self, decisions: &DecisionContext) -> Result<(), SurfaceNetsError> {
        if self.triangles.is_empty() {
            return Ok(());
        }
        let step = self.grid.step;
        let determinant = &step[0] * &step[1] * &step[2];
        let sign = decisions
            .probe(hyperlimit::classify_real_sign(
                &determinant,
                decisions.policy(),
            ))
            .ok_or(SurfaceNetsError::PredicateUndecided {
                operation: "grid orientation",
            })?;
        if sign == Sign::Negative {
            for triangle in &mut self.triangles {
                std::mem::swap(&mut triangle.v1, &mut triangle.v2);
            }
        }
        Ok(())
    }

    /// Linearize a validated in-range sample or cell corner with X varying fastest.
    fn sample_index(&self, x: u32, y: u32, z: u32) -> usize {
        let [nx, ny, _] = self.grid.dimensions;
        x as usize + (nx as usize) * (y as usize + (ny as usize) * (z as usize))
    }
}

/// Lift a cell’s integer lower corner plus one unit-cube offset into exact grid coordinates.
fn grid_corner(cell: [u32; 3], corner: [u32; 3]) -> Point3 {
    Point3::new(
        Real::from(u64::from(cell[0] + corner[0])),
        Real::from(u64::from(cell[1] + corner[1])),
        Real::from(u64::from(cell[2] + corner[2])),
    )
}

/// Sum the squared grid-coordinate differences for comparing quad diagonals without a square root.
fn squared_distance(first: &Point3, second: &Point3) -> Real {
    let x = first.x.clone() - second.x.clone();
    let y = first.y.clone() - second.y.clone();
    let z = first.z.clone() - second.z.clone();
    x.clone() * x + y.clone() * y + z.clone() * z
}

#[cfg(test)]
mod tests {
    //! Sampled-grid placement, oriented faces, numerical receipts and native failures.
    use hyperreal::Rational;

    use super::*;

    /// Require every predicate to resolve without a terminal approximation.
    const STRICT: MeshContext = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);

    /// Construct fixture coordinates from a signed numerator and nonzero denominator.
    fn rational(numerator: i64, denominator: u64) -> Real {
        Real::from(Rational::fraction(numerator, denominator).expect("test rational"))
    }

    /// A half-unit grid locates a one-third plane without binary projection.
    #[test]
    fn affine_plane_vertices_retain_non_binary_coordinate() {
        let origin = Point3::origin();
        let step = Vector3::new([rational(1, 2), rational(1, 2), rational(1, 2)]);
        let plane = rational(1, 3);
        let mut values = Vec::new();
        for _z in 0..3 {
            for _y in 0..3 {
                for x in 0..3 {
                    values.push(rational(i64::from(x), 2) - plane.clone());
                }
            }
        }

        let outcome = surface_nets(
            &STRICT,
            SurfaceNetsGrid::new(&origin, &step, [3, 3, 3], &values),
        )
        .expect("exact affine grid");

        assert_eq!(outcome.value.active_cell_count, 4);
        assert_eq!(outcome.value.mesh.positions.len(), 4);
        assert_eq!(outcome.value.mesh.triangles.len(), 2);
        assert!(
            outcome
                .value
                .mesh
                .positions
                .iter()
                .all(|position| position.x == plane)
        );
    }

    /// Verify both ownership modes, four exact cell means and oriented area on each axis.
    #[test]
    fn affine_planes_cover_first_and_last_cell_layers_on_every_axis() {
        let origin = Point3::new((-1).into(), (-1).into(), (-1).into());
        let step = Vector3::new([Real::one(), Real::one(), Real::one()]);
        for axis in 0..3 {
            for numerator in [-1, 1] {
                let plane = rational(numerator, 3);
                let mut values = Vec::new();
                for z in -1..=1 {
                    for y in -1..=1 {
                        for x in -1..=1 {
                            values.push(Real::from([x, y, z][axis]) - &plane);
                        }
                    }
                }
                let outcome = surface_nets_standalone(
                    &STRICT,
                    SurfaceNetsGrid::new(&origin, &step, [3, 3, 3], &values),
                )
                .unwrap();
                // Retain the documented legacy chunk convention independently.
                let chunk = surface_nets(
                    &STRICT,
                    SurfaceNetsGrid::new(&origin, &step, [3, 3, 3], &values),
                )
                .unwrap();
                assert_eq!(
                    chunk.value.mesh.triangles.len(),
                    if numerator < 0 { 2 } else { 0 }
                );
                let mesh = outcome.value.mesh;
                assert_eq!(outcome.value.active_cell_count, 4);
                assert_eq!(mesh.positions.len(), 4);
                assert_eq!(mesh.triangles.len(), 2, "axis {axis}, plane {plane}");
                // The four cell centers span a unit square at the exact plane.
                for position in mesh.positions.iter() {
                    let coordinates = [&position.x, &position.y, &position.z];
                    assert_eq!(coordinates[axis], &plane);
                    for (other, coordinate) in coordinates.into_iter().enumerate() {
                        if other != axis {
                            assert!(
                                coordinate == &rational(-1, 2) || coordinate == &rational(1, 2)
                            );
                        }
                    }
                }
                // Oriented area is one in the positive field-gradient direction.
                let twice_area = mesh.triangles.iter().fold(Real::zero(), |sum, triangle| {
                    let [a, b, c] = triangle.indices().map(|i| mesh.positions[i].to_vector());
                    sum + (&b - &a).cross(&(&c - &a)).0[axis].clone()
                });
                assert_eq!(twice_area, Real::from(2));
            }
        }
    }

    /// A terminal zero may have the same mathematical value as an exact negative
    /// sample. Interpolating that pair must retain the scalar division failure.
    #[test]
    fn edge_interpolation_keeps_the_scalar_cause() {
        let unresolved = crate::test_uncertainty::terminal_zero(Real::zero());
        let tiny = Real::from(2).powi_i64(-1536).unwrap();
        let values: Vec<_> = (0..8)
            .map(|i| {
                if i % 2 == 0 {
                    -tiny.clone()
                } else {
                    &unresolved - &tiny
                }
            })
            .collect();
        let origin = Point3::origin();
        let step = Vector3::new([1.into(), 1.into(), 1.into()]);
        let grid = SurfaceNetsGrid::new(&origin, &step, [2; 3], &values);
        assert!(matches!(
            surface_nets_standalone(&STRICT, grid),
            Err(SurfaceNetsError::UnknownSampleSign { sample_index: 1 })
        ));
        let approximate = MeshContext::new(hyperlimit::PredicatePolicy::APPROXIMATE_512);
        let error = surface_nets_standalone(&approximate, grid).unwrap_err();
        assert_eq!(
            error,
            SurfaceNetsError::EdgeInterpolation {
                cell: [0; 3],
                samples: [0, 1],
                source: hyperreal::Problem::UnknownZero
            }
        );
        assert_eq!(
            error.source().and_then(|e| e.downcast_ref()),
            Some(&hyperreal::Problem::UnknownZero)
        );
    }

    /// With endpoints −2⁻⁴⁵⁰ and ±2⁻⁶⁰⁰ the raw zero is either exterior
    /// or interior. A terminal sign cannot distinguish these inputs. Check
    /// both edge orders, the receipt and the scaled distance to the endpoint.
    #[test]
    fn qualified_candidates_require_a_closed_edge_crossing() {
        let origin = Point3::origin();
        let step = Vector3::new([1.into(), 1.into(), 1.into()]);
        let context = MeshContext::new(PredicatePolicy::APPROXIMATE_512);
        for reversed in [false, true] {
            for sign in [-1, 1] {
                let inside = -Real::from(2).powi_i64(-450).unwrap();
                let terminal = crate::test_uncertainty::terminal_zero(Real::zero())
                    + Real::from(sign) * Real::from(2).powi_i64(-600).unwrap();
                let values: Vec<_> = (0..8)
                    .map(|i| {
                        if (i % 2 == 0) != reversed {
                            inside.clone()
                        } else {
                            terminal.clone()
                        }
                    })
                    .collect();
                let grid = SurfaceNetsGrid::new(&origin, &step, [2; 3], &values);
                let outcome = surface_nets_standalone(&context, grid);
                if sign < 0 {
                    assert_eq!(
                        outcome.unwrap_err(),
                        SurfaceNetsError::CrossingOutsideEdge {
                            cell: [0; 3],
                            samples: [0, 1],
                        }
                    );
                } else {
                    let outcome = outcome.unwrap();
                    let mesh = outcome.value.mesh;
                    assert_eq!(
                        outcome.certainty,
                        crate::MeshCertainty::Approximate512Consumed
                    );
                    assert_eq!(
                        mesh.construction_evidence().predicate_certainty(),
                        Some(outcome.certainty)
                    );
                    assert_eq!(mesh.positions.len(), 1);
                    let point = &mesh.positions[0];
                    assert_eq!((&point.y, &point.z), (&rational(1, 2), &rational(1, 2)));
                    // The exact distance to the terminal endpoint is 1/(2¹⁵⁰+1).
                    let distance = if reversed {
                        point.x.clone()
                    } else {
                        Real::one() - &point.x
                    };
                    let expected = (Real::one()
                        / (Real::from(2).powi_i64(150).unwrap() + Real::one()))
                    .unwrap();
                    let [lo, hi] = distance.certified_rational_interval(-200).unwrap();
                    let exact = expected.exact_rational_ref().unwrap();
                    assert!(lo > Rational::zero() && lo <= *exact && *exact <= hi);
                    let width_limit = Rational::new(2).powi((-180).into()).unwrap();
                    assert!(hi - lo < width_limit);
                }
            }
        }
    }

    /// Refuse the grid-sized cell index, then retry the homogeneous grid and
    /// require an empty sampled proposal with a certified receipt.
    #[test]
    fn cell_index_storage_refusal_is_retryable() {
        let origin = Point3::origin();
        let step = Vector3::new([1.into(), 1.into(), 1.into()]);
        let values = vec![Real::one(); 140];
        let grid = SurfaceNetsGrid::new(&origin, &step, [4, 5, 7], &values);
        let layout = std::alloc::Layout::array::<usize>(values.len()).unwrap();
        let error = crate::test_allocation::refuse(Some(layout), 0, || surface_nets(&STRICT, grid))
            .unwrap_err();
        assert!(
            error
                .source()
                .unwrap()
                .source()
                .unwrap()
                .is::<std::collections::TryReserveError>()
        );
        let result = surface_nets(&STRICT, grid).unwrap();
        assert_eq!(result.certainty, crate::MeshCertainty::Certified);
        assert_eq!(result.value.active_cell_count, 0);
        assert!(result.value.mesh.triangles.is_empty() && result.value.mesh.positions.is_empty());
        assert!(result.value.mesh.construction_evidence().source_sampled());
    }

    /// Refuse each active-cell or face table on a four-cell planar patch.
    /// The successful retry retains the same four means and two triangles.
    #[test]
    fn active_patch_table_refusals_are_typed() {
        use std::alloc::Layout;
        let origin = Point3::origin();
        let step = Vector3::new([1.into(), 1.into(), 1.into()]);
        let values: Vec<_> = (0..27).map(|i| Real::from(2 * (i % 3) - 1)).collect();
        let grid = SurfaceNetsGrid::new(&origin, &step, [3; 3], &values);
        for (layout, table) in [
            (
                Layout::array::<Vector3>(12).unwrap(),
                "Surface Nets cell crossings",
            ),
            (
                Layout::array::<Point3>(4).unwrap(),
                "Surface Nets positions",
            ),
            (
                Layout::array::<ActiveCell>(4).unwrap(),
                "Surface Nets active cells",
            ),
            (
                Layout::array::<Triangle>(4).unwrap(),
                "Surface Nets triangles",
            ),
        ] {
            // Some targets give the first active-cell and triangle buffers identical layouts.
            let skip = usize::from(
                table == "Surface Nets triangles"
                    && layout == Layout::array::<ActiveCell>(4).unwrap(),
            );
            let error =
                crate::test_allocation::refuse(Some(layout), skip, || surface_nets(&STRICT, grid))
                    .unwrap_err();
            assert!(
                matches!(error, SurfaceNetsError::BufferStorage(HypermeshError::ReservationFailed { operation, .. }) if operation == table),
                "{table}: {error:?}"
            );
            let result = surface_nets(&STRICT, grid).unwrap();
            assert_eq!(result.certainty, crate::MeshCertainty::Certified);
            assert_eq!(
                (
                    result.value.active_cell_count,
                    result.value.mesh.triangles.len()
                ),
                (4, 2)
            );
            assert!(
                result
                    .value
                    .mesh
                    .positions
                    .iter()
                    .all(|p| p.x == rational(1, 2))
            );
        }
    }

    /// A collapsed slicing axis can leave a nondegenerate planar quad. An
    /// unresolved step needs an orientation decision only for emitted faces.
    #[test]
    fn singular_and_unresolved_steps_keep_their_policy_receipts() {
        let origin = Point3::origin();
        let plane: Vec<_> = (0..27).map(|i| Real::from(2 * (i % 3) - 1)).collect();
        let unknown = crate::test_uncertainty::terminal_zero(Real::zero());
        for (x, unresolved) in [(Real::zero(), false), (unknown, true)] {
            let step = Vector3::new([x, 1.into(), 1.into()]);
            let grid = SurfaceNetsGrid::new(&origin, &step, [3; 3], &plane);
            let strict = surface_nets_standalone(&STRICT, grid);
            if unresolved {
                assert!(
                    matches!(
                        strict,
                        Err(SurfaceNetsError::PredicateUndecided {
                            operation: "grid orientation"
                        })
                    ),
                    "{strict:?}"
                );
            } else {
                let result = strict.unwrap();
                assert_eq!(result.certainty, crate::MeshCertainty::Certified);
                assert_eq!(result.value.mesh.triangles.len(), 2);
            }
            let approx = MeshContext::new(hyperlimit::PredicatePolicy::APPROXIMATE_512);
            let result = surface_nets_standalone(&approx, grid).unwrap();
            let certainty = if unresolved {
                crate::MeshCertainty::Approximate512Consumed
            } else {
                crate::MeshCertainty::Certified
            };
            assert_eq!(result.certainty, certainty);
            assert_eq!(
                result
                    .value
                    .mesh
                    .construction_evidence()
                    .predicate_certainty(),
                Some(certainty)
            );
            let uniform = vec![Real::one(); 27];
            let empty = surface_nets_standalone(
                &STRICT,
                SurfaceNetsGrid {
                    values: &uniform,
                    ..grid
                },
            )
            .unwrap();
            assert!(empty.value.mesh.triangles.is_empty());
            assert_eq!(empty.certainty, crate::MeshCertainty::Certified);
        }
    }

    /// Check the world normal of each triangle across every axis reflection.
    /// The field increases along the selected grid axis or its reverse.
    #[test]
    fn signed_grid_steps_preserve_outward_world_normals() {
        let origin = Point3::new(7.into(), 11.into(), 13.into());
        for mask in 0..8 {
            let spacing = [2, 3, 5];
            let signed: [i32; 3] = std::array::from_fn(|i| {
                if mask & (1 << i) == 0 {
                    spacing[i]
                } else {
                    -spacing[i]
                }
            });
            let step = Vector3::new(signed.map(Real::from));
            for axis in 0..3 {
                for gradient in [-1, 1] {
                    let values: Vec<_> = (0..27)
                        .map(|i| Real::from(gradient * (2 * (i / [1, 3, 9][axis] % 3) - 1)))
                        .collect();
                    let grid = SurfaceNetsGrid::new(&origin, &step, [3; 3], &values);
                    for policy in [
                        hyperlimit::PredicatePolicy::STRICT,
                        hyperlimit::PredicatePolicy::APPROXIMATE_512,
                    ] {
                        let context = MeshContext::new(policy);
                        for build in [surface_nets, surface_nets_standalone] {
                            let outcome = build(&context, grid).unwrap();
                            assert_eq!(outcome.certainty, crate::MeshCertainty::Certified);
                            let mesh = outcome.value.mesh;
                            assert_eq!(mesh.triangles.len(), 2);
                            let mut expected = [0; 3];
                            expected[axis] = gradient
                                * signed[axis].signum()
                                * spacing[(axis + 1) % 3]
                                * spacing[(axis + 2) % 3];
                            for triangle in mesh.triangles.iter() {
                                let [a, b, c] =
                                    triangle.indices().map(|i| mesh.positions[i].to_vector());
                                assert_eq!(
                                    (&b - &a).cross(&(&c - &a)),
                                    Vector3::new(expected.map(Real::from)),
                                    "mask {mask} axis {axis} gradient {gradient}"
                                );
                            }
                        }
                    }
                }
            }
        }
    }

    /// Require the expected and supplied counts before any sample lookup.
    #[test]
    fn rejects_mismatched_sample_count() {
        let origin = Point3::origin();
        let step = Vector3::new([Real::one(), Real::one(), Real::one()]);
        let error = surface_nets(
            &STRICT,
            SurfaceNetsGrid::new(&origin, &step, [2, 2, 2], &[Real::zero()]),
        )
        .expect_err("malformed grid");

        assert_eq!(
            error,
            SurfaceNetsError::SampleCountMismatch {
                expected: 8,
                actual: 1,
            }
        );
    }
}
