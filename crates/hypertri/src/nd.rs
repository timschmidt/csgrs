//! Exact D-dimensional triangulation storage and small geometric oracles.
//!
//! The module provides two complementary layers. [`TriangulationDataStructureD`]
//! stores stable vertex and cell handles with explicit finite/infinite hull
//! semantics and report-bearing validation. [`DelaunayComplex`] is a small,
//! exhaustive oracle for validation, regression tests, insertion-cavity
//! reports, and functional bistellar flips. Enumeration keeps all passing
//! simplices, including overlapping ones on a shared sphere. Keep each
//! operation's certainty alongside its result. Raw buffers and decoded
//! reports alone cannot certify geometry.
//!
//! # Examples
//!
//! Construct a small TDS with explicit finite/infinite hull semantics and run
//! report-bearing validation before wrapping it as a triangulation:
//!
//! ```
//! use hypertri::{Cell, PointD, Real, TriangulationD, TriangulationDataStructureD};
//!
//! let mut tds = TriangulationDataStructureD::new(2)?;
//! let v0 = tds.add_finite_vertex(PointD::new(vec![Real::from(0), Real::from(0)]))?;
//! let v1 = tds.add_finite_vertex(PointD::new(vec![Real::from(1), Real::from(0)]))?;
//! let vinf = tds.add_infinite_vertex()?;
//! tds.add_cell(Cell::with_infinite_status(
//!     vec![v0, v1, vinf],
//!     vec![None, None, None],
//!     true,
//! ))?;
//!
//! let report = tds.validate_combinatorial_report();
//! assert!(report.is_valid());
//! assert!(tds.vertex(vinf).unwrap().is_infinite());
//! let triangulation = TriangulationD::new(tds)?;
//! assert_eq!(triangulation.tds().dimension(), 2);
//! # Ok::<(), hypertri::Error>(())
//! ```
//!
//! Build an exact D-dimensional Delaunay oracle, insert a point, and keep the
//! conflict/cavity facts that justified the rebuild:
//!
//! ```
//! use hypertri::{PointD, PredicatePolicy, Real, TriangulationContext};
//! use hypertri::nd::delaunay_complex;
//!
//! let points = vec![
//!     PointD::new(vec![Real::from(0), Real::from(0), Real::from(0)]),
//!     PointD::new(vec![Real::from(1), Real::from(0), Real::from(0)]),
//!     PointD::new(vec![Real::from(0), Real::from(1), Real::from(0)]),
//!     PointD::new(vec![Real::from(0), Real::from(0), Real::from(1)]),
//! ];
//! let context = TriangulationContext::new(PredicatePolicy::STRICT);
//! let complex = delaunay_complex(&context, &points)?.value;
//! let inserted = PointD::new(vec![Real::from(1), Real::from(1), Real::from(1)]);
//! let report = complex.insert_point_oracle(&context, inserted)?.value;
//! assert_eq!(report.inserted_vertex(), 4);
//! report.result().validate(&context)?;
//! # Ok::<(), hypertri::Error>(())
//! ```
//!
//! Validate and apply a bistellar flip on a cospherical square. The
//! exact oracle preserves the degeneracy instead of choosing a primitive-float
//! tie break:
//!
//! ```
//! use hypertri::{
//!     BistellarFlipD, DelaunayComplex, PointD, PredicatePolicy, Real, Simplex,
//!     TriangulationContext,
//! };
//!
//! let points = vec![
//!     PointD::new(vec![Real::from(0), Real::from(0)]),
//!     PointD::new(vec![Real::from(1), Real::from(0)]),
//!     PointD::new(vec![Real::from(1), Real::from(1)]),
//!     PointD::new(vec![Real::from(0), Real::from(1)]),
//! ];
//! let complex = DelaunayComplex::from_parts(
//!     2,
//!     points,
//!     vec![Simplex::new(vec![0, 1, 2]), Simplex::new(vec![0, 2, 3])],
//! );
//! let context = TriangulationContext::new(PredicatePolicy::STRICT);
//! complex.validate(&context)?;
//!
//! let flip = BistellarFlipD::new(vec![0, 1, 2, 3], vec![1, 3]);
//! let checked = complex.validate_bistellar_flip(&context, &flip).value;
//! assert!(checked.is_valid());
//! let applied = complex.flip_oracle(&context, &flip)?.value;
//! assert_eq!(applied.result().cells().len(), 2);
//! # Ok::<(), hypertri::Error>(())
//! ```
//!
//! Failed preconditions remain explicit API results:
//!
//! ```
//! use hypertri::{
//!     BistellarFlipD, DelaunayComplex, PointD, PredicatePolicy, Real, Simplex,
//!     TriangulationContext,
//! };
//!
//! let points = vec![
//!     PointD::new(vec![Real::from(0), Real::from(0)]),
//!     PointD::new(vec![Real::from(1), Real::from(0)]),
//!     PointD::new(vec![Real::from(0), Real::from(1)]),
//! ];
//! let complex = DelaunayComplex::from_parts(
//!     2,
//!     points,
//!     vec![Simplex::new(vec![0, 1, 2])],
//! );
//! let context = TriangulationContext::new(PredicatePolicy::STRICT);
//! let bad = BistellarFlipD::new(vec![0, 1, 2], vec![0]);
//! let report = complex.validate_bistellar_flip(&context, &bad).value;
//! assert_eq!(report.reason(), Some("D-dimensional flip circuit has wrong arity"));
//! ```

use crate::context::{TriangulationContext, TriangulationOutcome};
use crate::error::{Error, Result, candidate_decision};
use crate::predicate_evaluator::PredicateEvaluator;
use crate::types::{Real, Sign};
use hyperlimit::PredicateRefinement;
use std::collections::BTreeMap;

/// Stable index into one append-only vertex table. Construction checks
/// neither bounds nor ownership. Reusing a handle in a different table
/// addresses the same index there, which may identify a different site.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Clone, Copy, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct VertexHandle(
    /// Zero-based index into the owning vertex table.
    usize,
);

impl VertexHandle {
    /// Constructs a vertex handle from a table index.
    pub const fn new(index: usize) -> Self {
        Self(index)
    }

    /// Returns the underlying table index.
    pub const fn index(self) -> usize {
        self.0
    }
}

/// Stable cell index within one append-only table. A raw index may refer
/// to a future neighbor. Handles carry no table identity.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Clone, Copy, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct CellHandle(
    /// Zero-based index into the owning cell table.
    usize,
);

impl CellHandle {
    /// Constructs a cell handle from a table index.
    pub const fn new(index: usize) -> Self {
        Self(index)
    }

    /// Returns the underlying table index.
    pub const fn index(self) -> usize {
        self.0
    }
}

/// Canonical key for a D-dimensional TDS facet.
///
/// A facet key is the sorted sequence of vertex handles incident to the facet,
/// independent of which adjacent cell names it. Validation can therefore reuse
/// incidence without reconstructing it from coordinates.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Clone, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct FacetKey(
    /// Handles in canonical index order, retaining any repeated input handles.
    #[cfg_attr(
        feature = "serde",
        serde(deserialize_with = "deserialize_facet_handles")
    )]
    Vec<VertexHandle>,
);

/// Apply the same canonical ordering to wire input as to a newly constructed facet key.
#[cfg(feature = "serde")]
fn deserialize_facet_handles<'de, D: serde::Deserializer<'de>>(
    deserializer: D,
) -> std::result::Result<Vec<VertexHandle>, D::Error> {
    let vertices = <Vec<VertexHandle> as serde::Deserialize>::deserialize(deserializer)?;
    Ok(FacetKey::new(vertices).0)
}

impl FacetKey {
    /// Constructs a canonical key from unsorted facet vertices.
    pub fn new(mut vertices: Vec<VertexHandle>) -> Self {
        vertices.sort_unstable();
        Self(vertices)
    }

    /// Borrows the sorted vertex handles that identify this facet.
    pub fn vertices(&self) -> &[VertexHandle] {
        &self.0
    }
}

/// Exact point in an arbitrary-dimensional Euclidean coordinate space.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct PointD {
    /// Cartesian coordinates in axis order. Their count determines the ambient dimension.
    coordinates: Vec<Real>,
}

impl PointD {
    /// Construct a point from exact coordinates.
    pub fn new(coordinates: Vec<Real>) -> Self {
        Self { coordinates }
    }

    /// Borrow the point coordinates.
    pub fn coordinates(&self) -> &[Real] {
        &self.coordinates
    }

    /// Return the point dimension.
    pub fn dimension(&self) -> usize {
        self.coordinates.len()
    }
}

/// Vertex record in a D-dimensional triangulation data structure.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct VertexD {
    /// Coordinates of a finite site, absent on the hull sentinel.
    point: Option<PointD>,
    /// Hull marker checked against the presence of coordinates during validation.
    infinite: bool,
}

impl VertexD {
    /// Constructs a finite vertex with exact coordinates.
    pub fn finite(point: PointD) -> Self {
        Self {
            point: Some(point),
            infinite: false,
        }
    }

    /// Constructs the explicit infinite vertex used for hull semantics.
    pub const fn infinite() -> Self {
        Self {
            point: None,
            infinite: true,
        }
    }

    /// Returns the finite point coordinates, if this is not the infinite vertex.
    pub const fn point(&self) -> Option<&PointD> {
        self.point.as_ref()
    }

    /// Returns true for the explicit infinite vertex.
    pub const fn is_infinite(&self) -> bool {
        self.infinite
    }
}

/// A codimension-one facet of a full D-dimensional cell.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Facet {
    /// Cell whose local vertex order defines the opposite slot.
    cell: CellHandle,
    /// Slot omitted from the owning cell to obtain this facet.
    opposite_vertex: usize,
}

impl Facet {
    /// Store `(cell, opposite_vertex_slot)` without checking either index.
    pub const fn new(cell: CellHandle, opposite_vertex: usize) -> Self {
        Self {
            cell,
            opposite_vertex,
        }
    }

    /// Returns the owning cell.
    pub const fn cell(self) -> CellHandle {
        self.cell
    }

    /// Returns the vertex slot opposite this facet.
    pub const fn opposite_vertex(self) -> usize {
        self.opposite_vertex
    }
}

/// A lower-dimensional face represented by an owning cell and vertex slots.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Face {
    /// Cell in which the slots are interpreted.
    cell: CellHandle,
    /// Selected local vertex slots in caller order.
    vertex_slots: Vec<usize>,
}

impl Face {
    /// Store the owning cell and the supplied slot order. Bounds are caller-supplied.
    pub fn new(cell: CellHandle, vertex_slots: Vec<usize>) -> Self {
        Self { cell, vertex_slots }
    }

    /// Returns the owning cell.
    pub const fn cell(&self) -> CellHandle {
        self.cell
    }

    /// Returns the vertex slots that span this face.
    pub fn vertex_slots(&self) -> &[usize] {
        &self.vertex_slots
    }
}

/// Full D-dimensional cell with `dimension + 1` vertex slots.
///
/// Neighbor slot `i` is the cell across the facet opposite vertex slot `i`.
/// Constructors store the supplied rows unchecked. Insertion checks the
/// two lengths, vertex handles and hull status. Neighbor links can point
/// forward until combinatorial validation.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Cell {
    /// Ordered vertex handles used to orient the simplex.
    vertices: Vec<VertexHandle>,
    /// Across-facet links, indexed by the opposite vertex slot.
    neighbors: Vec<Option<CellHandle>>,
    /// Hull-cell marker checked against the incident vertices.
    infinite: bool,
}

impl Cell {
    /// Constructs a full cell from vertex handles and opposite-facet neighbors.
    pub fn new(vertices: Vec<VertexHandle>, neighbors: Vec<Option<CellHandle>>) -> Self {
        let infinite = false;
        Self {
            vertices,
            neighbors,
            infinite,
        }
    }

    /// Constructs a full cell and explicitly records whether it is infinite.
    pub fn with_infinite_status(
        vertices: Vec<VertexHandle>,
        neighbors: Vec<Option<CellHandle>>,
        infinite: bool,
    ) -> Self {
        Self {
            vertices,
            neighbors,
            infinite,
        }
    }

    /// Returns vertex handles in cell order.
    pub fn vertices(&self) -> &[VertexHandle] {
        &self.vertices
    }

    /// Returns neighbor handles by opposite-vertex slot.
    pub fn neighbors(&self) -> &[Option<CellHandle>] {
        &self.neighbors
    }

    /// Returns true for a hull cell that includes the explicit infinite vertex.
    pub const fn is_infinite(&self) -> bool {
        self.infinite
    }
}

/// One combinatorial TDS validation violation.
///
/// The report is deliberately handle-based. Callers can map the offending cell
/// and slot back to their own construction step without parsing an error
/// string. [`TriangulationDataStructureD::validate_combinatorial`] builds
/// the report and returns the first violation as an error.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct TdsCombinatorialViolationD {
    /// Affected cell, absent for table-wide defects.
    cell: Option<CellHandle>,
    /// Local slot when the defect is confined to one vertex or neighbor.
    slot: Option<usize>,
    /// Diagnostic retained for presentation and conversion to an input error.
    reason: String,
}

impl TdsCombinatorialViolationD {
    /// Constructs a validation violation record.
    pub fn new(cell: Option<CellHandle>, slot: Option<usize>, reason: &'static str) -> Self {
        Self {
            cell,
            slot,
            reason: reason.to_owned(),
        }
    }

    /// Cell associated with the violation, when one exists.
    pub const fn cell(&self) -> Option<CellHandle> {
        self.cell
    }

    /// Vertex/neighbor slot associated with the violation, when one exists.
    pub const fn slot(&self) -> Option<usize> {
        self.slot
    }

    /// Human-readable reason used when returning the first violation.
    pub fn reason(&self) -> &str {
        &self.reason
    }
}

/// Report produced by combinatorial TDS validation.
///
/// Checks arity, vertex handles, hull markers and every supplied neighbor
/// link. Two incident cells may both omit a link. Slot counts describe
/// the supplied links, while the manifold report counts finite facet keys
/// from the actual vertex incidence.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct TdsCombinatorialValidationReportD {
    /// Declared dimension against which the tables were checked.
    dimension: usize,
    /// Length of the input vertex table, including hull vertices.
    vertex_count: usize,
    /// Length of the input cell table, including hull cells.
    cell_count: usize,
    /// Number of distinct sorted facet keys encountered.
    facet_count: usize,
    /// Number of unoccupied neighbor slots.
    boundary_facet_count: usize,
    /// Number of occupied neighbor slots, counting both ends of a reciprocal link.
    interior_facet_count: usize,
    /// All structural defects collected during this pass.
    violations: Vec<TdsCombinatorialViolationD>,
}

impl TdsCombinatorialValidationReportD {
    /// Constructs an empty report for a TDS snapshot.
    fn new(dimension: usize, vertex_count: usize, cell_count: usize) -> Self {
        Self {
            dimension,
            vertex_count,
            cell_count,
            facet_count: 0,
            boundary_facet_count: 0,
            interior_facet_count: 0,
            violations: Vec::new(),
        }
    }

    /// Return the declared dimension, even on a failed validation.
    pub const fn dimension(&self) -> usize {
        self.dimension
    }

    /// Number of vertices present during validation.
    pub const fn vertex_count(&self) -> usize {
        self.vertex_count
    }

    /// Number of cells present during validation.
    pub const fn cell_count(&self) -> usize {
        self.cell_count
    }

    /// Number of canonical facets found during validation.
    pub const fn facet_count(&self) -> usize {
        self.facet_count
    }

    /// Number of cell neighbor slots containing no link.
    pub const fn boundary_facet_count(&self) -> usize {
        self.boundary_facet_count
    }

    /// Number of occupied neighbor slots. A reciprocal interior pair contributes two.
    pub const fn interior_facet_count(&self) -> usize {
        self.interior_facet_count
    }

    /// Borrow validation violations.
    pub fn violations(&self) -> &[TdsCombinatorialViolationD] {
        &self.violations
    }

    /// Returns true when validation found no violations.
    pub fn is_valid(&self) -> bool {
        self.violations.is_empty()
    }

    /// Append a structural violation with its cell and slot when known.
    fn push(&mut self, cell: Option<CellHandle>, slot: Option<usize>, reason: &'static str) {
        self.violations
            .push(TdsCombinatorialViolationD::new(cell, slot, reason));
    }
}

/// Boundary policy for D-dimensional manifold validation.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TdsBoundaryPolicyD {
    /// Finite facets may be on the boundary with degree one.
    AllowBoundary,
    /// Every finite facet must have exactly two incident cells.
    Closed,
}

/// One manifold-validation violation addressed by facet/cell handles.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct TdsManifoldViolationD {
    /// Canonical facet when the failure is local to one face.
    facet: Option<FacetKey>,
    /// Incident cells implicated by the facet-degree or orientation check.
    cells: Vec<CellHandle>,
    /// Diagnostic explaining the failed local manifold condition.
    reason: String,
}

impl TdsManifoldViolationD {
    /// Constructs a manifold violation record.
    pub fn new(facet: Option<FacetKey>, cells: Vec<CellHandle>, reason: &'static str) -> Self {
        Self {
            facet,
            cells,
            reason: reason.to_owned(),
        }
    }

    /// Facet associated with the violation, when the violation is facet-local.
    pub fn facet(&self) -> Option<&FacetKey> {
        self.facet.as_ref()
    }

    /// Cells associated with the violation.
    pub fn cells(&self) -> &[CellHandle] {
        &self.cells
    }

    /// Human-readable reason used when returning the first violation.
    pub fn reason(&self) -> &str {
        &self.reason
    }
}

/// Report produced by finite-facet manifold validation.
///
/// This layer intentionally starts with local finite-facet facts: degree under
/// an explicit boundary policy and opposite induced orientation across paired
/// adjacent cells. Full vertex-link sphere/ball classification will build on
/// this report rather than replacing it.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct TdsManifoldValidationReportD {
    /// Rule governing admission of finite facets with one incident cell.
    boundary_policy: TdsBoundaryPolicyD,
    /// Number of distinct finite facet keys inspected.
    finite_facet_count: usize,
    /// Finite facets incident to exactly one cell.
    boundary_facet_count: usize,
    /// Finite facets incident to exactly two cells.
    interior_facet_count: usize,
    /// Local incidence, orientation or prerequisite failures.
    violations: Vec<TdsManifoldViolationD>,
}

impl TdsManifoldValidationReportD {
    /// Begin an empty finite-facet census with the requested boundary rule.
    fn new(boundary_policy: TdsBoundaryPolicyD) -> Self {
        Self {
            boundary_policy,
            finite_facet_count: 0,
            boundary_facet_count: 0,
            interior_facet_count: 0,
            violations: Vec::new(),
        }
    }

    /// Boundary policy used for validation.
    pub const fn boundary_policy(&self) -> TdsBoundaryPolicyD {
        self.boundary_policy
    }

    /// Number of finite canonical facets inspected.
    pub const fn finite_facet_count(&self) -> usize {
        self.finite_facet_count
    }

    /// Number of finite facets with degree one.
    pub const fn boundary_facet_count(&self) -> usize {
        self.boundary_facet_count
    }

    /// Number of finite facets with degree two.
    pub const fn interior_facet_count(&self) -> usize {
        self.interior_facet_count
    }

    /// Borrow validation violations.
    pub fn violations(&self) -> &[TdsManifoldViolationD] {
        &self.violations
    }

    /// Returns true when validation found no violations.
    pub fn is_valid(&self) -> bool {
        self.violations.is_empty()
    }

    /// Record a local degree or induced-orientation violation with the incident cells.
    fn push(&mut self, facet: Option<FacetKey>, cells: Vec<CellHandle>, reason: &'static str) {
        self.violations
            .push(TdsManifoldViolationD::new(facet, cells, reason));
    }
}

/// Distinguish a rejected input from a missing determinant decision.
/// The predicate name and its refinement request travel together on replay.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Clone, Debug, Eq, PartialEq)]
enum ValidationFailureD {
    /// A structural or geometric check rejected the supplied data.
    Invalid(
        /// Explanation of the failed check.
        Box<str>,
    ),
    /// A required determinant could not be decided under the selected policy.
    Undecided {
        /// Orientation or in-sphere operation requiring a sign.
        predicate: Box<str>,
        /// Capability and stage reported by the determinant evaluator.
        refinement: PredicateRefinement,
    },
}

impl ValidationFailureD {
    /// The only undecided errors in these two validators come directly
    /// from `nd_sign`, which preserves the Hyperlimit request in `decide`.
    fn from_error(error: Error) -> Self {
        match error {
            Error::PredicateUndecided {
                predicate,
                refinement,
            } => Self::Undecided {
                predicate: predicate.into(),
                refinement: refinement.expect("direct determinant decision carries a refinement"),
            },
            other => Self::Invalid(error_reason(other).into()),
        }
    }

    /// Return the failed check's message or the name of the unresolved determinant.
    fn reason(&self) -> &str {
        match self {
            Self::Invalid(reason) => reason,
            Self::Undecided { predicate, .. } => predicate,
        }
    }

    /// Identify a missing predicate separately from a decided rejection.
    fn undecided_predicate(&self) -> Option<&str> {
        match self {
            Self::Invalid(_) => None,
            Self::Undecided { predicate, .. } => Some(predicate),
        }
    }

    /// A decided rejection needs no further predicate capability.
    const fn refinement(&self) -> Option<PredicateRefinement> {
        match self {
            Self::Invalid(_) => None,
            Self::Undecided { refinement, .. } => Some(*refinement),
        }
    }
}

/// One failure from a TDS geometric check. A decoded diagnostic carries
/// no independent proof of the geometry or of the originating policy.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct TdsGeometricViolationD {
    /// Finite cell under test, absent when table validation failed first.
    cell: Option<CellHandle>,
    /// Decided rejection or unresolved determinant with its refinement request.
    failure: ValidationFailureD,
}

impl TdsGeometricViolationD {
    /// Record a decided geometric or structural rejection for the specified cell or table.
    pub fn new(cell: Option<CellHandle>, reason: &'static str) -> Self {
        Self {
            cell,
            failure: ValidationFailureD::Invalid(reason.into()),
        }
    }

    /// Cell associated with the violation, when available.
    pub const fn cell(&self) -> Option<CellHandle> {
        self.cell
    }

    /// Human-readable reason used when returning the first violation.
    pub fn reason(&self) -> &str {
        self.failure.reason()
    }

    /// Required predicate left undecided by the selected policy, if any.
    pub fn undecided_predicate(&self) -> Option<&str> {
        self.failure.undecided_predicate()
    }

    /// Capability and stage of an undecided predicate, absent for a decided rejection.
    pub const fn refinement(&self) -> Option<PredicateRefinement> {
        self.failure.refinement()
    }
}

/// Report produced by finite-cell geometric TDS validation.
///
/// This report is the predicate-bearing counterpart to the combinatorial and
/// manifold reports. It validates finite cells with shared D-dimensional
/// predicates in `hyperlimit`.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct TdsGeometricValidationReportD {
    /// Finite cells visited after the topology prerequisite passed.
    finite_cell_count: usize,
    /// Cells whose ordered orientation was positive under the selected policy.
    positive_orientation_count: usize,
    /// Cells whose ordered orientation was negative under the selected policy.
    negative_orientation_count: usize,
    /// Zero in-sphere decisions counted per cell and nonincident query vertex.
    cospherical_boundary_count: usize,
    /// Prerequisite failures, degenerate or nonempty spheres, and inconclusive decisions.
    violations: Vec<TdsGeometricViolationD>,
}

impl TdsGeometricValidationReportD {
    /// Begin a geometric census before checking the structural prerequisite.
    fn new() -> Self {
        Self {
            finite_cell_count: 0,
            positive_orientation_count: 0,
            negative_orientation_count: 0,
            cospherical_boundary_count: 0,
            violations: Vec::new(),
        }
    }

    /// Number of finite cells inspected.
    pub const fn finite_cell_count(&self) -> usize {
        self.finite_cell_count
    }

    /// Number of finite cells with positive orientation.
    pub const fn positive_orientation_count(&self) -> usize {
        self.positive_orientation_count
    }

    /// Number of finite cells with negative orientation.
    pub const fn negative_orientation_count(&self) -> usize {
        self.negative_orientation_count
    }

    /// Number of zero in-sphere decisions, interpreted with the enclosing outcome’s certainty.
    pub const fn cospherical_boundary_count(&self) -> usize {
        self.cospherical_boundary_count
    }

    /// Borrow validation violations.
    pub fn violations(&self) -> &[TdsGeometricViolationD] {
        &self.violations
    }

    /// Returns true when validation found no violations.
    pub fn is_valid(&self) -> bool {
        self.violations.is_empty()
    }

    /// Append a decided validation failure or missing prerequisite.
    fn push(&mut self, cell: Option<CellHandle>, reason: &'static str) {
        self.violations
            .push(TdsGeometricViolationD::new(cell, reason));
    }

    /// Keep the determinant diagnostic on the cell that required the sign.
    fn push_error(&mut self, cell: CellHandle, error: Error) {
        self.violations.push(TdsGeometricViolationD {
            cell: Some(cell),
            failure: ValidationFailureD::from_error(error),
        });
    }
}

/// Dynamic D-dimensional triangulation data structure.
///
/// This is a combinatorial TDS, not yet an insertion/flip algorithm. It owns
/// stable vertex/cell handles, finite/infinite hull semantics, and validation
/// of cell arity, dangling handles, distinct vertices, and reciprocal neighbor
/// links. Geometric predicates are intentionally separate from combinatorial
/// storage and validation.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct TriangulationDataStructureD {
    /// Ambient dimension expected of every finite site.
    dimension: usize,
    /// Append-only table addressed by vertex handles.
    vertices: Vec<VertexD>,
    /// Full-cell table addressed by cell handles and opposite-slot neighbor links.
    cells: Vec<Cell>,
}

impl TriangulationDataStructureD {
    /// Constructs an empty dynamic TDS for dimension `dimension`.
    pub fn new(dimension: usize) -> Result<Self> {
        if dimension == 0 {
            return Err(Error::InvalidInput {
                reason: "D-dimensional TDS dimension must be positive",
            });
        }
        Ok(Self {
            dimension,
            vertices: Vec::new(),
            cells: Vec::new(),
        })
    }

    /// Returns the ambient dimension.
    pub const fn dimension(&self) -> usize {
        self.dimension
    }

    /// Inserts a finite vertex and returns its stable handle.
    pub fn add_finite_vertex(&mut self, point: PointD) -> Result<VertexHandle> {
        if point.dimension() != self.dimension {
            return Err(Error::InvalidInput {
                reason: "TDS vertex dimension does not match ambient dimension",
            });
        }
        let handle = VertexHandle::new(self.vertices.len());
        self.vertices.push(VertexD::finite(point));
        Ok(handle)
    }

    /// Inserts the explicit infinite vertex and returns its stable handle.
    pub fn add_infinite_vertex(&mut self) -> Result<VertexHandle> {
        if self.vertices.iter().any(VertexD::is_infinite) {
            return Err(Error::InvalidInput {
                reason: "TDS already has an infinite vertex",
            });
        }
        let handle = VertexHandle::new(self.vertices.len());
        self.vertices.push(VertexD::infinite());
        Ok(handle)
    }

    /// Append a cell after checking arity, distinct in-range vertices and
    /// consistent hull status. Neighbor references may be forward links.
    /// Validate the assembled table before using them.
    pub fn add_cell(&mut self, cell: Cell) -> Result<CellHandle> {
        validate_tds_cell_shape(&cell, self.vertices.len(), self.dimension)?;
        let expected_infinite = cell
            .vertices
            .iter()
            .any(|vertex| self.vertices[vertex.index()].is_infinite());
        if cell.infinite != expected_infinite {
            return Err(Error::InvalidInput {
                reason: "TDS cell finite/infinite status does not match vertices",
            });
        }
        let handle = CellHandle::new(self.cells.len());
        self.cells.push(cell);
        Ok(handle)
    }

    /// Borrows all vertices.
    pub fn vertices(&self) -> &[VertexD] {
        &self.vertices
    }

    /// Borrows all cells.
    pub fn cells(&self) -> &[Cell] {
        &self.cells
    }

    /// Returns a vertex by handle.
    pub fn vertex(&self, handle: VertexHandle) -> Option<&VertexD> {
        self.vertices.get(handle.index())
    }

    /// Returns a cell by handle.
    pub fn cell(&self, handle: CellHandle) -> Option<&Cell> {
        self.cells.get(handle.index())
    }

    /// Check cell and slot bounds and return this local facet address.
    pub fn facet(&self, cell: CellHandle, opposite_vertex: usize) -> Result<Facet> {
        let Some(cell_record) = self.cell(cell) else {
            return Err(Error::InvalidInput {
                reason: "TDS facet references missing cell",
            });
        };
        if opposite_vertex >= cell_record.vertices.len() {
            return Err(Error::InvalidInput {
                reason: "TDS facet opposite vertex is out of bounds",
            });
        }
        Ok(Facet::new(cell, opposite_vertex))
    }

    /// Check cell and slot bounds, then sort the remaining vertex handles.
    /// This key identifies the same facet across adjacent cells.
    pub fn facet_key(&self, facet: Facet) -> Result<FacetKey> {
        let Some(cell_record) = self.cell(facet.cell()) else {
            return Err(Error::InvalidInput {
                reason: "TDS facet references missing cell",
            });
        };
        if facet.opposite_vertex() >= cell_record.vertices.len() {
            return Err(Error::InvalidInput {
                reason: "TDS facet opposite vertex is out of bounds",
            });
        }
        Ok(FacetKey::new(facet_vertex_set(
            cell_record,
            facet.opposite_vertex(),
        )))
    }

    /// Check the tables and all supplied links without inferring missing links
    /// or deciding any predicates on coordinates.
    pub fn validate_combinatorial_report(&self) -> TdsCombinatorialValidationReportD {
        let mut report = TdsCombinatorialValidationReportD::new(
            self.dimension,
            self.vertices.len(),
            self.cells.len(),
        );
        if self.dimension == 0 {
            report.push(None, None, "D-dimensional TDS dimension must be positive");
        }
        let infinite_count = self
            .vertices
            .iter()
            .filter(|vertex| vertex.is_infinite())
            .count();
        if infinite_count > 1 {
            report.push(None, None, "TDS has more than one infinite vertex");
        }
        for vertex in &self.vertices {
            if vertex.is_infinite() != vertex.point().is_none() {
                report.push(
                    None,
                    None,
                    "TDS vertex infinite status and point payload disagree",
                );
            }
            if let Some(point) = vertex.point()
                && point.dimension() != self.dimension
            {
                report.push(
                    None,
                    None,
                    "TDS vertex dimension does not match ambient dimension",
                );
            }
        }

        let mut facet_degrees = BTreeMap::<FacetKey, usize>::new();
        for (index, cell) in self.cells.iter().enumerate() {
            let cell_handle = CellHandle::new(index);
            validate_tds_cell_shape_report(
                cell,
                self.vertices.len(),
                self.dimension,
                cell_handle,
                &mut report,
            );
            if cell.vertices.len().checked_sub(1) == Some(self.dimension) {
                for slot in 0..cell.vertices.len() {
                    *facet_degrees
                        .entry(FacetKey::new(facet_vertex_set(cell, slot)))
                        .or_insert(0) += 1;
                }
            }
            if cell
                .vertices
                .iter()
                .all(|vertex| vertex.index() < self.vertices.len())
            {
                let expected_infinite = cell
                    .vertices
                    .iter()
                    .any(|vertex| self.vertices[vertex.index()].is_infinite());
                if cell.infinite != expected_infinite {
                    report.push(
                        Some(cell_handle),
                        None,
                        "TDS cell finite/infinite status does not match vertices",
                    );
                }
            }
            for (slot, neighbor) in cell.neighbors.iter().enumerate() {
                let Some(neighbor) = neighbor else {
                    report.boundary_facet_count += 1;
                    continue;
                };
                report.interior_facet_count += 1;
                if let Err(error) = validate_reciprocal_neighbor(self, cell_handle, slot, *neighbor)
                {
                    report.push(Some(cell_handle), Some(slot), error_reason(error));
                }
            }
        }
        report.facet_count = facet_degrees.len();
        report
    }

    /// After combinatorial validation, group facets by their vertex handles.
    /// Check degrees and induced orientations on all finite facets, even
    /// those opposite an infinite vertex. Vertex links and global coverage
    /// are outside this local check.
    pub fn validate_manifold_report(
        &self,
        boundary_policy: TdsBoundaryPolicyD,
    ) -> TdsManifoldValidationReportD {
        let mut report = TdsManifoldValidationReportD::new(boundary_policy);
        let combinatorial = self.validate_combinatorial_report();
        if !combinatorial.is_valid() {
            report.push(
                None,
                Vec::new(),
                "TDS combinatorial validation must pass before manifold validation",
            );
            return report;
        }

        let mut facets = BTreeMap::<FacetKey, Vec<(CellHandle, usize)>>::new();
        for (cell_index, cell) in self.cells.iter().enumerate() {
            for slot in 0..cell.vertices.len() {
                let key = FacetKey::new(facet_vertex_set(cell, slot));
                facets
                    .entry(key)
                    .or_default()
                    .push((CellHandle::new(cell_index), slot));
            }
        }

        for (key, incidences) in facets {
            if !self.facet_key_is_finite(&key) {
                continue;
            }
            report.finite_facet_count += 1;
            match incidences.len() {
                1 => {
                    report.boundary_facet_count += 1;
                    if boundary_policy == TdsBoundaryPolicyD::Closed {
                        report.push(
                            Some(key),
                            vec![incidences[0].0],
                            "finite facet has boundary degree under closed policy",
                        );
                    }
                }
                2 => {
                    report.interior_facet_count += 1;
                    if !self.adjacent_facets_have_opposite_orientation(&key, &incidences) {
                        report.push(
                            Some(key),
                            vec![incidences[0].0, incidences[1].0],
                            "adjacent cells have the same induced facet orientation",
                        );
                    }
                }
                _ => {
                    report.push(
                        Some(key),
                        incidences.iter().map(|(cell, _)| *cell).collect(),
                        "finite facet has degree greater than two",
                    );
                }
            }
        }
        report
    }

    /// Validates finite-facet manifold facts using `boundary_policy`.
    pub fn validate_manifold(&self, boundary_policy: TdsBoundaryPolicyD) -> Result<()> {
        let report = self.validate_manifold_report(boundary_policy);
        if let Some(violation) = report.violations().first() {
            return Err(Error::InvalidInput {
                reason: tds_validation_reason(violation.reason()),
            });
        }
        Ok(())
    }

    /// Check finite cells after combinatorial validation. An unresolved
    /// orientation skips sphere tests for that cell. An unresolved sphere
    /// test leaves later sites eligible for testing. Inspect the violations
    /// alongside the certainty of decisions that were actually consumed.
    pub fn validate_geometric_report(
        &self,
        context: &TriangulationContext,
    ) -> TriangulationOutcome<TdsGeometricValidationReportD> {
        let evaluator = PredicateEvaluator::new(context);
        let report = self.validate_geometric_report_inner(&evaluator);
        evaluator.finish(report)
    }

    /// Require valid combinatorics before checking each finite simplex against every other finite site.
    fn validate_geometric_report_inner(
        &self,
        evaluator: &PredicateEvaluator,
    ) -> TdsGeometricValidationReportD {
        let mut report = TdsGeometricValidationReportD::new();
        let combinatorial = self.validate_combinatorial_report();
        if !combinatorial.is_valid() {
            report.push(
                None,
                "TDS combinatorial validation must pass before geometric validation",
            );
            return report;
        }

        let finite_vertices = self
            .vertices
            .iter()
            .enumerate()
            .filter_map(|(index, vertex)| {
                vertex
                    .point()
                    .map(|point| (VertexHandle::new(index), point))
            })
            .collect::<Vec<_>>();
        for (cell_index, cell) in self.cells.iter().enumerate() {
            if cell.is_infinite() {
                continue;
            }
            let cell_handle = CellHandle::new(cell_index);
            report.finite_cell_count += 1;
            let simplex = cell
                .vertices()
                .iter()
                .map(|vertex| {
                    self.vertices[vertex.index()]
                        .point()
                        .expect("finite cell contains finite vertices")
                        .coordinates()
                        .to_vec()
                })
                .collect::<Vec<_>>();
            let orientation = nd_sign(
                evaluator,
                hyperlimit::orient_d(&simplex, evaluator.policy()),
                "D-dimensional orientation",
            );
            let orientation = match orientation {
                Ok(orientation) => orientation,
                Err(error) => {
                    report.push_error(cell_handle, error);
                    continue;
                }
            };
            match orientation {
                Sign::Positive => report.positive_orientation_count += 1,
                Sign::Negative => report.negative_orientation_count += 1,
                Sign::Zero => {
                    report.push(
                        Some(cell_handle),
                        "D-dimensional simplex is affinely dependent",
                    );
                    continue;
                }
            }

            for (vertex, point) in &finite_vertices {
                if cell.vertices().contains(vertex) {
                    continue;
                }
                let sphere = nd_sign(
                    evaluator,
                    hyperlimit::insphere_d(&simplex, point.coordinates(), evaluator.policy()),
                    "D-dimensional in-sphere",
                );
                let sphere = match sphere {
                    Ok(sphere) => sphere,
                    Err(error) => {
                        report.push_error(cell_handle, error);
                        continue;
                    }
                };
                if sphere == Sign::Zero {
                    report.cospherical_boundary_count += 1;
                } else if sphere == insphere_inside_sign(self.dimension, orientation) {
                    report.push(
                        Some(cell_handle),
                        "D-dimensional simplex violates empty-sphere legality",
                    );
                }
            }
        }
        report
    }

    /// Build the finite-cell report and return its first violation as an
    /// error. An undecided predicate retains its refinement request. To
    /// inspect all violations and their cell handles, use
    /// [`Self::validate_geometric_report`].
    pub fn validate_geometric(
        &self,
        context: &TriangulationContext,
    ) -> Result<TriangulationOutcome<()>> {
        let evaluator = PredicateEvaluator::new(context);
        let report = self.validate_geometric_report_inner(&evaluator);
        if let Some(violation) = report.violations().first() {
            if let Some(predicate) = violation.undecided_predicate() {
                return Err(Error::PredicateUndecided {
                    predicate: tds_validation_reason(predicate),
                    refinement: violation.refinement(),
                });
            }
            return Err(Error::InvalidInput {
                reason: tds_validation_reason(violation.reason()),
            });
        }
        Ok(evaluator.finish(()))
    }

    /// Validates arity, handles, distinctness, finite/infinite status, and
    /// reciprocity of supplied neighbor links for every full cell.
    pub fn validate_combinatorial(&self) -> Result<()> {
        let report = self.validate_combinatorial_report();
        if let Some(violation) = report.violations().first() {
            return Err(Error::InvalidInput {
                reason: tds_validation_reason(violation.reason()),
            });
        }
        Ok(())
    }

    /// Test whether every handle in a checked facet names a vertex with coordinates.
    fn facet_key_is_finite(&self, key: &FacetKey) -> bool {
        key.vertices()
            .iter()
            .all(|vertex| self.vertices[vertex.index()].point().is_some())
    }

    /// Compare induced parities for a two-cell incidence. Other degrees are handled by the caller.
    fn adjacent_facets_have_opposite_orientation(
        &self,
        key: &FacetKey,
        incidences: &[(CellHandle, usize)],
    ) -> bool {
        let Some((first_cell, first_slot)) = incidences.first() else {
            return true;
        };
        let Some((second_cell, second_slot)) = incidences.get(1) else {
            return true;
        };
        let first = self
            .cell(*first_cell)
            .map(|cell| induced_facet_orientation(cell, *first_slot, key));
        let second = self
            .cell(*second_cell)
            .map(|cell| induced_facet_orientation(cell, *second_slot, key));
        matches!((first, second), (Some(a), Some(b)) if a != b)
    }
}

/// Combinatorially validated table. Construction and decoding check the
/// same incidence conditions. Call [`TriangulationDataStructureD::validate_manifold`]
/// and [`TriangulationDataStructureD::validate_geometric`] separately for
/// local facet and finite-cell checks.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct TriangulationD {
    /// Combinatorially checked cell and vertex tables, also checked on deserialization.
    #[cfg_attr(
        feature = "serde",
        serde(deserialize_with = "deserialize_validated_tds")
    )]
    tds: TriangulationDataStructureD,
}

/// Recheck the combinatorial contract of a wrapped TDS after decoding its tables.
#[cfg(feature = "serde")]
fn deserialize_validated_tds<'de, D: serde::Deserializer<'de>>(
    deserializer: D,
) -> std::result::Result<TriangulationDataStructureD, D::Error> {
    let tds = <TriangulationDataStructureD as serde::Deserialize>::deserialize(deserializer)?;
    tds.validate_combinatorial()
        .map_err(serde::de::Error::custom)?;
    Ok(tds)
}

impl TriangulationD {
    /// Constructs a triangulation wrapper after combinatorial validation.
    pub fn new(tds: TriangulationDataStructureD) -> Result<Self> {
        tds.validate_combinatorial()?;
        Ok(Self { tds })
    }

    /// Borrows the underlying TDS.
    pub const fn tds(&self) -> &TriangulationDataStructureD {
        &self.tds
    }
}

/// D-dimensional simplex expressed as point indices.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Simplex {
    /// Point indices in supplied order, used for oriented predicates.
    indices: Vec<usize>,
}

impl Simplex {
    /// Retain the supplied slot order without checking arity, bounds or uniqueness.
    pub fn new(indices: Vec<usize>) -> Self {
        Self { indices }
    }

    /// Borrow simplex point indices.
    pub fn indices(&self) -> &[usize] {
        &self.indices
    }
}

/// Reject the first arity, vertex bounds or repeated-handle defect before inserting a cell.
fn validate_tds_cell_shape(cell: &Cell, vertex_count: usize, dimension: usize) -> Result<()> {
    if cell.vertices.len().checked_sub(1) != Some(dimension) {
        return Err(Error::InvalidInput {
            reason: "TDS cell has wrong arity",
        });
    }
    if cell.neighbors.len().checked_sub(1) != Some(dimension) {
        return Err(Error::InvalidInput {
            reason: "TDS cell has wrong neighbor arity",
        });
    }
    for (offset, vertex) in cell.vertices.iter().enumerate() {
        if vertex.index() >= vertex_count {
            return Err(Error::InvalidInput {
                reason: "TDS cell vertex handle out of bounds",
            });
        }
        if cell.vertices[..offset].contains(vertex) {
            return Err(Error::InvalidInput {
                reason: "TDS cell repeats a vertex handle",
            });
        }
    }
    Ok(())
}

/// Collect all arity and vertex-index defects with their cell and optional slot.
fn validate_tds_cell_shape_report(
    cell: &Cell,
    vertex_count: usize,
    dimension: usize,
    cell_handle: CellHandle,
    report: &mut TdsCombinatorialValidationReportD,
) {
    if cell.vertices.len().checked_sub(1) != Some(dimension) {
        report.push(Some(cell_handle), None, "TDS cell has wrong arity");
    }
    if cell.neighbors.len().checked_sub(1) != Some(dimension) {
        report.push(Some(cell_handle), None, "TDS cell has wrong neighbor arity");
    }
    for (offset, vertex) in cell.vertices.iter().enumerate() {
        if vertex.index() >= vertex_count {
            report.push(
                Some(cell_handle),
                Some(offset),
                "TDS cell vertex handle out of bounds",
            );
        }
        if cell.vertices[..offset].contains(vertex) {
            report.push(
                Some(cell_handle),
                Some(offset),
                "TDS cell repeats a vertex handle",
            );
        }
    }
}

/// Require a different adjacent cell with the same opposite facet and a link back across it.
fn validate_reciprocal_neighbor(
    tds: &TriangulationDataStructureD,
    cell_handle: CellHandle,
    slot: usize,
    neighbor_handle: CellHandle,
) -> Result<()> {
    let Some(cell) = tds.cell(cell_handle) else {
        return Err(Error::InvalidInput {
            reason: "TDS reciprocal check references missing cell",
        });
    };
    let Some(neighbor) = tds.cell(neighbor_handle) else {
        return Err(Error::InvalidInput {
            reason: "TDS neighbor handle out of bounds",
        });
    };
    if neighbor_handle == cell_handle {
        return Err(Error::InvalidInput {
            reason: "TDS neighbor references the same cell",
        });
    }
    let facet_vertices = facet_vertex_set(cell, slot);
    let Some(neighbor_slot) =
        neighbor
            .vertices
            .iter()
            .enumerate()
            .find_map(|(candidate_slot, _)| {
                (facet_vertex_set(neighbor, candidate_slot) == facet_vertices)
                    .then_some(candidate_slot)
            })
    else {
        return Err(Error::InvalidInput {
            reason: "TDS neighbor does not share the referenced facet",
        });
    };
    if neighbor.neighbors.get(neighbor_slot) != Some(&Some(cell_handle)) {
        return Err(Error::InvalidInput {
            reason: "TDS neighbor link is not reciprocal",
        });
    }
    Ok(())
}

/// Return the sorted handles remaining after omitting the opposite slot.
fn facet_vertex_set(cell: &Cell, opposite_slot: usize) -> Vec<VertexHandle> {
    let mut vertices = cell
        .vertices
        .iter()
        .enumerate()
        .filter_map(|(slot, vertex)| (slot != opposite_slot).then_some(*vertex))
        .collect::<Vec<_>>();
    vertices.sort_unstable();
    vertices
}

/// Combine the alternating boundary sign with the parity relative to the sorted facet key.
fn induced_facet_orientation(cell: &Cell, opposite_slot: usize, key: &FacetKey) -> bool {
    let face_vertices = cell
        .vertices
        .iter()
        .enumerate()
        .filter_map(|(slot, vertex)| (slot != opposite_slot).then_some(*vertex))
        .collect::<Vec<_>>();
    let parity = permutation_parity_to_key(&face_vertices, key);
    parity ^ (opposite_slot % 2 == 1)
}

/// Return true for an odd permutation of the canonical facet handles.
fn permutation_parity_to_key(vertices: &[VertexHandle], key: &FacetKey) -> bool {
    let positions = vertices
        .iter()
        .map(|vertex| {
            key.vertices()
                .iter()
                .position(|candidate| candidate == vertex)
                .unwrap_or(usize::MAX)
        })
        .collect::<Vec<_>>();
    let mut odd = false;
    for first in 0..positions.len() {
        for second in first + 1..positions.len() {
            if positions[first] > positions[second] {
                odd = !odd;
            }
        }
    }
    odd
}

/// Exact D-dimensional Delaunay complex over finite input points.
///
/// Under strict policy the exhaustive [`delaunay_complex`] builder returns all affinely independent
/// `dimension + 1` point subsets whose
/// circumsphere has no other input point strictly inside. Boundary and
/// cospherical degeneracies are preserved as explicit cells instead of being
/// hidden behind a tie break. The builder returns the weakest predicate certainty with
/// the value. Raw construction and deserialization store the supplied cells. Call
/// [`Self::validate`] to check them under a chosen policy.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct DelaunayComplex {
    /// Ambient dimension used for simplex arity and in-sphere sign.
    dimension: usize,
    /// Finite sites indexed by the cells.
    points: Vec<PointD>,
    /// Full-dimensional candidates. Cospherical sites can produce overlapping cells.
    cells: Vec<Simplex>,
}

/// Report from oracle-backed insertion into a D-dimensional Delaunay complex.
///
/// Conflicts describe the supplied cells. The result comes from a fresh
/// exhaustive enumeration of all sites including the new one. Facets with
/// one conflict incidence need not bound a geometric cavity when cells
/// overlap. Keep the caller's input qualifications and the enclosing receipt.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct DelaunayInsertionReportD {
    /// Index assigned to the appended point in the rebuilt table.
    inserted_vertex: usize,
    /// Input cell count before insertion.
    old_cell_count: usize,
    /// Cell count after exhaustive reconstruction.
    new_cell_count: usize,
    /// Old cells whose open circumsphere contained the inserted point.
    conflict_cells: Vec<Simplex>,
    /// Sorted facets occurring exactly once among the conflict cells.
    boundary_facets: Vec<Vec<usize>>,
    /// Exhaustively rebuilt complex including the inserted site.
    result: DelaunayComplex,
}

/// Candidate bistellar flip on a D-dimensional circuit.
///
/// A local circuit contains `d + 2` vertices and has two complementary
/// triangulations. If `removed_opposite_vertices` has size `p`, the removed
/// side contains the `p` cells formed by deleting each of those vertices from
/// the circuit; the inserted side contains the `q` cells formed by deleting
/// each remaining vertex, with `p + q = d + 2`. The value describes the two
/// sides of a bistellar move but does not mutate a TDS.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct BistellarFlipD {
    /// Point indices of the proposed circuit in caller order.
    vertices: Vec<usize>,
    /// Circuit vertices whose deletion produces the cells to remove.
    removed_opposite_vertices: Vec<usize>,
}

impl BistellarFlipD {
    /// Constructs a circuit flip from all circuit vertices and the removed
    /// side's opposite vertices.
    pub fn new(vertices: Vec<usize>, removed_opposite_vertices: Vec<usize>) -> Self {
        Self {
            vertices,
            removed_opposite_vertices,
        }
    }

    /// Circuit vertices in caller order. Validation sorts a private copy.
    pub fn vertices(&self) -> &[usize] {
        &self.vertices
    }

    /// Vertices opposite the removed side's cells.
    pub fn removed_opposite_vertices(&self) -> &[usize] {
        &self.removed_opposite_vertices
    }
}

/// Outcome of local circuit validation, with mutually exclusive failure modes.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Clone, Debug, Eq, PartialEq)]
enum FlipDecisionD {
    /// The circuit passed and all proposed spheres have empty interiors.
    Legal,
    /// The circuit passed but a proposed sphere contains another site.
    Blocked,
    /// A prerequisite failed or a required predicate remained undecided.
    Failed(
        /// Diagnostic preventing a legality decision.
        ValidationFailureD,
    ),
}

/// Local circuit report. Read the enclosing outcome for certainty.
/// Deserializing a report does not revalidate its sites or incidence.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct BistellarFlipReportD {
    /// Requested number of deletion simplices on the removed side.
    p: usize,
    /// Size of the complementary side, saturated at zero for malformed input.
    q: usize,
    /// Incumbent cells certified by the local incidence and circuit checks when completed.
    removed_cells: Vec<Simplex>,
    /// Proposed replacement cells when structural and predicate checks completed.
    inserted_cells: Vec<Simplex>,
    /// Local verdict or diagnostic that prevented one.
    decision: FlipDecisionD,
}

/// Report from applying a validated flip to the exact complex oracle.
///
/// The mutation is functional: the original complex is left untouched, the
/// removed cells are replaced with inserted cells, and the result is validated
/// before it is returned. This is the smallest safe topology rewrite layer
/// before a mutable TDS scheduler exists.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct BistellarFlipApplyReportD {
    /// Circuit and empty-sphere decisions used to authorize the exchange.
    validation: BistellarFlipReportD,
    /// Rewritten complex after validating all retained and inserted cells.
    result: DelaunayComplex,
}

impl BistellarFlipApplyReportD {
    /// Validation report that justified the rewrite.
    pub const fn validation(&self) -> &BistellarFlipReportD {
        &self.validation
    }

    /// Exact complex after the flip rewrite.
    pub const fn result(&self) -> &DelaunayComplex {
        &self.result
    }
}

impl BistellarFlipReportD {
    /// Number of cells removed by the candidate flip.
    pub const fn p(&self) -> usize {
        self.p
    }

    /// Number of cells inserted by the candidate flip.
    pub const fn q(&self) -> usize {
        self.q
    }

    /// Cells that would be removed.
    pub fn removed_cells(&self) -> &[Simplex] {
        &self.removed_cells
    }

    /// Cells that would be inserted.
    pub fn inserted_cells(&self) -> &[Simplex] {
        &self.inserted_cells
    }

    /// Whether the circuit passed but an inserted sphere contained a site under the selected policy.
    pub const fn blocks_delaunay(&self) -> bool {
        matches!(self.decision, FlipDecisionD::Blocked)
    }

    /// A completed circuit decision has no diagnostic, even when blocked.
    const fn failure(&self) -> Option<&ValidationFailureD> {
        match &self.decision {
            FlipDecisionD::Failed(failure) => Some(failure),
            _ => None,
        }
    }

    /// Diagnostic if validation stopped before deciding Delaunay legality.
    pub fn reason(&self) -> Option<&str> {
        self.failure().map(ValidationFailureD::reason)
    }

    /// Required predicate left undecided by the selected policy, if any.
    pub fn undecided_predicate(&self) -> Option<&str> {
        self.failure()
            .and_then(ValidationFailureD::undecided_predicate)
    }

    /// Capability and stage if a required predicate remained undecided.
    pub const fn refinement(&self) -> Option<PredicateRefinement> {
        match self.failure() {
            Some(failure) => failure.refinement(),
            None => None,
        }
    }

    /// Whether the flip passed both structural and local Delaunay checks.
    pub const fn is_valid(&self) -> bool {
        matches!(self.decision, FlipDecisionD::Legal)
    }
}

impl DelaunayInsertionReportD {
    /// Index assigned to the inserted point in the rebuilt complex.
    pub const fn inserted_vertex(&self) -> usize {
        self.inserted_vertex
    }

    /// Number of Delaunay cells before insertion.
    pub const fn old_cell_count(&self) -> usize {
        self.old_cell_count
    }

    /// Number of Delaunay cells after insertion.
    pub const fn new_cell_count(&self) -> usize {
        self.new_cell_count
    }

    /// Old cells with a strictly interior query under the selected policy.
    pub fn conflict_cells(&self) -> &[Simplex] {
        &self.conflict_cells
    }

    /// Sorted index sets occurring exactly once among the conflict facets.
    pub fn boundary_facets(&self) -> &[Vec<usize>] {
        &self.boundary_facets
    }

    /// Exhaustive result after insertion, subject to the enclosing certainty.
    pub const fn result(&self) -> &DelaunayComplex {
        &self.result
    }
}

impl DelaunayComplex {
    /// Store the supplied dimension, sites and cells without validation.
    pub fn from_parts(dimension: usize, points: Vec<PointD>, cells: Vec<Simplex>) -> Self {
        Self {
            dimension,
            points,
            cells,
        }
    }

    /// Return the ambient dimension.
    pub const fn dimension(&self) -> usize {
        self.dimension
    }

    /// Borrow input points.
    pub fn points(&self) -> &[PointD] {
        &self.points
    }

    /// Borrow the stored cells, including unchecked cells supplied to [`Self::from_parts`].
    pub fn cells(&self) -> &[Simplex] {
        &self.cells
    }

    /// Validate cell arity, index bounds, affine independence, and empty spheres.
    ///
    /// After site validation, each cell needs exactly `dimension + 1`
    /// indices. [`Error::InvalidSimplex`] retains expected and actual counts
    /// for a wrong arity before any index into that cell is followed.
    /// A positive dimension with no sites and no cells passes. A subset of
    /// legal cells or repeated legal cells can also pass. This check proves
    /// neither coverage nor unique incidence. One interior site disproves
    /// emptiness even when an earlier boundary test is unresolved.
    pub fn validate(&self, context: &TriangulationContext) -> Result<TriangulationOutcome<()>> {
        let evaluator = PredicateEvaluator::new(context);
        self.validate_inner(&evaluator)?;
        Ok(evaluator.finish(()))
    }

    /// Check point distinctness, simplex shape, affine rank and empty spheres in one policy context.
    fn validate_inner(&self, evaluator: &PredicateEvaluator) -> Result<()> {
        validate_points(evaluator, &self.points, self.dimension)?;
        for cell in &self.cells {
            validate_simplex_shape(cell, self.points.len(), self.dimension)?;
            let orientation = simplex_orientation(evaluator, &self.points, cell.indices())?;
            if orientation == Sign::Zero {
                return Err(Error::InvalidInput {
                    reason: "D-dimensional simplex is affinely dependent",
                });
            }
            validate_empty_sphere(evaluator, &self.points, cell.indices(), orientation)?;
        }
        Ok(())
    }

    /// Check a new distinct site and validate the supplied complex, then
    /// classify each old cell and rebuild from the extended site table.
    /// The old table may be empty if it declares a positive dimension.
    /// Every old conflict decision is required to report the actual set.
    /// The returned certainty covers the checks and the rebuild together.
    pub fn insert_point_oracle(
        &self,
        context: &TriangulationContext,
        point: PointD,
    ) -> Result<TriangulationOutcome<DelaunayInsertionReportD>> {
        let evaluator = PredicateEvaluator::new(context);
        let report = self.insert_point_oracle_inner(&evaluator, point)?;
        Ok(evaluator.finish(report))
    }

    /// Validate the source, record strict sphere conflicts and rebuild all cells with the appended site.
    fn insert_point_oracle_inner(
        &self,
        evaluator: &PredicateEvaluator,
        point: PointD,
    ) -> Result<DelaunayInsertionReportD> {
        if point.dimension() != self.dimension {
            return Err(Error::InvalidInput {
                reason: "D-dimensional points must share one ambient dimension",
            });
        }
        for existing in &self.points {
            if point_d_equal(evaluator, existing, &point)? {
                return Err(Error::InvalidInput {
                    reason: "duplicate D-dimensional points are not supported",
                });
            }
        }
        self.validate_inner(evaluator)?;

        let inserted_vertex = self.points.len();
        let conflict_cells = self.conflict_cells_for_point(evaluator, &point)?;
        let boundary_facets = conflict_boundary_facets(&conflict_cells);
        let mut points = self.points.clone();
        points.push(point);
        let result = delaunay_complex_inner(evaluator, &points)?;
        Ok(DelaunayInsertionReportD {
            inserted_vertex,
            old_cell_count: self.cells.len(),
            new_cell_count: result.cells.len(),
            conflict_cells,
            boundary_facets,
            result,
        })
    }

    /// Validates a raw bistellar flip without mutating the complex.
    ///
    /// The removed cells must form the complete star of their shared face,
    /// and the complementary face must be absent. Alternating orientation
    /// minors certify the two sign classes of the affine dependence, so the
    /// exchange preserves the circuit hull. The inserted cells must also
    /// pass empty-sphere checks for Delaunay legality. On raw input these
    /// are local checks; global coverage is a separate property.
    /// All circuit minors are required. A single occupied replacement
    /// sphere blocks the exchange and preserves both cell lists. An
    /// unresolved required sign instead returns a named diagnostic and
    /// empty lists. Read the enclosing certainty for any terminal decision.
    pub fn validate_bistellar_flip(
        &self,
        context: &TriangulationContext,
        flip: &BistellarFlipD,
    ) -> TriangulationOutcome<BistellarFlipReportD> {
        let evaluator = PredicateEvaluator::new(context);
        let report = self
            .validate_bistellar_flip_inner(&evaluator, flip)
            .unwrap_or_else(|error| BistellarFlipReportD {
                p: flip.removed_opposite_vertices.len(),
                q: flip
                    .vertices
                    .len()
                    .saturating_sub(flip.removed_opposite_vertices.len()),
                removed_cells: Vec::new(),
                inserted_cells: Vec::new(),
                decision: FlipDecisionD::Failed(ValidationFailureD::from_error(error)),
            });
        evaluator.finish(report)
    }

    /// Applies a validated flip functionally and returns the rewritten complex.
    ///
    /// The rewrite uses exact cell-set comparison, rejects Delaunay-blocked
    /// candidates, replaces the removed side with the inserted side, and
    /// validates the resulting complex before returning it. Topology-changing
    /// decisions share the caller's evaluator. Inspect the returned certainty
    /// to determine whether the approximate terminal was consumed.
    pub fn flip_oracle(
        &self,
        context: &TriangulationContext,
        flip: &BistellarFlipD,
    ) -> Result<TriangulationOutcome<BistellarFlipApplyReportD>> {
        let evaluator = PredicateEvaluator::new(context);
        let report = self.flip_oracle_inner(&evaluator, flip)?;
        Ok(evaluator.finish(report))
    }

    /// Replace a legal circuit star and recheck every result cell using the same certainty accumulator.
    fn flip_oracle_inner(
        &self,
        evaluator: &PredicateEvaluator,
        flip: &BistellarFlipD,
    ) -> Result<BistellarFlipApplyReportD> {
        let validation = self.validate_bistellar_flip_inner(evaluator, flip)?;
        if validation.blocks_delaunay() {
            return Err(Error::InvalidInput {
                reason: "D-dimensional flip is blocked by an occupied replacement sphere",
            });
        }

        let mut cells = self
            .cells
            .iter()
            .filter(|cell| {
                !validation
                    .removed_cells()
                    .iter()
                    .any(|removed| simplex_indices_equal(cell.indices(), removed.indices()))
            })
            .cloned()
            .collect::<Vec<_>>();
        cells.extend(validation.inserted_cells().iter().cloned());
        canonicalize_simplex_list(&mut cells);
        let result = DelaunayComplex::from_parts(self.dimension, self.points.clone(), cells);
        result.validate_inner(evaluator)?;
        Ok(BistellarFlipApplyReportD { validation, result })
    }

    /// Verify local incidence and the affine sign partition, then report whether any replacement sphere is occupied.
    fn validate_bistellar_flip_inner(
        &self,
        evaluator: &PredicateEvaluator,
        flip: &BistellarFlipD,
    ) -> Result<BistellarFlipReportD> {
        if self.points.is_empty() || self.dimension == 0 {
            return Err(Error::InvalidInput {
                reason: "D-dimensional flip requires a nonempty complex",
            });
        }
        let mut vertices = flip.vertices.clone();
        vertices.sort_unstable();
        if vertices.len().checked_sub(2) != Some(self.dimension) {
            return Err(Error::InvalidInput {
                reason: "D-dimensional flip circuit has wrong arity",
            });
        }
        if vertices.windows(2).any(|pair| pair[0] == pair[1]) {
            return Err(Error::InvalidInput {
                reason: "D-dimensional flip circuit repeats a vertex",
            });
        }
        if vertices.iter().any(|&vertex| vertex >= self.points.len()) {
            return Err(Error::InvalidInput {
                reason: "D-dimensional flip circuit vertex out of bounds",
            });
        }
        if self
            .points
            .iter()
            .any(|point| point.dimension() != self.dimension)
        {
            return Err(Error::InvalidInput {
                reason: "D-dimensional points must share one ambient dimension",
            });
        }
        let mut removed_opposite = flip.removed_opposite_vertices.clone();
        removed_opposite.sort_unstable();
        if removed_opposite.is_empty() || removed_opposite.len() >= vertices.len() {
            return Err(Error::InvalidInput {
                reason: "D-dimensional flip has invalid p/q arity",
            });
        }
        if removed_opposite.windows(2).any(|pair| pair[0] == pair[1]) {
            return Err(Error::InvalidInput {
                reason: "D-dimensional flip repeats a removed opposite vertex",
            });
        }
        if removed_opposite
            .iter()
            .any(|vertex| vertices.binary_search(vertex).is_err())
        {
            return Err(Error::InvalidInput {
                reason: "D-dimensional flip opposite vertex is outside the circuit",
            });
        }

        let inserted_opposite = vertices
            .iter()
            .copied()
            .filter(|vertex| removed_opposite.binary_search(vertex).is_err())
            .collect::<Vec<_>>();
        let removed_cells = cells_from_opposite_vertices(&vertices, &removed_opposite);
        let inserted_cells = cells_from_opposite_vertices(&vertices, &inserted_opposite);
        self.validate_flip_star(&removed_cells, &inserted_opposite, &removed_opposite)?;

        let blocks_delaunay = certified_first(evaluator, |evaluator| {
            // The unique affine dependence has coefficients proportional to
            // (-1)^slot times the corresponding oriented deletion minor. Moving
            // the inserted side to the other side of the relation makes every
            // normalized coefficient have the same nonzero sign.
            let mut common_sign = None;
            let mut blocks_delaunay = false;
            let mut missing_sphere = None;
            for (inserted, opposite, cells) in [
                (true, &inserted_opposite, &inserted_cells),
                (false, &removed_opposite, &removed_cells),
            ] {
                for (&vertex, cell) in opposite.iter().zip(cells) {
                    let orientation = simplex_orientation(evaluator, &self.points, cell.indices())?;
                    if orientation == Sign::Zero {
                        return Err(Error::InvalidInput {
                            reason: if inserted {
                                "D-dimensional flip inserted cell is affinely dependent"
                            } else {
                                "D-dimensional flip removed cell is affinely dependent"
                            },
                        });
                    }
                    let slot = vertices.partition_point(|&index| index < vertex);
                    let sign = if (slot % 2 == 1) ^ inserted {
                        orientation.reversed()
                    } else {
                        orientation
                    };
                    if common_sign
                        .replace(sign)
                        .is_some_and(|previous| previous != sign)
                    {
                        return Err(Error::InvalidInput {
                            reason: "D-dimensional flip sides do not partition the affine circuit",
                        });
                    }
                    // All deletion minors are required for the circuit, but
                    // one occupied replacement sphere blocks the entire exchange.
                    if inserted && !blocks_delaunay {
                        let empty =
                            empty_sphere_pass(evaluator, &self.points, cell.indices(), orientation);
                        blocks_delaunay =
                            candidate_decision(empty, &mut missing_sphere)? == Some(false);
                    }
                }
            }
            if !blocks_delaunay && let Some(error) = missing_sphere {
                return Err(error);
            }

            Ok(blocks_delaunay)
        })?;

        Ok(BistellarFlipReportD {
            p: removed_cells.len(),
            q: inserted_cells.len(),
            removed_cells,
            inserted_cells,
            decision: if blocks_delaunay {
                FlipDecisionD::Blocked
            } else {
                FlipDecisionD::Legal
            },
        })
    }

    /// Collect input cells whose open circumsphere contains the new site under the evaluator's policy.
    fn conflict_cells_for_point(
        &self,
        evaluator: &PredicateEvaluator,
        point: &PointD,
    ) -> Result<Vec<Simplex>> {
        let mut conflicts = Vec::new();
        for cell in &self.cells {
            let orientation = simplex_orientation(evaluator, &self.points, cell.indices())?;
            let sphere = insphere_sign_for_query(
                evaluator,
                &simplex_coordinates(&self.points, cell.indices()),
                point,
            )?;
            if sphere == insphere_inside_sign(self.dimension, orientation) {
                conflicts.push(cell.clone());
            }
        }
        Ok(conflicts)
    }

    /// Check that exactly the requested cells meet the old interior face,
    /// each once, and that no retained simplex already contains the new face.
    fn validate_flip_star(
        &self,
        removed: &[Simplex],
        old_face: &[usize],
        new_face: &[usize],
    ) -> Result<()> {
        let mut present = vec![false; removed.len()];
        let mut extra_incidence = false;
        let mut new_face_present = false;
        for cell in &self.cells {
            let indices = cell.indices();
            if old_face.iter().all(|index| indices.contains(index)) {
                match removed
                    .iter()
                    .position(|target| simplex_indices_equal(indices, target.indices()))
                {
                    Some(slot) => extra_incidence |= std::mem::replace(&mut present[slot], true),
                    None => extra_incidence = true,
                }
            }
            new_face_present |= new_face.iter().all(|index| indices.contains(index));
        }
        if present.contains(&false) {
            return Err(Error::InvalidInput {
                reason: "D-dimensional flip removed cell is not present",
            });
        }
        if extra_incidence || new_face_present {
            return Err(Error::InvalidInput {
                reason: "D-dimensional flip conflicts with existing incident cells",
            });
        }
        Ok(())
    }
}

/// Enumerate full-dimensional Delaunay candidates under the selected policy.
///
/// Supply a nonempty slice of distinct sites of one positive dimension.
/// A single unequal coordinate proves distinctness. If the sites cannot
/// span a full cell, the result keeps all sites and has no cells. Ties can
/// yield overlapping simplices. A missing required sign is an error.
///
/// Enumerates all `dimension + 1` point subsets. Each candidate must pass the
/// orientation and empty-sphere predicates under the caller's policy. Strict
/// evaluation propagates required undecided signs. An approximate terminal qualifies
/// the entire result when consumed. Candidate indices occupy one reusable
/// buffer of `dimension + 1` slots. Work and retained output can still grow
/// with the number of subsets, for example on independent cospherical sites.
pub fn delaunay_complex(
    context: &TriangulationContext,
    points: &[PointD],
) -> Result<TriangulationOutcome<DelaunayComplex>> {
    let evaluator = PredicateEvaluator::new(context);
    let complex = delaunay_complex_inner(&evaluator, points)?;
    Ok(evaluator.finish(complex))
}

/// Enumerate full-dimensional subsets lexicographically and retain every independent empty-sphere simplex.
fn delaunay_complex_inner(
    evaluator: &PredicateEvaluator,
    points: &[PointD],
) -> Result<DelaunayComplex> {
    let dimension = infer_dimension(points)?;
    validate_points(evaluator, points, dimension)?;

    if points.len() <= dimension {
        return Ok(DelaunayComplex::from_parts(
            dimension,
            points.to_vec(),
            Vec::new(),
        ));
    }

    let mut cells = Vec::new();
    let mut indices: Vec<_> = (0..=dimension).collect();
    loop {
        let orientation = simplex_orientation(evaluator, points, &indices)?;
        if orientation != Sign::Zero
            && simplex_has_empty_sphere(evaluator, points, &indices, orientation)?
        {
            cells.push(Simplex::new(indices.clone()));
        }
        if !advance_combination(&mut indices, points.len()) {
            break;
        }
    }

    // Each emitted cell already passed the same checks as validate under
    // this evaluator. Keep its receipt without repeating those predicates.
    Ok(DelaunayComplex::from_parts(
        dimension,
        points.to_vec(),
        cells,
    ))
}

/// Read the coordinate count of the first site, rejecting empty input and dimension zero.
fn infer_dimension(points: &[PointD]) -> Result<usize> {
    let Some(first) = points.first() else {
        return Err(Error::InvalidInput {
            reason: "D-dimensional Delaunay input must contain at least one point",
        });
    };
    if first.dimension() == 0 {
        return Err(Error::InvalidInput {
            reason: "D-dimensional points must have at least one coordinate",
        });
    }
    Ok(first.dimension())
}

/// Require one positive dimension and pairwise unequal sites, propagating unresolved equalities.
fn validate_points(
    evaluator: &PredicateEvaluator,
    points: &[PointD],
    dimension: usize,
) -> Result<()> {
    if dimension == 0 {
        return Err(Error::InvalidInput {
            reason: "D-dimensional points must have at least one coordinate",
        });
    }
    for point in points {
        if point.dimension() != dimension {
            return Err(Error::InvalidInput {
                reason: "D-dimensional points must share one ambient dimension",
            });
        }
    }
    for first in 0..points.len() {
        for second in first + 1..points.len() {
            if point_d_equal(evaluator, &points[first], &points[second])? {
                return Err(Error::InvalidInput {
                    reason: "duplicate D-dimensional points are not supported",
                });
            }
        }
    }
    Ok(())
}

/// Search for a complete certified answer before authorizing a terminal.
/// Retry only unresolved predicate decisions, preserving the caller's
/// sticky certainty and propagating resource or shape failures immediately.
fn certified_first(
    evaluator: &PredicateEvaluator,
    evaluate: impl Fn(&PredicateEvaluator) -> Result<bool>,
) -> Result<bool> {
    if evaluator.policy() != hyperlimit::PredicatePolicy::STRICT {
        let strict = TriangulationContext::new(hyperlimit::PredicatePolicy::STRICT);
        match evaluate(&PredicateEvaluator::new(&strict)) {
            Err(error) if error.is_deferrable_predicate() => {}
            result => return result,
        }
    }
    evaluate(evaluator)
}

/// A single false witness disproves the conjunction. Without one,
/// every decision is required, so propagate the first missing proof.
fn all_satisfied(checks: impl Iterator<Item = Result<bool>>) -> Result<bool> {
    let mut undecided = None;
    for check in checks {
        if candidate_decision(check, &mut undecided)? == Some(false) {
            return Ok(false);
        }
    }
    undecided.map_or(Ok(true), Err)
}

/// One unequal coordinate proves distinctness even if earlier comparisons
/// stalled. Equal sites require all coordinates under the selected policy.
fn point_d_equal(evaluator: &PredicateEvaluator, left: &PointD, right: &PointD) -> Result<bool> {
    if left.dimension() != right.dimension() {
        return Ok(false);
    }
    let pairs = left.coordinates().iter().zip(right.coordinates());
    certified_first(evaluator, |evaluator| {
        all_satisfied(pairs.clone().map(|(left, right)| {
            if let (Some(left), Some(right)) =
                (left.exact_rational_ref(), right.exact_rational_ref())
            {
                return Ok(left == right);
            }
            if left == right {
                return Ok(true);
            }
            Ok(evaluator.decide(
                hyperlimit::compare_reals(left, right, evaluator.policy()),
                "D-dimensional point equality",
            )? == std::cmp::Ordering::Equal)
        }))
    })
}

/// Check simplex arity and require distinct indices into the point table.
fn validate_simplex_shape(simplex: &Simplex, point_count: usize, dimension: usize) -> Result<()> {
    let expected = dimension.checked_add(1).ok_or(Error::InvalidInput {
        reason: "simplex arity exceeds the index range",
    })?;
    let actual = simplex.indices.len();
    if actual != expected {
        return Err(Error::InvalidSimplex(
            hyperlimit::error::SimplexError::VertexCount { expected, actual },
        ));
    }
    for (offset, &index) in simplex.indices.iter().enumerate() {
        if index >= point_count {
            return Err(Error::InvalidInput {
                reason: "D-dimensional simplex index out of bounds",
            });
        }
        if simplex.indices[..offset].contains(&index) {
            return Err(Error::InvalidInput {
                reason: "D-dimensional simplex repeats a point index",
            });
        }
    }
    Ok(())
}

/// Return a validation error if a nonincident site lies strictly inside the oriented simplex sphere.
fn validate_empty_sphere(
    evaluator: &PredicateEvaluator,
    points: &[PointD],
    simplex: &[usize],
    orientation: Sign,
) -> Result<()> {
    if !simplex_has_empty_sphere(evaluator, points, simplex, orientation)? {
        return Err(Error::InvalidInput {
            reason: "D-dimensional simplex violates empty-sphere legality",
        });
    }
    Ok(())
}

/// Any interior witness excludes the simplex. Boundary ties are allowed.
fn simplex_has_empty_sphere(
    evaluator: &PredicateEvaluator,
    points: &[PointD],
    simplex: &[usize],
    orientation: Sign,
) -> Result<bool> {
    certified_first(evaluator, |evaluator| {
        empty_sphere_pass(evaluator, points, simplex, orientation)
    })
}

/// Scan nonincident sites under one policy, gathering coordinate rows
/// once per pass. A flip can search several spheres before retrying.
fn empty_sphere_pass(
    evaluator: &PredicateEvaluator,
    points: &[PointD],
    simplex: &[usize],
    orientation: Sign,
) -> Result<bool> {
    if simplex.len() == points.len() {
        return Ok(true);
    }
    let coordinates = simplex_coordinates(points, simplex);
    let queries = points
        .iter()
        .enumerate()
        .filter(|(index, _)| !simplex.contains(index));
    all_satisfied(queries.map(|(_, query)| {
        let sphere = insphere_sign_for_query(evaluator, &coordinates, query)?;
        Ok(sphere != insphere_inside_sign(query.dimension(), orientation))
    }))
}

/// Convert a nonzero first-vertex orientation to the interior sign of
/// [`hyperlimit::insphere_d`]. A zero orientation cannot define a sphere.
fn insphere_inside_sign(dimension: usize, orientation: Sign) -> Sign {
    // The lifted determinant's inside sign alternates with dimension under the
    // row layout `[x_0, ..., x_(d-1), ||x||^2, 1]`. The 2D case matches the usual
    // in-circle orientation, while 3D reverses it. Keeping that convention
    // explicit here prevents higher-dimensional code from inheriting an
    // accidental 2D-only sign rule.
    if dimension.is_multiple_of(2) {
        orientation
    } else {
        orientation.reversed()
    }
}

/// Gather coordinates in the supplied index order and consume the orientation decision.
fn simplex_orientation(
    evaluator: &PredicateEvaluator,
    points: &[PointD],
    simplex: &[usize],
) -> Result<Sign> {
    let coordinates = simplex_coordinates(points, simplex);
    nd_sign(
        evaluator,
        hyperlimit::orient_d(&coordinates, evaluator.policy()),
        "D-dimensional orientation",
    )
}

/// Copy coordinate rows in simplex order for use by the determinant kernels.
fn simplex_coordinates(points: &[PointD], simplex: &[usize]) -> Vec<Vec<Real>> {
    simplex
        .iter()
        .map(|&index| points[index].coordinates.clone())
        .collect()
}

/// Consume an in-sphere decision for a query which need not belong to the point table.
fn insphere_sign_for_query(
    evaluator: &PredicateEvaluator,
    coordinates: &[Vec<Real>],
    query: &PointD,
) -> Result<Sign> {
    nd_sign(
        evaluator,
        hyperlimit::insphere_d(coordinates, query.coordinates(), evaluator.policy()),
        "D-dimensional in-sphere",
    )
}

/// Count sorted facets by incidence and return those occurring just once in the conflict cells.
fn conflict_boundary_facets(conflict_cells: &[Simplex]) -> Vec<Vec<usize>> {
    let mut counts = BTreeMap::<Vec<usize>, usize>::new();
    for cell in conflict_cells {
        for slot in 0..cell.indices().len() {
            let mut facet = cell
                .indices()
                .iter()
                .enumerate()
                .filter_map(|(index, vertex)| (index != slot).then_some(*vertex))
                .collect::<Vec<_>>();
            facet.sort_unstable();
            *counts.entry(facet).or_insert(0) += 1;
        }
    }
    counts
        .into_iter()
        .filter_map(|(facet, count)| (count == 1).then_some(facet))
        .collect()
}

/// Form each deletion simplex in circuit order by omitting the specified opposite vertex.
fn cells_from_opposite_vertices(vertices: &[usize], opposite_vertices: &[usize]) -> Vec<Simplex> {
    opposite_vertices
        .iter()
        .map(|opposite| {
            Simplex::new(
                vertices
                    .iter()
                    .copied()
                    .filter(|vertex| vertex != opposite)
                    .collect(),
            )
        })
        .collect()
}

/// Compare vertex multiplicities irrespective of local ordering.
fn simplex_indices_equal(left: &[usize], right: &[usize]) -> bool {
    let mut left = left.to_vec();
    let mut right = right.to_vec();
    left.sort_unstable();
    right.sort_unstable();
    left == right
}

/// Sort cells and their vertex indices for deterministic flip replay, preserving multiplicity.
fn canonicalize_simplex_list(cells: &mut [Simplex]) {
    for cell in cells.iter_mut() {
        cell.indices.sort_unstable();
    }
    cells.sort_by(|left, right| left.indices.cmp(&right.indices));
}

/// Preserve malformed determinant inputs as typed shape errors.
/// Public constructors validate dimensions and arity before this point.
/// Only a well-shaped determinant can consume certainty or request refinement.
fn nd_sign(
    evaluator: &PredicateEvaluator,
    outcome: std::result::Result<
        hyperlimit::PredicateOutcome<hyperlimit::Sign>,
        hyperlimit::error::SimplexError,
    >,
    predicate: &'static str,
) -> Result<Sign> {
    let outcome = outcome.map_err(Error::InvalidSimplex)?;
    evaluator
        .decide(outcome, predicate)
        .map(map_hyperlimit_nd_sign)
}

/// Translate the three decided determinant signs to the triangulation sign type.
fn map_hyperlimit_nd_sign(sign: hyperlimit::Sign) -> Sign {
    match sign {
        hyperlimit::Sign::Negative => Sign::Negative,
        hyperlimit::Sign::Zero => Sign::Zero,
        hyperlimit::Sign::Positive => Sign::Positive,
    }
}

/// Extract a stable message for a report while its caller preserves any undecided predicate identity.
fn error_reason(error: Error) -> &'static str {
    match error {
        Error::ReservationFailed { operation, .. } => operation,
        Error::CollinearLineCountOverflow => "collinear line count exceeds u32",
        Error::EarcutCounterOverflow => "earcut diagnostic count exceeds u64",
        Error::Scalar(_) => "exact coordinate construction failed",
        Error::PredicateUndecided { predicate, .. } => predicate,
        Error::InvalidInput { reason } => reason,
        Error::InvalidRingIndex(_) => "invalid ring vertex reference",
        Error::InvalidSimplex(_) => "invalid simplex shape",
        Error::NoEarFound => "no valid polygon ear could be found",
        Error::UnsupportedFeature { feature } => feature,
    }
}

/// Map a first violation to its static error message, with a fallback for unknown text.
fn tds_validation_reason(reason: &str) -> &'static str {
    match reason {
        "D-dimensional TDS dimension must be positive" => {
            "D-dimensional TDS dimension must be positive"
        }
        "TDS has more than one infinite vertex" => "TDS has more than one infinite vertex",
        "TDS vertex infinite status and point payload disagree" => {
            "TDS vertex infinite status and point payload disagree"
        }
        "TDS vertex dimension does not match ambient dimension" => {
            "TDS vertex dimension does not match ambient dimension"
        }
        "TDS cell has wrong arity" => "TDS cell has wrong arity",
        "TDS cell has wrong neighbor arity" => "TDS cell has wrong neighbor arity",
        "TDS cell vertex handle out of bounds" => "TDS cell vertex handle out of bounds",
        "TDS cell repeats a vertex handle" => "TDS cell repeats a vertex handle",
        "TDS cell finite/infinite status does not match vertices" => {
            "TDS cell finite/infinite status does not match vertices"
        }
        "TDS reciprocal check references missing cell" => {
            "TDS reciprocal check references missing cell"
        }
        "TDS neighbor references the same cell" => "TDS neighbor references the same cell",
        "TDS neighbor handle out of bounds" => "TDS neighbor handle out of bounds",
        "TDS neighbor does not share the referenced facet" => {
            "TDS neighbor does not share the referenced facet"
        }
        "TDS neighbor link is not reciprocal" => "TDS neighbor link is not reciprocal",
        "TDS combinatorial validation must pass before manifold validation" => {
            "TDS combinatorial validation must pass before manifold validation"
        }
        "finite facet has boundary degree under closed policy" => {
            "finite facet has boundary degree under closed policy"
        }
        "adjacent cells have the same induced facet orientation" => {
            "adjacent cells have the same induced facet orientation"
        }
        "finite facet has degree greater than two" => "finite facet has degree greater than two",
        "TDS combinatorial validation must pass before geometric validation" => {
            "TDS combinatorial validation must pass before geometric validation"
        }
        "D-dimensional simplex is affinely dependent" => {
            "D-dimensional simplex is affinely dependent"
        }
        "D-dimensional simplex violates empty-sphere legality" => {
            "D-dimensional simplex violates empty-sphere legality"
        }
        "D-dimensional orientation" => "D-dimensional orientation",
        "D-dimensional in-sphere" => "D-dimensional in-sphere",
        _ => "TDS validation failed",
    }
}

/// Advance a sorted k-subset of 0..n in lexicographic order, reusing its
/// slots. The next pivot is the rightmost index with room for its suffix.
fn advance_combination(indices: &mut [usize], n: usize) -> bool {
    let k = indices.len();
    let Some(pivot) = (0..k).rfind(|&slot| indices[slot] < n - k + slot) else {
        return false;
    };
    let first = indices[pivot] + 1;
    for (offset, index) in indices[pivot..].iter_mut().enumerate() {
        *index = first + offset;
    }
    true
}

/// Exact-site fixtures and malformed table regressions for the dynamic oracle.
#[cfg(test)]
mod tests {
    mod witnesses;
    use super::*;
    use crate::Rational;

    /// Policy used by ordinary geometric fixtures and explicit terminal tests.
    const APPROX: TriangulationContext =
        TriangulationContext::new(hyperlimit::PredicatePolicy::APPROXIMATE_512);

    /// Build fixture cells under the approximate policy for tests that inspect geometry alone.
    fn approx_delaunay_complex(points: &[PointD]) -> Result<DelaunayComplex> {
        delaunay_complex(&APPROX, points).map(TriangulationOutcome::into_value)
    }

    /// Lift integer fixture coordinates to exact scalar sites.
    fn p(coords: &[i64]) -> PointD {
        PointD::new(coords.iter().copied().map(Real::from).collect())
    }

    /// Construct a rational fixture coordinate from an integer numerator and a nonzero denominator.
    fn q(numerator: i64, denominator: u64) -> Real {
        Real::from(Rational::fraction(numerator, denominator).unwrap())
    }

    /// Reciprocal links require a distinct cell and an available reverse slot.
    /// Raw tables can retain malformed entries so the report can explain them.
    #[test]
    fn reciprocal_links_require_distinct_cells_and_existing_slots() {
        let vertices = [p(&[0, 0]), p(&[2, 0]), p(&[0, 2]), p(&[2, 2])]
            .map(VertexD::finite)
            .to_vec();
        let first = Cell::new(
            [0, 1, 2].map(VertexHandle::new).to_vec(),
            vec![Some(CellHandle::new(1)), None, None],
        );
        let second = Cell::new([3, 1, 2].map(VertexHandle::new).to_vec(), vec![]);
        let mut tds = TriangulationDataStructureD {
            dimension: 2,
            vertices,
            cells: vec![first, second],
        };
        let report = tds.validate_combinatorial_report();
        assert!(
            report
                .violations()
                .iter()
                .any(|e| e.reason() == "TDS neighbor link is not reciprocal")
        );
        tds.cells.truncate(1);
        tds.cells[0].neighbors[0] = Some(CellHandle::new(0));
        assert_eq!(
            tds.validate_combinatorial(),
            Err(Error::InvalidInput {
                reason: "TDS neighbor references the same cell"
            })
        );
        tds.dimension = usize::MAX;
        assert!(tds.add_cell(Cell::new(vec![], vec![])).is_err());
        assert!(!tds.validate_combinatorial_report().is_valid());
    }

    /// Round-trip a checked table, reject invalid incidence on replay,
    /// and preserve facet identity under reordered handle input.
    #[cfg(feature = "serde")]
    #[test]
    fn serde_checks_wrapped_incidence_and_canonical_facet_order() {
        let tds = TriangulationD::new(TriangulationDataStructureD::new(2).unwrap()).unwrap();
        let encoded = serde_json::to_value(&tds).unwrap();
        assert_eq!(
            serde_json::from_value::<TriangulationD>(encoded.clone()).unwrap(),
            tds
        );
        let mut malformed = encoded;
        malformed["tds"]["dimension"] = 0.into();
        assert!(serde_json::from_value::<TriangulationD>(malformed).is_err());
        let key = serde_json::from_value::<FacetKey>(serde_json::json!([2, 0, 1])).unwrap();
        assert_eq!(
            key,
            FacetKey::new([0, 1, 2].map(VertexHandle::new).to_vec())
        );
        assert_eq!(
            serde_json::to_value(key).unwrap(),
            serde_json::json!([0, 1, 2])
        );
    }

    /// Compare the streaming oracle cursor to independently enumerated bit masks,
    /// including the empty subset and a prefix of a space too large to materialize.
    #[test]
    fn oracle_subset_order_matches_sorted_masks() {
        for n in 0usize..=8 {
            for k in 0..=n {
                let mut expected: Vec<Vec<_>> = (0..1usize << n)
                    .filter(|mask| mask.count_ones() as usize == k)
                    .map(|mask| (0..n).filter(|&i| mask & (1 << i) != 0).collect())
                    .collect();
                expected.sort();
                let mut subset: Vec<_> = (0..k).collect();
                for (i, want) in expected.iter().enumerate() {
                    assert_eq!(&subset, want);
                    assert_eq!(advance_combination(&mut subset, n), i + 1 < expected.len());
                }
            }
        }
        let mut first = [0, 1, 2, 3, 4];
        assert!(advance_combination(&mut first, usize::MAX));
        assert_eq!(first, [0, 1, 2, 3, 5]);
    }

    /// Check the four vertices of a tetrahedron determine one full cell.
    #[test]
    fn tetrahedron_forms_one_exact_3d_cell() {
        let points = vec![p(&[0, 0, 0]), p(&[1, 0, 0]), p(&[0, 1, 0]), p(&[0, 0, 1])];

        let complex = approx_delaunay_complex(&points).unwrap();

        assert_eq!(complex.dimension(), 3);
        assert_eq!(complex.cells().len(), 1);
        assert_eq!(complex.cells()[0].indices(), &[0, 1, 2, 3]);
        complex.validate(&APPROX).unwrap();
    }

    /// Check the five independent sites of a four-simplex survive enumeration.
    #[test]
    fn four_dimensional_simplex_forms_one_cell() {
        let points = vec![
            p(&[0, 0, 0, 0]),
            p(&[1, 0, 0, 0]),
            p(&[0, 1, 0, 0]),
            p(&[0, 0, 1, 0]),
            p(&[0, 0, 0, 1]),
        ];

        let complex = approx_delaunay_complex(&points).unwrap();

        assert_eq!(complex.dimension(), 4);
        assert_eq!(complex.cells().len(), 1);
        complex.validate(&APPROX).unwrap();
    }

    /// Check that the inserted interior site appears in all four tetrahedra of its star.
    #[test]
    fn tetrahedron_with_exact_interior_point_forms_four_star_cells() {
        let points = vec![
            p(&[0, 0, 0]),
            p(&[1, 0, 0]),
            p(&[0, 1, 0]),
            p(&[0, 0, 1]),
            PointD::new(vec![q(1, 4), q(1, 4), q(1, 4)]),
        ];

        let complex = approx_delaunay_complex(&points).unwrap();

        assert_eq!(complex.dimension(), 3);
        assert_eq!(complex.cells().len(), 4);
        assert!(
            complex
                .cells()
                .iter()
                .all(|cell| cell.indices().contains(&4)),
            "interior point should star the original tetrahedron"
        );
        complex.validate(&APPROX).unwrap();
    }

    /// Verify that repeated sites fail point admission before sphere enumeration.
    #[test]
    fn duplicate_nd_points_are_rejected() {
        let error = approx_delaunay_complex(&[p(&[0, 0, 0]), p(&[0, 0, 0])]).unwrap_err();

        assert_eq!(
            error,
            Error::InvalidInput {
                reason: "duplicate D-dimensional points are not supported"
            }
        );
    }

    /// Exercise numeric equality for coincident sites with different scalar expressions.
    #[test]
    fn numeric_duplicate_nd_points_with_distinct_representations_are_rejected() {
        let left = Real::pi() + Real::e();
        let right = Real::e() + Real::pi();
        assert_ne!(left, right);

        let error = approx_delaunay_complex(&[
            PointD::new(vec![left, Real::zero()]),
            PointD::new(vec![right, Real::zero()]),
            p(&[0, 1]),
        ])
        .unwrap_err();

        assert_eq!(
            error,
            Error::InvalidInput {
                reason: "duplicate D-dimensional points are not supported"
            }
        );
    }

    /// Reject a site with the wrong coordinate count before evaluating determinants.
    #[test]
    fn mixed_dimension_points_are_rejected() {
        let error = approx_delaunay_complex(&[p(&[0, 0]), p(&[1, 0, 0])]).unwrap_err();

        assert_eq!(
            error,
            Error::InvalidInput {
                reason: "D-dimensional points must share one ambient dimension"
            }
        );
    }

    /// Check table, arity, handle and finite-status diagnostics on inconsistent raw snapshots.
    #[test]
    fn malformed_tds_snapshots_report_every_structural_contract() {
        let metadata_invalid = TriangulationDataStructureD {
            dimension: 0,
            vertices: vec![
                VertexD {
                    point: None,
                    infinite: false,
                },
                VertexD {
                    point: Some(p(&[0])),
                    infinite: true,
                },
                VertexD::infinite(),
            ],
            cells: Vec::new(),
        };
        let metadata = metadata_invalid.validate_combinatorial_report();
        let reasons = metadata
            .violations()
            .iter()
            .map(TdsCombinatorialViolationD::reason)
            .collect::<Vec<_>>();
        assert!(reasons.contains(&"D-dimensional TDS dimension must be positive"));
        assert!(reasons.contains(&"TDS has more than one infinite vertex"));
        assert!(reasons.contains(&"TDS vertex infinite status and point payload disagree"));
        assert!(reasons.contains(&"TDS vertex dimension does not match ambient dimension"));
        assert!(
            !metadata_invalid
                .validate_manifold_report(TdsBoundaryPolicyD::AllowBoundary)
                .is_valid()
        );
        assert!(
            !metadata_invalid
                .validate_geometric_report(&APPROX)
                .value
                .is_valid()
        );
        assert!(metadata_invalid.validate_combinatorial().is_err());

        let vertices = vec![
            VertexD::finite(p(&[0, 0])),
            VertexD::finite(p(&[2, 0])),
            VertexD::finite(p(&[0, 2])),
        ];
        let cells = vec![
            Cell::new(vec![VertexHandle::new(0), VertexHandle::new(1)], vec![None]),
            Cell::new(
                vec![
                    VertexHandle::new(0),
                    VertexHandle::new(1),
                    VertexHandle::new(9),
                ],
                vec![None, None, None],
            ),
            Cell::new(
                vec![
                    VertexHandle::new(0),
                    VertexHandle::new(1),
                    VertexHandle::new(1),
                ],
                vec![None, None, None],
            ),
            Cell::with_infinite_status(
                vec![
                    VertexHandle::new(0),
                    VertexHandle::new(1),
                    VertexHandle::new(2),
                ],
                vec![None, None, None],
                true,
            ),
            Cell::new(
                vec![
                    VertexHandle::new(0),
                    VertexHandle::new(1),
                    VertexHandle::new(2),
                ],
                vec![Some(CellHandle::new(99)), None, None],
            ),
        ];
        let shape_invalid = TriangulationDataStructureD {
            dimension: 2,
            vertices,
            cells,
        };
        let shape = shape_invalid.validate_combinatorial_report();
        let reasons = shape
            .violations()
            .iter()
            .map(TdsCombinatorialViolationD::reason)
            .collect::<Vec<_>>();
        for reason in [
            "TDS cell has wrong arity",
            "TDS cell has wrong neighbor arity",
            "TDS cell vertex handle out of bounds",
            "TDS cell repeats a vertex handle",
            "TDS cell finite/infinite status does not match vertices",
            "TDS neighbor handle out of bounds",
        ] {
            assert!(reasons.contains(&reason), "missing {reason}");
        }
    }

    /// Distinguish missing handles, mismatched facets and missing reverse links.
    #[test]
    fn reciprocal_neighbor_validation_distinguishes_all_malformed_links() {
        let vertices = (0..6)
            .map(|index| VertexD::finite(p(&[index, index % 2])))
            .collect::<Vec<_>>();
        let isolated = Cell::new(
            vec![
                VertexHandle::new(0),
                VertexHandle::new(1),
                VertexHandle::new(2),
            ],
            vec![None, None, None],
        );
        let disjoint = Cell::new(
            vec![
                VertexHandle::new(3),
                VertexHandle::new(4),
                VertexHandle::new(5),
            ],
            vec![None, None, None],
        );
        let shared_but_not_reciprocal = Cell::new(
            vec![
                VertexHandle::new(1),
                VertexHandle::new(2),
                VertexHandle::new(3),
            ],
            vec![None, None, None],
        );

        let missing_source = TriangulationDataStructureD {
            dimension: 2,
            vertices: vertices.clone(),
            cells: vec![isolated.clone()],
        };
        assert_eq!(
            validate_reciprocal_neighbor(
                &missing_source,
                CellHandle::new(9),
                0,
                CellHandle::new(0),
            ),
            Err(Error::InvalidInput {
                reason: "TDS reciprocal check references missing cell"
            })
        );
        assert!(
            validate_reciprocal_neighbor(
                &missing_source,
                CellHandle::new(0),
                0,
                CellHandle::new(9),
            )
            .is_err()
        );

        let no_shared_facet = TriangulationDataStructureD {
            dimension: 2,
            vertices: vertices.clone(),
            cells: vec![isolated.clone(), disjoint],
        };
        assert!(
            validate_reciprocal_neighbor(
                &no_shared_facet,
                CellHandle::new(0),
                0,
                CellHandle::new(1),
            )
            .is_err()
        );

        let one_way = TriangulationDataStructureD {
            dimension: 2,
            vertices,
            cells: vec![isolated, shared_but_not_reciprocal],
        };
        assert!(
            validate_reciprocal_neighbor(&one_way, CellHandle::new(0), 0, CellHandle::new(1),)
                .is_err()
        );
    }

    /// Exercise the finite-facet degree and induced-orientation rules on manually assembled incidences.
    #[test]
    fn manifold_reports_infinite_same_orientation_and_overfull_facets() {
        let vertices = vec![
            VertexD::finite(p(&[0, 0])),
            VertexD::finite(p(&[2, 0])),
            VertexD::finite(p(&[0, 2])),
            VertexD::finite(p(&[1, 2])),
            VertexD::finite(p(&[2, 2])),
        ];
        let triangle = |third| {
            Cell::new(
                vec![
                    VertexHandle::new(0),
                    VertexHandle::new(1),
                    VertexHandle::new(third),
                ],
                vec![None, None, None],
            )
        };

        let same_orientation = TriangulationDataStructureD {
            dimension: 2,
            vertices: vertices.clone(),
            cells: vec![triangle(2), triangle(3)],
        };
        assert!(
            same_orientation
                .validate_manifold_report(TdsBoundaryPolicyD::AllowBoundary)
                .violations()
                .iter()
                .any(|violation| violation.reason()
                    == "adjacent cells have the same induced facet orientation")
        );

        let overfull = TriangulationDataStructureD {
            dimension: 2,
            vertices,
            cells: vec![triangle(2), triangle(3), triangle(4)],
        };
        assert!(
            overfull
                .validate_manifold_report(TdsBoundaryPolicyD::AllowBoundary)
                .violations()
                .iter()
                .any(|violation| violation.reason() == "finite facet has degree greater than two")
        );

        let infinite = TriangulationDataStructureD {
            dimension: 2,
            vertices: vec![
                VertexD::finite(p(&[0, 0])),
                VertexD::finite(p(&[1, 0])),
                VertexD::infinite(),
            ],
            cells: vec![Cell::with_infinite_status(
                vec![
                    VertexHandle::new(0),
                    VertexHandle::new(1),
                    VertexHandle::new(2),
                ],
                vec![None, None, None],
                true,
            )],
        };
        let report = infinite.validate_manifold_report(TdsBoundaryPolicyD::AllowBoundary);
        assert_eq!(report.finite_facet_count(), 1);
        let geometric = infinite.validate_geometric_report(&APPROX).value;
        assert!(geometric.is_valid());
        assert_eq!(geometric.finite_cell_count(), 0);

        let key = FacetKey::new(vec![VertexHandle::new(0), VertexHandle::new(1)]);
        assert!(infinite.adjacent_facets_have_opposite_orientation(&key, &[]));
        assert!(
            infinite.adjacent_facets_have_opposite_orientation(&key, &[(CellHandle::new(0), 2)])
        );
    }

    /// Distinguish reversed orientation, affine dependence, a sphere tie and a strictly interior query.
    #[test]
    fn geometric_reports_cover_negative_degenerate_cospherical_and_inside_cells() {
        let negative = TriangulationDataStructureD {
            dimension: 2,
            vertices: vec![
                VertexD::finite(p(&[0, 0])),
                VertexD::finite(p(&[0, 2])),
                VertexD::finite(p(&[2, 0])),
            ],
            cells: vec![Cell::new(
                vec![
                    VertexHandle::new(0),
                    VertexHandle::new(1),
                    VertexHandle::new(2),
                ],
                vec![None, None, None],
            )],
        };
        assert_eq!(
            negative
                .validate_geometric_report(&APPROX)
                .value
                .negative_orientation_count(),
            1
        );

        let degenerate = TriangulationDataStructureD {
            dimension: 2,
            vertices: vec![
                VertexD::finite(p(&[0, 0])),
                VertexD::finite(p(&[1, 0])),
                VertexD::finite(p(&[2, 0])),
            ],
            cells: negative.cells.clone(),
        };
        assert!(degenerate.validate_geometric(&APPROX).is_err());

        let queried = TriangulationDataStructureD {
            dimension: 2,
            vertices: vec![
                VertexD::finite(p(&[0, 0])),
                VertexD::finite(p(&[2, 0])),
                VertexD::finite(p(&[0, 2])),
                VertexD::finite(p(&[2, 2])),
                VertexD::finite(p(&[1, 1])),
            ],
            cells: vec![Cell::new(
                vec![
                    VertexHandle::new(0),
                    VertexHandle::new(1),
                    VertexHandle::new(2),
                ],
                vec![None, None, None],
            )],
        };
        let report = queried.validate_geometric_report(&APPROX).value;
        assert_eq!(report.cospherical_boundary_count(), 1);
        assert!(report.violations().iter().any(|violation| {
            violation.reason() == "D-dimensional simplex violates empty-sphere legality"
        }));
    }

    /// An unresolved sphere test must not hide the next site's proved violation.
    #[test]
    fn geometric_report_continues_after_unresolved_sphere() {
        let sine = Real::e().sin();
        let cosine = Real::e().cos();
        let zero =
            crate::test_uncertainty::terminal_zero(&sine * &sine + &cosine * &cosine - Real::one());
        let mut tds = TriangulationDataStructureD::new(2).unwrap();
        let vertices =
            [p(&[0, 0]), p(&[2, 0]), p(&[0, 2])].map(|point| tds.add_finite_vertex(point).unwrap());
        let cell = tds
            .add_cell(Cell::new(vertices.to_vec(), vec![None; 3]))
            .unwrap();
        tds.add_finite_vertex(PointD::new(vec![Real::from(2) + zero, Real::from(2)]))
            .unwrap();
        tds.add_finite_vertex(p(&[1, 1])).unwrap();
        let strict = TriangulationContext::new(hyperlimit::PredicatePolicy::STRICT);
        let report = tds.validate_geometric_report(&strict).value;
        let [unknown, interior] = report.violations() else {
            panic!("expected an unresolved tie and a proved interior site: {report:?}");
        };
        let predicate = "D-dimensional in-sphere";
        let refinement = Some(PredicateRefinement {
            needed: hyperlimit::RefinementNeed::RealRefinement,
            stage: hyperlimit::Escalation::Undecided,
        });
        assert_eq!(unknown.cell(), Some(cell));
        assert_eq!(unknown.undecided_predicate(), Some(predicate));
        assert_eq!(unknown.refinement(), refinement);
        assert_eq!(
            interior.reason(),
            "D-dimensional simplex violates empty-sphere legality"
        );
        assert_eq!(interior.undecided_predicate(), None);
        assert_eq!(interior.refinement(), None);
        assert_eq!(
            tds.validate_geometric(&strict),
            Err(Error::PredicateUndecided {
                predicate,
                refinement
            })
        );
    }

    /// Require the strict report and first error to retain an undecided orientation.
    #[test]
    fn strict_geometric_report_retains_undecided_predicate_identity() {
        let sine = Real::e().sin();
        let cosine = Real::e().cos();
        let opaque_zero =
            crate::test_uncertainty::terminal_zero(&sine * &sine + &cosine * &cosine - Real::one());
        let tds = TriangulationDataStructureD {
            dimension: 2,
            vertices: vec![
                VertexD::finite(p(&[0, 0])),
                VertexD::finite(p(&[1, 0])),
                VertexD::finite(PointD::new(vec![Real::zero(), opaque_zero])),
            ],
            cells: vec![Cell::new(
                vec![
                    VertexHandle::new(0),
                    VertexHandle::new(1),
                    VertexHandle::new(2),
                ],
                vec![None, None, None],
            )],
        };
        let strict = TriangulationContext::new(hyperlimit::PredicatePolicy::STRICT);
        let report = tds.validate_geometric_report(&strict).value;
        assert_eq!(report.violations().len(), 1);
        assert_eq!(
            report.violations()[0].undecided_predicate(),
            Some("D-dimensional orientation")
        );
        let refinement = Some(PredicateRefinement {
            needed: hyperlimit::RefinementNeed::RealRefinement,
            stage: hyperlimit::Escalation::Undecided,
        });
        assert_eq!(report.violations()[0].refinement(), refinement);
        assert_eq!(
            tds.validate_geometric(&strict),
            Err(Error::PredicateUndecided {
                predicate: "D-dimensional orientation",
                refinement,
            })
        );
        #[cfg(feature = "serde")]
        {
            let violation = &report.violations()[0];
            let mut json = serde_json::to_value(violation).unwrap();
            assert_eq!(
                json["failure"]["Undecided"]["refinement"]["needed"],
                "RealRefinement"
            );
            assert_eq!(
                json["failure"]["Undecided"]["refinement"]["stage"],
                "Undecided"
            );
            let decoded: TdsGeometricViolationD = serde_json::from_value(json.clone()).unwrap();
            assert_eq!(&decoded, violation);
            assert_eq!(
                json["failure"]["Undecided"]["predicate"],
                "D-dimensional orientation"
            );
            json["failure"]["Undecided"]
                .as_object_mut()
                .unwrap()
                .remove("refinement")
                .unwrap();
            assert!(serde_json::from_value::<TdsGeometricViolationD>(json.clone()).is_err());
            json["failure"]["Undecided"]["refinement"] = serde_json::Value::Null;
            assert!(serde_json::from_value::<TdsGeometricViolationD>(json).is_err());
        }
    }

    /// A symbolic point on the new diagonal blocks strict orientation before
    /// the flip can be rejected for a proved affine dependence.
    #[test]
    fn flip_report_and_application_agree_on_unresolved_orientation() {
        let sine = Real::e().sin();
        let cosine = Real::e().cos();
        let zero =
            crate::test_uncertainty::terminal_zero(&sine * &sine + &cosine * &cosine - Real::one());
        let complex = DelaunayComplex::from_parts(
            2,
            vec![
                p(&[0, 0]),
                PointD::new(vec![Real::one(), zero]),
                p(&[2, 0]),
                p(&[0, 1]),
            ],
            vec![Simplex::new(vec![1, 2, 3]), Simplex::new(vec![0, 1, 3])],
        );
        let flip = BistellarFlipD::new(vec![0, 1, 2, 3], vec![0, 2]);
        let strict = TriangulationContext::new(hyperlimit::PredicatePolicy::STRICT);
        let report = complex.validate_bistellar_flip(&strict, &flip).value;
        assert!(!report.is_valid());
        let predicate = "D-dimensional orientation";
        let refinement = Some(PredicateRefinement {
            needed: hyperlimit::RefinementNeed::RealRefinement,
            stage: hyperlimit::Escalation::Undecided,
        });
        assert_eq!(report.undecided_predicate(), Some(predicate));
        assert_eq!(report.refinement(), refinement);
        assert_eq!(
            complex.flip_oracle(&strict, &flip).unwrap_err(),
            Error::PredicateUndecided {
                predicate,
                refinement
            }
        );
        #[cfg(feature = "serde")]
        {
            let mut json = serde_json::to_value(&report).unwrap();
            let decoded: BistellarFlipReportD = serde_json::from_value(json.clone()).unwrap();
            assert_eq!(decoded, report);
            assert_eq!(
                json["decision"]["Failed"]["Undecided"]["predicate"],
                "D-dimensional orientation"
            );
            json["decision"]["Failed"]["Undecided"]
                .as_object_mut()
                .unwrap()
                .remove("refinement")
                .unwrap();
            assert!(serde_json::from_value::<BistellarFlipReportD>(json.clone()).is_err());
            json["decision"]["Failed"]["Undecided"]["refinement"] = serde_json::Value::Null;
            assert!(serde_json::from_value::<BistellarFlipReportD>(json).is_err());
        }
    }

    /// Verify that a proposed collinear replacement fails before its in-sphere verdict.
    #[test]
    fn flip_validation_rejects_affinely_dependent_inserted_side() {
        let complex = DelaunayComplex::from_parts(
            2,
            vec![p(&[0, 0]), p(&[1, 0]), p(&[2, 0]), p(&[0, 1])],
            vec![Simplex::new(vec![1, 2, 3]), Simplex::new(vec![0, 1, 3])],
        );
        let report = complex
            .validate_bistellar_flip(&APPROX, &BistellarFlipD::new(vec![0, 1, 2, 3], vec![0, 2]))
            .value;
        assert_eq!(
            report.reason(),
            Some("D-dimensional flip inserted cell is affinely dependent")
        );
    }

    /// Width errors in the second vertex and in the sphere query have distinct causes.
    #[test]
    fn simplex_diagnostic_preserves_the_failing_row_and_widths() {
        use hyperlimit::error::SimplexError;
        use std::error::Error as _;
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let evaluator = PredicateEvaluator::new(&TriangulationContext::new(policy));
            let points = [p(&[0]), p(&[1]), p(&[1, 2])];
            for (result, expected) in [
                (
                    simplex_orientation(&evaluator, &points, &[]),
                    SimplexError::Empty,
                ),
                (
                    simplex_orientation(&evaluator, &[p(&[])], &[0]),
                    SimplexError::ZeroDimension,
                ),
                (
                    simplex_orientation(&evaluator, &points, &[0]),
                    SimplexError::VertexCount {
                        expected: 2,
                        actual: 1,
                    },
                ),
                (
                    simplex_orientation(&evaluator, &points, &[0, 2]),
                    SimplexError::VertexDimension {
                        vertex: 1,
                        expected: 1,
                        actual: 2,
                    },
                ),
                (
                    insphere_sign_for_query(
                        &evaluator,
                        &simplex_coordinates(&points, &[0, 1]),
                        &points[2],
                    ),
                    SimplexError::QueryDimension {
                        expected: 1,
                        actual: 2,
                    },
                ),
            ] {
                let error = result.unwrap_err();
                assert_eq!(
                    error.source().and_then(|cause| cause.downcast_ref()),
                    Some(&expected)
                );
                assert!(error.to_string().contains(&expected.to_string()));
            }
            assert_eq!(
                evaluator.finish(()).certainty,
                crate::TriangulationCertainty::Certified
            );
        }
    }

    /// A raw cell can carry any index list. Validate arity before reading
    /// the indices, and reject an unrepresentable required arity without wrapping.
    #[test]
    fn raw_cell_arity_precedes_index_lookup() {
        let cell = Simplex::new(vec![0, usize::MAX]);
        let complex = DelaunayComplex::from_parts(
            2,
            vec![p(&[0, 0]), p(&[1, 0]), p(&[0, 1])],
            vec![cell.clone()],
        );
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = TriangulationContext::new(policy);
            let expected = Error::InvalidSimplex(hyperlimit::error::SimplexError::VertexCount {
                expected: 3,
                actual: 2,
            });
            assert_eq!(complex.validate(&context).unwrap_err(), expected);
            assert_eq!(
                complex
                    .insert_point_oracle(&context, p(&[1, 1]))
                    .unwrap_err(),
                expected
            );
        }
        assert_eq!(
            validate_simplex_shape(&cell, 3, usize::MAX),
            Err(Error::InvalidInput {
                reason: "simplex arity exceeds the index range"
            })
        );
    }

    /// Malformed private coordinate gathers fail before evaluator refinement.
    #[test]
    fn simplex_shape_failure_is_invalid_input() {
        let evaluator = PredicateEvaluator::new(&APPROX);
        let points = [p(&[0]), p(&[1])];
        assert_eq!(
            simplex_orientation(&evaluator, &points, &[0]),
            Err(Error::InvalidSimplex(
                hyperlimit::error::SimplexError::VertexCount {
                    expected: 2,
                    actual: 1
                }
            ))
        );
        assert_eq!(
            insphere_sign_for_query(
                &evaluator,
                &simplex_coordinates(&points, &[0, 1]),
                &p(&[1, 2])
            ),
            Err(Error::InvalidSimplex(
                hyperlimit::error::SimplexError::QueryDimension {
                    expected: 1,
                    actual: 2
                }
            ))
        );
    }

    /// Check dimension mismatches and the fallback for unrecognized validation messages.
    #[test]
    fn private_validation_utilities_cover_dimension_and_reason_boundaries() {
        let evaluator = PredicateEvaluator::new(&APPROX);
        assert!(validate_points(&evaluator, &[PointD::new(Vec::new())], 0).is_err());
        assert!(!point_d_equal(&evaluator, &p(&[0]), &p(&[0, 0])).unwrap());

        assert_eq!(
            error_reason(Error::NoEarFound),
            "no valid polygon ear could be found"
        );
        assert_eq!(
            error_reason(Error::UnsupportedFeature { feature: "probe" }),
            "probe"
        );
        assert_eq!(
            error_reason(Error::PredicateUndecided {
                predicate: "probe",
                refinement: None
            }),
            "probe"
        );

        for reason in [
            "D-dimensional TDS dimension must be positive",
            "TDS vertex infinite status and point payload disagree",
            "TDS vertex dimension does not match ambient dimension",
            "TDS cell finite/infinite status does not match vertices",
            "TDS reciprocal check references missing cell",
            "TDS neighbor does not share the referenced facet",
            "TDS combinatorial validation must pass before manifold validation",
            "adjacent cells have the same induced facet orientation",
            "finite facet has degree greater than two",
            "TDS combinatorial validation must pass before geometric validation",
            "D-dimensional simplex is affinely dependent",
            "D-dimensional simplex violates empty-sphere legality",
            "D-dimensional orientation",
            "D-dimensional in-sphere",
        ] {
            assert_eq!(tds_validation_reason(reason), reason);
        }
        assert_eq!(tds_validation_reason("unknown"), "TDS validation failed");
    }
}
