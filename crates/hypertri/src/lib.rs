//! Triangulation over exact Hyperreal coordinates with policy-controlled decisions.
//!
//! This crate owns earcut-style polygon triangulation and incremental
//! Delaunay/CDT topology. Algorithm modules are individually
//! feature-gated (`earcut`, `cdt`, and `nd`) so applications only compile the
//! triangulators they use. The exact API uses [`Real`] directly. Enable
//! `f64-interop` alongside `earcut` or `cdt` to lift finite binary64 inputs
//! exactly before triangulation. The `runtime-select` feature lets callers
//! choose among compiled polygon algorithms. Neither feature enables an
//! algorithm on its own.
//!
//! A triangulation outcome reports the weakest predicate decision it consumed. Under
//! `APPROXIMATE_512` this can include an approximate terminal. Indexed output
//! and validation reports describe the input presented to that operation.
//! [`Error::PredicateUndecided`] identifies the required decision. When
//! Hyperlimit returns an unresolved request, the error retains its capability
//! and stage. A request alone gives no guarantee that further work will suffice.
//!
//! [`Error::InvalidRingIndex`] retains the first invalid reference of an
//! indexed traversal. The position addresses the traversal used by that
//! predicate. Invalid flat polygon hole starts instead use [`Error::InvalidInput`].
//! [`Error::InvalidSimplex`] reports malformed determinant inputs or a raw
//! simplex with the wrong number of indices. Both structured errors expose
//! the underlying diagnostic through [`std::error::Error::source`].

#[cfg(feature = "cdt")]
pub mod cdt;
#[cfg(feature = "cdt")]
mod cdt_constraints;
#[cfg(feature = "cdt")]
mod cdt_insert;
#[cfg(feature = "cdt")]
mod cdt_validate;
#[cfg(feature = "cdt")]
mod collinear;
mod context;
#[cfg(feature = "earcut")]
mod earcut;
pub mod error;
#[cfg(feature = "f64-interop")]
pub mod f64;
#[cfg(feature = "nd")]
pub mod nd;
pub mod polygon;
#[cfg(any(
    feature = "earcut",
    feature = "cdt",
    feature = "nd",
    feature = "runtime-select"
))]
mod predicate_evaluator;
#[cfg(any(feature = "earcut", feature = "cdt"))]
mod predicates;
#[cfg(feature = "runtime-select")]
pub mod runtime;
#[cfg(all(test, any(feature = "earcut", feature = "cdt", feature = "nd")))]
mod test_uncertainty;

#[cfg(all(test, feature = "cdt"))]
#[path = "../../hypermesh/src/test_allocation.rs"]
mod test_allocation;
pub mod types;

/// Weakest predicate certainty consumed during a completed operation.
///
pub use context::TriangulationCertainty;

/// Immutable policy reused across triangulation or validation calls.
///
pub use context::TriangulationContext;

/// Completed value and the certainty of its producing operation.
///
pub use context::TriangulationOutcome;

/// Work counters for one ear-clipping run. They supply no additional geometric proof.
///
#[cfg(feature = "earcut")]
pub use earcut::EarcutDiagnostics;

/// Flat triangle indices and work counters collected during clipping.
///
#[cfg(feature = "earcut")]
pub use earcut::EarcutReport;

/// Original-buffer triangles and the winding of the validated simple ring.
///
#[cfg(feature = "earcut")]
pub use earcut::SimpleRingTriangulation;

/// Clip a flat polygon with indexed hole starts, retaining the predicate receipt.
///
#[cfg(feature = "earcut")]
pub use earcut::triangulate as earcut;

/// Clip the polygon and retain ear-selection diagnostics alongside its indices.
///
#[cfg(feature = "earcut")]
pub use earcut::triangulate_report as earcut_report;

/// Validate and triangulate one simple boundary with its input winding.
///
#[cfg(feature = "earcut")]
pub use earcut::triangulate_simple_ring;

/// Triangulate a simple ring around the designated input apex when applicable.
///
#[cfg(feature = "earcut")]
pub use earcut::triangulate_simple_ring_around;

/// Input, predicate, construction or capability failure from a triangulator.
pub use error::Error;

/// Fallible result carrying the triangulation error vocabulary.
pub use error::Result;

/// Hyperlimit policy controlling which terminal predicate decisions may be consumed.
///
pub use hyperlimit::PredicatePolicy;

/// Validation evidence and the rebuilt complex for an applied oracle flip.
#[cfg(feature = "nd")]
pub use nd::BistellarFlipApplyReportD;

/// Candidate bistellar exchange identified by a circuit and the opposite vertices on the removed side.
#[cfg(feature = "nd")]
pub use nd::BistellarFlipD;

/// Circuit and empty-sphere checks for a candidate exchange.
#[cfg(feature = "nd")]
pub use nd::BistellarFlipReportD;

/// Full-dimensional vertex and opposite-facet neighbor slots.
#[cfg(feature = "nd")]
pub use nd::Cell;

/// Stable index addressing one full-dimensional cell.
#[cfg(feature = "nd")]
pub use nd::CellHandle;

/// Point table and indexed simplices for the small D-dimensional oracle.
#[cfg(feature = "nd")]
pub use nd::DelaunayComplex;

/// Appended site and cell changes observed during an oracle rebuild.
#[cfg(feature = "nd")]
pub use nd::DelaunayInsertionReportD;

/// Delaunay-labelled wrapper over combinatorially validated storage.
#[cfg(feature = "nd")]
pub use nd::DelaunayTriangulationD;

/// Lower-dimensional face addressed by cell and local vertex slots.
#[cfg(feature = "nd")]
pub use nd::Face;

/// Codimension-one face addressed by cell and opposite vertex slot.
#[cfg(feature = "nd")]
pub use nd::Facet;

/// Canonical vertex-handle set for comparing facet incidence.
#[cfg(feature = "nd")]
pub use nd::FacetKey;

/// Exact coordinate vector whose length determines its ambient dimension.
#[cfg(feature = "nd")]
pub use nd::PointD;

/// Vertex indices into the point table of an oracle complex.
#[cfg(feature = "nd")]
pub use nd::Simplex;

/// Select whether manifold validation allows boundary facets.
#[cfg(feature = "nd")]
pub use nd::TdsBoundaryPolicyD;

/// Incidence and index checks on a cell table.
#[cfg(feature = "nd")]
pub use nd::TdsCombinatorialValidationReportD;

/// Location and reason for a failed combinatorial check.
#[cfg(feature = "nd")]
pub use nd::TdsCombinatorialViolationD;

/// Geometric checks on finite cells after topology validation.
#[cfg(feature = "nd")]
pub use nd::TdsGeometricValidationReportD;

/// Cell and reason for a geometric validation failure.
#[cfg(feature = "nd")]
pub use nd::TdsGeometricViolationD;

/// Facet incidence checks under the selected boundary policy.
#[cfg(feature = "nd")]
pub use nd::TdsManifoldValidationReportD;

/// Localized failure of a manifold incidence requirement.
#[cfg(feature = "nd")]
pub use nd::TdsManifoldViolationD;

/// Combinatorially validated D-dimensional cell and vertex storage.
#[cfg(feature = "nd")]
pub use nd::TriangulationD;

/// Indexed finite and infinite vertices, full cells and their adjacency.
#[cfg(feature = "nd")]
pub use nd::TriangulationDataStructureD;

/// Vertex record for a finite site or the infinite vertex.
#[cfg(feature = "nd")]
pub use nd::VertexD;

/// Stable index addressing a vertex record.
#[cfg(feature = "nd")]
pub use nd::VertexHandle;

/// Explicit planar algorithm or automatic selection among compiled algorithms.
#[cfg(feature = "runtime-select")]
pub use runtime::PolygonTriangulationAlgorithm;

/// Selected algorithm, requested quality and retained input facts.
#[cfg(feature = "runtime-select")]
pub use runtime::PolygonTriangulationReport;

/// Preference used when choosing an available planar algorithm.
#[cfg(feature = "runtime-select")]
pub use runtime::QualityPolicy;

/// Requested polygon algorithm and automatic quality preference.
#[cfg(feature = "runtime-select")]
pub use runtime::TriangulationOptions;

/// Borrow an owned polygon input and triangulate under the selected policy.
#[cfg(feature = "runtime-select")]
pub use runtime::triangulate_polygon;

/// Return triangle indices and a record of how the algorithm was selected.
#[cfg(feature = "runtime-select")]
pub use runtime::triangulate_polygon_with_report;

/// Directed pair of input indices describing a protected segment.
pub use types::Constraint;

/// Alias for a shared planar point with exact scalar coordinates.
pub use types::ExactPoint;

/// Two-dimensional point shared with the predicate layer.
///
pub use types::Point2;

/// Owned vertices and hole starts with advisory structural summaries.
pub use types::PolygonInput;

/// Coordinate eligibility and edge summaries cached for algorithm selection.
pub use types::PolygonInputFacts;

/// Arbitrary-precision rational scalar used for exact input.
///
pub use types::Rational;

/// Hyperreal scalar used for coordinates and predicate expressions.
///
pub use types::Real;

/// Index range and structural edge counts for one input ring.
pub use types::RingInputFacts;

/// Three-way sign interpreted with the producing operation’s certainty.
pub use types::Sign;

/// Three vertex indices into the associated triangulation point table.
pub use types::Triangle;

/// Flat vertex-index triples for polygon triangulation output.
pub use types::TriangleIndices;

/// Point classification relative to a triangle under the selected policy.
pub use types::TriangleLocation;
