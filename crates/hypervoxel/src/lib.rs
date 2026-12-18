//! Exact-aware voxel grid frames and conservative sparse-grid facts.
//!
//! `hypervoxel` is the Hyper-owned semantic layer for voxel grids. The
//! harvested `voxelis` code in this repository remains useful for SVO-DAG
//! storage, interning, batching, and mesh fixtures, but this crate owns the
//! exact model: grid frames are expressed with [`hyperreal::Real`], voxel
//! addresses are integer grid addresses, LOD cells carry conservative
//! aggregate facts, and lossy voxelizers or renderers must report their adapter
//! status.
//!
//! Exact geometric systems need more than a large scalar type: expressions and
//! objects must preserve enough structure that combinatorial decisions are not
//! inferred from fixed-precision approximations. `hypervoxel` applies that
//! principle to grids: a voxel parent is not an averaged material value but a
//! conservative fact packet over its children. See the repository README for
//! the design references.

mod aabb;
mod address;
mod affine;
#[cfg(feature = "interval-enclosure")]
mod affine_enclosure;
mod aggregate;
mod batch;
mod cell;
mod chunk;
mod chunk_diff;
mod chunk_faces;
mod chunk_storage;
mod chunk_support;
mod chunk_surface_mesh;
mod component_row_plan;
mod continuous;
mod differential;
mod distance;
mod error;
mod field;
mod frame;
mod halfspace;
#[cfg(feature = "hypermesh-adapter")]
mod hypermesh_adapter;
mod legacy;
mod lod;
mod material;
mod mesh;
mod path;
mod query;
mod ray_schedule;
mod report;
mod serialize;
mod side_table;
mod solid;
mod sparse_surface_mesh;
mod spatial;
mod storage;
mod support;
mod surface_mesh;
mod surface_topology;
mod svo;
mod svo_surface;
mod transform;
mod triangle_mesh;
mod triangle_row_cache;
mod triangle_solid;
#[cfg(feature = "legacy-voxelis")]
mod voxelis_adapter;
mod voxelize;

/// Stores exact opposite corners with ordering supplied by the producer.
///
pub use aabb::ExactAabb3;
/// Pairs a cell address with its exact bounds in the source frame.
///
pub use aabb::GridAabbHandoff;
/// Transfers metric corners to lattice vectors without retaining the address.
///
pub use aabb::LatticeAabbHandoff;
/// Provides the two exact corners used to compute a voxel center.
///
pub use address::CellBounds;
/// Locates a cell by depth and three integer indices from the root.
///
pub use address::VoxelAddress;
/// Maps points and computes box extrema when endpoint contributions can be ordered.
///
pub use affine::ExactAffineTransform;
#[cfg(feature = "interval-enclosure")]
/// Retains the exact map and source alongside an outward dyadic box.
///
pub use affine_enclosure::AffineBoundsEnclosure;
/// Qualifies aggregate evidence as exact, enclosed, unknown or lossy.
///
pub use aggregate::AggregateCertainty;
/// Combines population bounds, material references and occupancy qualifications.
///
pub use aggregate::VoxelAggregateFacts;
/// Bounds the occupied fraction using definite and possible cell counts.
///
pub use aggregate::VoxelOccupancyInterval;
/// Pairs a sparse address with its replacement cell.
///
pub use batch::VoxelEdit;
/// Validates all destination addresses before applying edits in insertion order.
///
pub use batch::VoxelEditBatch;
/// Identifies a shared field record independently of sample coordinates.
///
pub use cell::FieldSampleId;
/// Identifies shared material metadata independently of display color.
///
pub use cell::MaterialRegionId;
/// Distinguishes resolved occupancy from boundary, mixed, unknown and lossy states.
///
pub use cell::OccupancyState;
/// Identifies a process record stored separately from the cell.
///
pub use cell::ProcessStateId;
/// Stores an occupancy tag and a compact payload whose agreement can be checked.
///
pub use cell::VoxelCell;
/// Checks tag compatibility and retains unknown and lossy evidence.
///
pub use cell::VoxelCellReport;
/// Carries occupancy, a metadata reference or a lossy adapter code.
///
pub use cell::VoxelPayload;
/// Identifies the integer page containing a cell at a given depth.
///
pub use chunk::ChunkAddress;
/// Records the page and local offsets needed to reconstruct a cell key.
///
pub use chunk::ChunkLocalAddress;
/// Counts pages and their logical capacity at the represented depths.
///
pub use chunk::ChunkPageSummary;
/// Sets a power-of-two page width for integer address decomposition.
///
pub use chunk::ChunkShape;
/// Separates page coverage differences from address and payload mismatches.
///
pub use chunk_diff::ChunkPagedSparseGridDiffReport;
/// Compares paged grids and reports layout compatibility and replay qualifications.
///
pub use chunk_diff::diff_chunk_paged_sparse_grids;
/// Groups exposed page faces into rectangles on their common lattice planes.
///
pub use chunk_faces::chunk_paged_greedy_face_patches;
/// Finds same-level exposure across page boundaries and rejects uncertain neighbors.
///
pub use chunk_faces::extract_chunk_paged_exposed_faces;
/// Counts page exclusions and unresolved bounds alongside cell candidates.
///
pub use chunk_storage::ChunkPagedAabbBroadPhaseReport;
/// Tracks a six-connected component and the page lookups used to reach it.
///
pub use chunk_storage::ChunkPagedConnectedComponentReport;
/// Records bounded graph distances through retained cells and page crossings.
///
pub use chunk_storage::ChunkPagedManhattanBandReport;
/// Reports page filtering and the aggregate of matching stored entries.
///
pub use chunk_storage::ChunkPagedRegionAggregateReport;
/// Groups sparse cells into immutable pages keyed by depth and chunk coordinates.
///
pub use chunk_storage::ChunkPagedSparseGrid;
/// Retains one page of cells with their original voxel addresses.
///
pub use chunk_storage::ChunkPagedSparsePage;
/// Checks local address reconstruction and payload evidence for one page.
///
pub use chunk_storage::ChunkPagedSparsePageReport;
/// Summarizes address and payload replay across the page partition.
///
pub use chunk_storage::ChunkPagedSparseStorageReport;
/// Separates per-cell support decisions from page access counts.
///
pub use chunk_support::ChunkPagedSupportMaskReport;
/// Looks up adjacent support cells across compatible depths and independent page layouts.
///
pub use chunk_support::classify_chunk_paged_support_mask;
/// Validates the combined page shell before splitting its faces into lattice triangles.
///
pub use chunk_surface_mesh::chunk_paged_exact_surface_triangle_mesh;
/// Imports field classifications as sparse edits or a checked complete finest-level cover.
///
pub use continuous::ContinuousFieldVoxelBatch;
/// Binds a producer-supplied cell classification to its grid address.
///
pub use continuous::ContinuousFieldVoxelCell;
/// Checks integer indices against the finest level of a supplied frame.
///
pub use continuous::continuous_field_address;
/// Summarizes differing addresses and cell values in sparse storage.
///
pub use differential::SparseGridDiffReport;
/// Compares retained sparse entries including their occupancy and payload tags.
///
pub use differential::diff_sparse_grids;
/// Reports same-depth site coverage and the qualification of lattice distances.
///
pub use distance::DistanceFieldPreview;
/// Pairs an address with its nearest stored-site distance when a site exists.
///
pub use distance::DistanceSample;
/// Stores lattice distances as signed integers without certifying a continuous field.
///
pub use distance::SignedDistanceFieldPreview;
/// Records zero at a stored site and positive distance elsewhere when sites exist.
///
pub use distance::SignedDistanceSample;
/// Measures integer L1 distance to same-depth sites, including those outside the query box.
///
pub use distance::sample_manhattan_distance_field;
/// Returns site distances in signed storage with zero at every occupied address.
///
pub use distance::sample_signed_manhattan_distance_field;
/// Distinguishes grid, scalar, geometry, capacity and adapter failures.
///
pub use error::HypervoxelError;
/// Carries either a voxel operation result or its typed failure.
///
pub use error::HypervoxelResult;
/// Stores a scalar center and radius for field bounds.
///
pub use field::CertifiedFieldBall;
/// Represents scalar endpoints whose order must be checked after direct edits.
///
pub use field::CertifiedFieldInterval;
/// Groups scalar bounds into a row-major tensor with explicit dimensions.
///
pub use field::CertifiedTensorInterval;
/// Keeps independent scalar bounds for each vector component.
///
pub use field::CertifiedVectorInterval;
/// Reports the field range supported by referenced records and any missing evidence.
///
pub use field::FieldAggregateFacts;
/// Combines compatible component intervals and reports incompatible shapes.
///
pub use field::FieldEnvelopeFacts;
/// Lists referenced field IDs and records with missing metadata or endpoints.
///
pub use field::FieldSampleQuery;
/// Checks record and bound presence before aggregate endpoint ordering.
///
pub use field::query_field_samples;
/// Defines exact origin, structurally positive pitches, units and depth up to 21.
///
pub use frame::GridFrame;
/// Describes the frame population per axis and available scalar arithmetic schedules.
///
pub use frame::GridFrameFacts;
/// Labels grid coordinates and pitches without rescaling them.
///
pub use frame::LengthUnit;
/// Retains the normal and upper bound of a closed linear inequality.
///
pub use halfspace::ExactHalfSpace;
/// Distinguishes zero normal components from structurally unresolved components.
///
pub use halfspace::ExactHalfSpaceReport;
/// Records the relation of a cell to one closed half-space.
///
pub use halfspace::VoxelHalfSpaceClassification;
/// Checks normal validity and compares extrema on a closed cell with the plane offset.
///
pub use halfspace::classify_cell_against_halfspace;
/// Scans the finest level and applies the chosen boundary policy after classification.
///
pub use halfspace::voxelize_exact_halfspace;
#[cfg(feature = "hypermesh-adapter")]
/// Transfers indexed faces and validation certainty while retaining construction qualifications.
///
pub use hypermesh_adapter::adapt_hypermesh_exact_solid;
/// Identifies the legacy storage, display or interchange route involved.
///
pub use legacy::LegacyAdapterKind;
/// Marks the adapter family that contributed to a result.
///
pub use legacy::LegacyAdapterStatus;
/// Associates a selected ancestor with evidence from its contributing entries.
///
pub use lod::LodCellSelection;
/// Reports the selected level and the grouped evidence for retained cells.
///
pub use lod::LodSelectionReport;
/// Groups entries by ancestor with one observation per stored address.
///
pub use lod::select_lod_cells;
/// Records palette coverage independently of physical material metadata.
///
pub use material::MaterialColorLookupReport;
/// Stores four color and opacity bytes for preview rendering.
///
pub use material::MaterialDisplayColor;
/// Maps region identifiers to display colors for lossy output.
///
pub use material::MaterialDisplayPalette;
/// Records distinct material references and missing side-table entries.
///
pub use material::MaterialRegionQuery;
/// Checks preview palette coverage for referenced regions.
///
pub use material::lookup_material_display_colors;
/// Collects material IDs in stored cells and checks for corresponding records.
///
pub use material::query_material_regions;
/// Retains the owning address, oriented side and metric bounds of an exposed face.
///
pub use mesh::ExactVoxelFace;
/// Describes a rectangular group of same-level faces on an integer plane.
///
pub use mesh::GreedyFacePatch;
/// Pairs preview OBJ text with the emitted vertex and face counts.
///
pub use mesh::LossyObjExport;
/// Stores floating-point vertices and two indexed display triangles per quad.
///
pub use mesh::LossyQuadMesh;
/// Names one of six oriented cell sides and its integer outward normal.
///
pub use mesh::VoxelFaceSide;
/// Tests neighboring occupancy at each retained depth and rejects uncertain exposure.
///
pub use mesh::extract_exposed_faces;
/// Combines validated face addresses into deterministic coplanar rectangles.
///
pub use mesh::greedy_face_patches;
/// Writes finite preview vertices and checked one-based triangle references.
///
pub use mesh::lossy_obj_from_quad_mesh;
/// Lowers metric face corners to binary64 and emits two triangles per face.
///
pub use mesh::lossy_quad_mesh_from_faces;
/// Defines an axis, direction and move limit from a starting address.
///
pub use path::AddressRay;
/// Retains the visited addresses and distinguishes boundary from step-limit stops.
///
pub use path::AddressRayTrace;
/// Preserves both endpoints and the ordered integer samples between them.
///
pub use path::AddressSegmentTrace;
/// Associates every segment sample with a sparse cell and aggregates the results.
///
pub use path::SegmentSweepQuery;
/// Reads a segment in trace order, substituting empty cells for absent keys.
///
pub use path::sweep_address_segment;
/// Visits the start and steps until the boundary or the move limit wins.
///
pub use path::trace_address_ray;
/// Rounds displacement ties away from the start between same-depth endpoints.
///
pub use path::trace_address_segment;
/// Pairs a retained address and its exact bounds with the query relation.
///
pub use query::AabbBroadPhaseCandidate;
/// Separates touching and overlapping candidates from disjoint and undecided addresses.
///
pub use query::AabbBroadPhaseQuery;
/// Lists stored cells reached from a seed by six-neighbor traversal.
///
pub use query::ConnectedComponentQuery;
/// Records bounded shortest paths through face-adjacent retained cells.
///
pub use query::ManhattanDistanceBand;
/// Reports same-level lattice neighbors around a validated address.
///
pub use query::NeighborQuery;
/// Returns a cell and its evidence status at the queried address.
///
pub use query::OccupancyQuery;
/// Selects an inclusive integer box at a single address depth.
///
pub use query::QueryRegion;
/// Lists the in-range face neighbors of a valid cell in axis order.
///
pub use query::voxel_neighbors6;
/// Controls how cells classified as boundary appear in storage.
///
pub use report::BoundaryPolicy;
/// Names the intended occupancy, sampling, payload or preview operation.
///
pub use report::QuantizationPolicy;
/// Counts original cell classifications before applying the boundary policy.
///
pub use report::VoxelPredicateCertificateReport;
/// Pairs the quantization role with a rule for retaining boundary cells.
///
pub use report::VoxelizationPolicy;
/// Relates local predicate counts and aggregate evidence to a frame and output policy.
///
pub use report::VoxelizationReport;
/// Holds repeatable diagnostic bytes and their encoding without aggregate certificates.
///
pub use serialize::DeterministicSnapshot;
/// Selects text, little-endian binary or Morton run encoding.
///
pub use serialize::SnapshotFormat;
/// Names a field sample and optionally supplies its scalar endpoints.
///
pub use side_table::FieldSampleRecord;
/// Associates a material label with an optional exact density.
///
pub use side_table::MaterialRegionRecord;
/// Holds the label resolved by a process-state identifier.
///
pub use side_table::ProcessStateRecord;
/// Resolves compact cell references into material, field and process records.
///
pub use side_table::VoxelSideTables;
/// Describes a convex region by the simultaneous inequalities of its planes.
///
pub use solid::ExactConvexHalfSpaceSet;
/// Reports missing planes and distinguishes zero normals from unresolved normals.
///
pub use solid::ExactConvexHalfSpaceSetReport;
/// Records what individual plane tests establish about a cell and their intersection.
///
pub use solid::VoxelConvexClassification;
/// Checks all planes before using a separating plane or proving full inclusion.
///
pub use solid::classify_cell_against_convex_halfspace_set;
/// Classifies the finest cells with a conservative boundary cover from plane tests.
///
pub use solid::voxelize_exact_convex_halfspace_set;
/// Requires a nonempty closed oriented shell before emitting lattice triangles.
///
pub use sparse_surface_mesh::sparse_exact_surface_triangle_mesh;
/// Records the root octants and exact enclosing box of retained addresses.
///
pub use spatial::VoxelSpatialAggregateFacts;
/// Stores cells by level and index, returning empty occupancy for absent keys.
///
pub use storage::SparseVoxelGrid;
/// Pairs one target address with its support decision.
///
pub use support::SupportCellReport;
/// Distinguishes contact, missing support, the support plane and qualified evidence.
///
pub use support::SupportCellStatus;
/// Specifies a one-cell load step by axis and sign.
///
pub use support::SupportDirection;
/// Collects support decisions, counts and evidence for the supplied direction.
///
pub use support::SupportMaskReport;
/// Tests one same-level neighbor per target under caller-supplied frame alignment.
///
pub use support::classify_support_mask;
/// Identifies one indexed triangle by its source face and diagonal split ordinal.
///
pub use surface_mesh::ExactSurfaceTriangle;
/// Represents the lattice shell with shared integer vertices and indexed face splits.
///
pub use surface_mesh::ExactVoxelSurfaceTriangleMesh;
/// Checks single-level closed topology and splits each oriented face in input order.
///
pub use surface_mesh::exact_voxel_surface_triangle_mesh_from_faces;
/// Pairs two lattice endpoints in deterministic order for incidence checks.
///
pub use surface_topology::ExactSurfaceEdge;
/// Identifies an oriented face by cell address and side.
///
pub use surface_topology::ExactSurfaceFaceKey;
/// Locates an integer lattice corner at a specific depth.
///
pub use surface_topology::ExactSurfaceVertex;
/// Summarizes storage and sharing in an interned voxel octree.
///
pub use svo::SvoDagStats;
/// Refers to a node in the owning octree interner.
///
pub use svo::SvoNodeId;
/// Shares repeated subtrees while retaining cell occupancy and payload semantics.
///
pub use svo::SvoVoxelGrid;
/// Expands leaves to finest-level entries before testing exposed faces.
///
pub use svo_surface::extract_svo_exposed_faces;
/// Triangulates the expanded shell after checking that its topology is closed.
///
pub use svo_surface::svo_exact_surface_triangle_mesh;
/// Permutes and optionally reflects three distinct axes before translating.
///
pub use transform::AxisPermutationTransform;
/// Selects a source axis and direction for one output coordinate.
///
pub use transform::SignedAxis;
/// Keeps three exact vertices in winding order and an optional source face ID.
///
pub use triangle_mesh::ExactTriangle3;
/// Distinguishes certified degeneracy from an unresolved triangle predicate.
///
pub use triangle_mesh::ExactTriangle3Report;
/// Binds a retained triangle surface to its producer’s closure claim.
///
pub use triangle_mesh::ExactTriangleSolidMesh;
/// Summarizes triangle readiness and the supplied closure evidence for solid queries.
///
pub use triangle_mesh::ExactTriangleSolidMeshReport;
/// Holds ordered triangle rows for surface contact and solid intake.
///
pub use triangle_mesh::ExactTriangleSurfaceMesh;
/// Counts degenerate or unresolved facets before surface voxelization.
///
pub use triangle_mesh::ExactTriangleSurfaceMeshReport;
/// Classifies cell contact with the surface independently of solid filling.
///
pub use triangle_mesh::VoxelTriangleMeshClassification;
/// Distinguishes solid interior, exterior, boundary contact and unresolved cells.
///
pub use triangle_mesh::VoxelTriangleSolidClassification;
/// Tests boundary contact before using center-ray parity on a closed mesh.
///
pub use triangle_mesh::classify_cell_against_triangle_solid_mesh;
/// Seeks a certified facet contact and preserves unresolved comparisons on refusal.
///
pub use triangle_mesh::classify_cell_against_triangle_surface_mesh;
/// Scans a closed source mesh for interior and boundary cells under the chosen policy.
///
pub use triangle_mesh::voxelize_exact_triangle_solid_mesh;
/// Builds a boundary cover from retained facets without filling the enclosed volume.
///
pub use triangle_mesh::voxelize_exact_triangle_surface_mesh;
/// Caches checked facets and their exact bounds for repeated solid classification.
///
pub use triangle_solid::ExactTriangleSolid;
/// Records the crossings and ambiguity of one direction from a cell center.
///
pub use triangle_solid::RayParityAttemptReport;
/// Accounts for successive axis sweeps and cells requiring individual parity checks.
///
pub use triangle_solid::TriangleSolidAdaptiveAxisSweepVoxelizationReport;
/// Tracks shared row crossings and fallback work in a fixed-axis sweep.
///
pub use triangle_solid::TriangleSolidAxisSweepVoxelizationReport;
/// Records boundary tests and the parity attempts needed to classify one cell.
///
pub use triangle_solid::TriangleSolidCellReport;
/// Counts component votes, conflicts and work needed when agreement fails.
///
pub use triangle_solid::TriangleSolidComponentConsensusVoxelizationReport;
/// Tracks open components and the work used to decide their occupancy.
///
pub use triangle_solid::TriangleSolidComponentVoxelizationReport;
/// Summarizes multi-axis votes and per-cell fallback when agreement is missing.
///
pub use triangle_solid::TriangleSolidConsensusAxisSweepVoxelizationReport;
/// Totals boundary and ray work across a prepared solid scan.
///
pub use triangle_solid::TriangleSolidVoxelizationReport;
/// Checks prepared facets for boundary contact before trying up to seven parity directions.
///
pub use triangle_solid::classify_cell_against_exact_triangle_solid;
/// Applies the prepared classifier to every finest cell and reports the work consumed.
///
pub use triangle_solid::voxelize_exact_triangle_solid;
/// Tries successive axis rows for each open cell before individual parity replay.
///
pub use triangle_solid::voxelize_exact_triangle_solid_by_adaptive_axis_sweeps;
/// Stops scheduling local axes when every component cell has a consistent vote.
///
pub use triangle_solid::voxelize_exact_triangle_solid_by_adaptive_local_component_consensus;
/// Shares positive X crossings along a row and retries ambiguous cases per cell.
///
pub use triangle_solid::voxelize_exact_triangle_solid_by_axis_sweeps;
/// Combines axis votes across connected cells proved disjoint from the surface.
///
pub use triangle_solid::voxelize_exact_triangle_solid_by_component_consensus;
/// Shares parity decisions over six-connected components after boundary classification.
///
pub use triangle_solid::voxelize_exact_triangle_solid_by_components;
/// Requires agreement among available axis votes or falls back to per-cell parity.
///
pub use triangle_solid::voxelize_exact_triangle_solid_by_consensus_axis_sweeps;
/// Limits row voting to the rows used by each open component.
///
pub use triangle_solid::voxelize_exact_triangle_solid_by_local_component_consensus;
#[cfg(feature = "legacy-voxelis")]
/// Expands a byte tree using its owning interner and maps nonzero bytes to material IDs.
///
pub use voxelis_adapter::materialize_legacy_voxelis_u8_chunk_paged_storage;
#[cfg(feature = "legacy-voxelis")]
/// Imports a legacy byte tree and validates its exposed lattice shell for triangulation.
///
pub use voxelis_adapter::materialize_legacy_voxelis_u8_exact_surface_triangle_mesh;
/// Defines a source box in frame coordinates with strictly ordered extents required for filling.
///
pub use voxelize::ExactBox;
/// Distinguishes invalid box extents from undecided endpoint order.
///
pub use voxelize::ExactBoxReport;
/// Reports the relation of a finest-level cell to the source box.
///
pub use voxelize::VoxelBoxClassification;
/// Scans the finite frame and records unknown cells when box order remains unresolved.
///
pub use voxelize::voxelize_exact_box;
