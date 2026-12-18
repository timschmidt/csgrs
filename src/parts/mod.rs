//! Assembly documents, bills of materials, and orthographic hidden-line drawings.
//!
//! Geometry stays in native triangle meshes. Frames, placements, explode offsets,
//! and measured lengths are `hyperlattice` values of `hyperreal::Real`. Prices
//! and procurement stay in `hyperparts`. For circuit models use `hypercircuit`.
//! Enable its `layout` feature for PCB authoring and assembly.
//!
//! The trust boundary follows Yap, "Towards Exact Geometric Computation,"
//! *Computational Geometry* 7(1-2), 1997
//! (<https://doi.org/10.1016/0925-7721(95)00040-2>): an exploded diagram,
//! blueprint, or part handoff states which geometry facts were exact, which were
//! preview-only, and which could not be decided.
//! Authored metadata labels are separate from kernel predicate receipts and do
//! not establish those facts on their own. Drawing/pose blockers and current
//! validation/reporting limits must be interpreted through each API's contract.

/// Document-local hierarchy, placement traversal and exploded-view records.
mod assembly;
/// Checked attachment bases and rigid mating transforms.
mod attachment;
/// Bounds projections, edge/status records and finite SVG rendering.
mod blueprint;
/// Hierarchical, flat and merged-column bills of materials.
mod bom;
/// Native dimension measurements and projected annotations.
mod dimension;
/// Markdown assembly instructions derived from document steps and BOM rows.
mod manual;
/// Authored part/source/frame declarations and document-local identity labels.
mod metadata;
/// Posed-triangle visibility classification for orthographic drawings.
mod occlude;
/// Shared strict scalar comparisons and native placement arithmetic.
mod scalar;

/// Owns a node table whose parent and child links must form a tree.
///
pub use assembly::AssemblyDocument;
/// Reports invalid assembly links, zero counts and unrepresentable quantities.
///
pub use assembly::AssemblyError;
/// Groups a step or part with its local placement, count and documentation policy.
///
pub use assembly::AssemblyNode;
/// Selects the assembled root or an exploded traversal from a chosen step.
///
pub use assembly::AssemblyView;
/// Controls line visibility, geometry omission and step column merging.
///
pub use assembly::BomPolicy;
/// Supplies optional transforms for the selected view root.
///
pub use assembly::DocumentationPose;
/// Controls a parent-frame offset, its guide and propagation to descendants.
///
pub use assembly::ExplodeSpec;
/// Connects a moved node’s guide endpoints in the drawing’s world frame.
///
pub use assembly::GuideSegment;
/// Distinguishes assembly steps, fabrication methods, catalog parts and references.
///
pub use assembly::NodeKind;
/// Collects placements and guides alongside blockers that can leave a partial view.
///
pub use assembly::PosedAssembly;
/// Maps one source node into the selected documentation frame.
///
pub use assembly::PosedPart;
/// Returns the ancestor product or `None` for invalid links, counts or overflow.
///
pub use assembly::instance_count;
/// Places eligible nodes once each, regardless of bill-of-materials quantities.
///
pub use assembly::posed_parts;

/// Supplies the local origin, axis and optional roll direction for mating.
///
pub use attachment::AttachmentFrame;
/// Labels an attachment’s purpose without enforcing compatibility during mating.
///
pub use attachment::AttachmentRole;
/// Aligns child and parent bases, returning `None` if either basis cannot be built.
///
pub use attachment::mate;

#[cfg(feature = "attributed")]
/// Draws native mesh bounds using each mesh’s first face for part metadata.
///
pub use blueprint::blueprint_from_aabb_parts;

/// Pairs a projected segment with its source handle, drawing style and explanation.
///
pub use blueprint::BlueprintEdge;
/// Selects a line treatment for geometry, guides and measurements.
///
pub use blueprint::BlueprintEdgeStyle;
/// Records how visibility was classified or why it remains unresolved.
///
pub use blueprint::BlueprintOcclusionStatus;
/// Selects orthographic drawing axes and the coordinate used for depth.
///
pub use blueprint::BlueprintProjection;
/// Collects drawings and blockers separately from the geometry status label.
///
pub use blueprint::BlueprintReport;
/// Keeps ordered drawing edges for one pose and projection.
///
pub use blueprint::BlueprintView;
/// Associates a box with metadata and a handle used to exclude self-occlusion.
///
pub use blueprint::BoundsPart;
/// Explains a style decision without retaining a replayable predicate proof.
///
pub use blueprint::OcclusionEvidence;
/// Keeps drawing coordinates as native reals before display conversion.
///
pub use blueprint::ProjectedPoint2;
/// Combines an axis-aligned drawing footprint with near and far depths.
///
pub use blueprint::ProjectedRect;
/// Classifies projected box outlines in the assembled and exploded views.
///
pub use blueprint::blueprint_from_bounds;
/// Renders drawable edges through lossy binary64 coordinates, omitting evidence.
///
pub use blueprint::export_blueprint_svg;

/// Groups counted lines and child steps under one assembly step.
///
pub use bom::BomAssembly;
/// Classifies a line for grouping and sorting in the parts list.
///
pub use bom::BomCategory;
/// Associates a project quantity and grouping key with a contributing node.
///
pub use bom::BomLine;
/// Provides step rows, consolidated quantities and global table columns.
///
pub use bom::BomReport;
/// References a child step with its count across the project.
///
pub use bom::BomSubassembly;
/// Counts parts through step links, rejecting unrepresentable quantities and totals.
///
pub use bom::bill_of_materials;

/// Stores endpoints, a measured length and the displacement of the drawing line.
///
pub use dimension::Dimension;
/// Adds projected measurement strokes and, when enabled, a display label.
///
pub use dimension::annotate;
/// Measures Euclidean distance, returning `None` for coincident or unresolved inputs.
///
pub use dimension::dimension;
/// Measures along positive X when the length and displacement checks succeed.
///
pub use dimension::dimension_x;
/// Measures along positive Y when the length and displacement checks succeed.
///
pub use dimension::dimension_y;
/// Measures along positive Z when the length and displacement checks succeed.
///
pub use dimension::dimension_z;

/// Pairs generated instructions with reports of missing step text.
///
pub use manual::Manual;
/// Checks part totals before inserting caller-supplied text and paths in step order.
///
pub use manual::assembly_manual;

/// Describes a named local origin and normal with optional roll information.
///
pub use metadata::AnchorFrame;
/// Collects installation data, a pose hint and part-level drawing flags.
///
pub use metadata::AssemblyDocumentation;
/// Records documentation intent separately from the node’s traversal policies.
///
pub use metadata::AssemblyFlag;
/// Groups declared source, geometry and interface facts without checking references.
///
pub use metadata::CsgPartInterface;
/// Labels a part’s geometry independently of `csgrs::GeometryCertainty` receipts.
///
pub use metadata::GeometryCertainty;
/// Keeps the insertion direction separate from the drawing’s explode offset.
///
pub use metadata::InstallationVector;
/// Assigns a stable handle to one declared aspect of a part.
///
pub use metadata::InterfaceAspect;
/// Classifies body, thermal, mechanical, process or custom aspects.
///
pub use metadata::InterfaceKind;
/// Associates a region handle with a material label or external model.
///
pub use metadata::MaterialRegion;
/// Indexes one document’s node table without storing the document identity.
///
pub use metadata::NodeId;
/// Associates a face with a part interface and an optional assembly node.
///
pub use metadata::PartMetadata;
/// Identifies the family and revision behind a declared part fact.
///
pub use metadata::PartSource;
/// Names a geometry-side attachment and its intended role.
///
pub use metadata::PartTerminal;
/// Groups terminal references at a local origin with a direction but no roll basis.
///
pub use metadata::PortFrame;
/// Describes the author’s assessment of a source field before downstream use.
///
pub use metadata::SourceCertainty;

/// Classifies projected feature and guide pieces at sample points. Check blockers.
///
pub use occlude::blueprint_from_posed_mesh;
