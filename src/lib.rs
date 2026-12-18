//! Constructive-solid-geometry grammar over native Hyper geometry.
//!
//! [`solid`] constructs and operates directly on [`TriangleMesh`]. With the
//! `curve` feature, the `curve` module constructs native `hypercurve::CurveRegion2`,
//! `hypercurve::CurveString2`, and `hypercurve::CurvePath2` values and converts
//! filled regions into solids through extrusion, revolution, and sweep.
//! Hypermesh owns solid topology and Booleans; Hypercurve owns planar topology
//! and Booleans. Primitive floats remain at explicit adapter and I/O boundaries.
//!
//! The optional `AttributedMesh` attaches aligned face metadata without
//! becoming another modeling carrier.
//!
//! ![Example CSG output][Example CSG output]
#![cfg_attr(doc, doc = doc_image_embed::embed_image!("Example CSG output", "docs/csg.png"))]
//! # Features
//! #### Default
//! - **curve**: native curve grammar and curve-to-solid operations
//! - [**stl-io**](https://en.wikipedia.org/wiki/STL_(file_format)): `.stl` import/export
//! - [**dxf-io**](https://en.wikipedia.org/wiki/AutoCAD_DXF): `.dxf` import/export
//! - **obj-io**: Wavefront `.obj` mesh import/export
//! - **ply-io**: PLY mesh export
//! - **amf-io**: AMF mesh export
//! - **gltf-io**: self-contained glTF/GLB triangle-scene import and glTF export
//! - **vrml-io**: VRML 2.0 `.wrl` indexed-face scene import
//! - **gerber-io**: Gerber/RS-274X import/export for native filled and open curves
//! - Exact convex hull and Minkowski sum are always available through `hypermesh`.
//! - **metaballs**: enables an implementation of [metaballs](https://en.wikipedia.org/wiki/Metaballs)
//! - **sdf**: retained implicit fields sampled with native-real Hypermesh Surface Nets
//! - Hyperreal-backed polygon and curve triangulation uses the non-optional
//!   `hypertri` dependency.
//! - **truetype-text**: filled regions from TrueType fonts
//! - **hershey-text**: open strings from Hershey fonts
//! - **image-io**: filled regions traced from a decoded `image::GrayImage`;
//!   enables no image codecs
//!
//! #### Optional
//! - **offset**: enables `curve`; Hypercurve's `CurveRegion2::offset` is not
//!   feature-gated
//! - **svg-io**: native curve import/export for SVG
//! - **bevymesh**: conversion from native triangle geometry to Bevy
//! - **attributed**: aligned face-metadata and authored-normal sidecar
//! - **wasm**: WebAssembly/browser wrappers
//! - **dispatch-trace**: computation-path evidence for tests and benchmarks
//! - **bench-feature-pipeline**: feature bundle for the feature-pipeline benchmark,
//!   including attributed geometry, format adapters, sampled fields, text, and Bevy
//!
//! # Private API documentation
//!
//! Build this crate's internal documentation with
//! `cargo doc -p csgrs --no-deps --document-private-items`. Select the desired
//! Cargo features to include their gated APIs. Private Rustdoc describes internal
//! implementation contracts; it does not make those items a stable public API.

#![forbid(unsafe_code)]
#![deny(unused)]
#![warn(clippy::missing_const_for_fn, clippy::approx_constant, clippy::all)]
// JavaScript bindings intentionally mirror flat host APIs, and public geometry
// errors retain their structured diagnostic payloads.
#![allow(
    clippy::items_after_test_module,
    clippy::new_without_default,
    clippy::result_large_err,
    clippy::should_implement_trait,
    clippy::too_many_arguments
)]

pub mod adapter;
#[cfg(feature = "attributed")]
pub mod attributed;
#[cfg(feature = "attributed")]
/// Reports face metadata or vertex normal counts that disagree with the mesh.
pub use attributed::AttributeAlignmentError;
#[cfg(feature = "attributed")]
/// Pairs native geometry with face metadata and optional per-position normals.
pub use attributed::AttributedMesh;
pub mod context;
#[cfg(feature = "curve")]
pub mod curve;
pub mod errors;
// These small scalar-boundary helpers are shared by independently optional
// import, wasm, sampled-field, text, and curve features. Each feature subset
// intentionally leaves a different subset unused.
#[allow(dead_code)]
pub(crate) mod hyper_math;
pub(crate) mod implicit;
pub mod io;
pub mod parts;
pub mod session;
pub mod solid;
pub mod solid_expr;

pub mod voxels;

/// Records the weakest predicate decision consumed by an operation.
pub use context::GeometryCertainty;
/// Selects the predicate policy before a modeling operation starts.
pub use context::GeometryContext;
/// Carries a value and its local certainty independently of prior mesh history.
pub use context::GeometryOutcome;
/// Summarizes inherited mesh qualifications, including sampling and projection.
///
pub use hypermesh::ConstructionEvidence;
/// Stores the native indexed triangles used by solid modeling and interchange.
///
pub use hypermesh::TriangleMesh;
/// Represents native scalar values whose comparisons can remain undecided.
///
pub use hyperreal::Real;
/// Applies one modeling policy and accumulates the receipts recorded in the session.
pub use session::Csg;
/// Distinguishes numeric input failures from errors raised during modeling.
pub use session::Error;
/// Converts supported inputs exactly, preserving the binary value of finite floats.
pub use session::IntoReal;
/// Returns a session value or the modeling error that prevented completion.
pub use session::Result;
/// Parses a decimal, fraction or scientific literal directly into an exact scalar.
pub use session::decimal;
/// Divides signed 64-bit integers exactly, rejecting a zero denominator.
pub use session::ratio;
/// Collects transforms and Booleans for evaluation in a shared arrangement.
pub use solid_expr::SolidExpr;
/// Identifies one operand along the path to a failing expression occurrence.
pub use solid_expr::SolidExprChild;

/// Strict policy shared by boundary helpers that do not accept a caller context.
/// Context-bearing modeling operations forward their explicitly selected policy
/// separately; this constant is not a mutable process-wide policy setting.
pub(crate) const PREDICATE_POLICY: hyperlimit::PredicatePolicy =
    hyperlimit::PredicatePolicy::STRICT;
/// Strict mesh context shared by internal topology regression checks.
#[cfg(test)]
pub(crate) const MESH_CONTEXT: hypermesh::MeshContext =
    hypermesh::MeshContext::new(PREDICATE_POLICY);

#[cfg(feature = "wasm")]
pub mod wasm;
