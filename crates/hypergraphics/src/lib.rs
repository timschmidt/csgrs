//! Exact 3D scene geometry and its rendering boundary.
//!
//! With the default `exact` feature, scene vertices retain Hyperreal coordinates.
//! Hyperlimit classifies triangle orientation under the caller's predicate policy,
//! and Hypertri supplies polygon triangulation. Curve and region display meshes
//! contain chord endpoints. Their adapters retain the source-to-chord bound and
//! segmentation certainty. Region adapters also retain boundary and role certainty.
//! Use the source geometry for subsequent topology decisions.
//!
//! Exact mesh export projects coordinates to finite binary64 values. GPU upload
//! narrows positions to binary32 and can reject a finite binary64 value that
//! overflows there. Both feature configurations expose finite render vertices,
//! viewport and projection types, and the unlit OpenGL/WebGL backend. Drawing
//! requires a graphics context supplied by the caller.
//!
//! A caller with display coordinates can construct a vertex directly, including
//! when default features are disabled.
//!
//! ```
//! use hypergraphics::{Color3, RenderVertex64};
//!
//! let vertex = RenderVertex64::new([2.0, 3.0, 4.0], Color3::GREEN)?;
//! assert_eq!(vertex.to_xyz_rgb(), [2.0, 3.0, 4.0, 0.0, 1.0, 0.0]);
//! assert!(RenderVertex64::new([f64::INFINITY, 0.0, 0.0], Color3::GREEN).is_err());
//! # Ok::<(), hypergraphics::Error>(())
//! ```

#![warn(missing_docs)]

pub mod backend;
pub mod camera;
pub mod error;
#[cfg(feature = "exact")]
pub mod geometry;
pub mod render;
#[cfg(feature = "exact")]
pub mod scene;

/// Holds finite binary64 coordinates from display calculations such as picking.
///
pub use camera::ApproxPoint3;
#[cfg(feature = "exact")]
/// Stores orbit parameters as native reals until the camera builds a display projection.
///
pub use camera::ExactCamera;
/// Stores a finite projection and checks for overflow when narrowing GPU uniforms.
///
pub use camera::Projection64;
/// Locates a pixel-space point relative to the top-left screen convention.
///
pub use camera::ScreenPoint;
/// Checks positive pixel extents, finite bounds and a usable aspect ratio.
///
pub use camera::Viewport;
/// Distinguishes invalid display inputs, failed conversions and backend failures.
///
pub use error::Error;
/// Returns a graphics value or the diagnostic that prevented its construction.
///
pub use error::Result;
#[cfg(feature = "exact")]
/// Groups colored vertices into independent lines or triangles without an index buffer.
///
pub use geometry::ExactMesh;
#[cfg(feature = "exact")]
/// Pairs a native spatial position with a finite render color.
///
pub use geometry::ExactVertex;
#[cfg(feature = "exact")]
/// Reports the determinant sign and its certainty, or an undecided query.
///
pub use geometry::TriangleOrientation;
#[cfg(feature = "exact")]
/// Supplies native XYZ coordinates for scene positions and camera targets.
///
pub use hyperlattice::Point3;
#[cfg(feature = "exact")]
/// Carries planar displacements in native scalars before display conversion.
///
pub use hyperlattice::Vector2;
#[cfg(feature = "exact")]
/// Represents spatial directions and displacements without projecting to GPU values.
///
pub use hyperlattice::Vector3;
#[cfg(feature = "exact")]
/// Distinguishes exact, filtered and terminal decisions in orientation queries.
///
pub use hyperlimit::Certainty;
#[cfg(feature = "exact")]
/// Identifies the stage reached by an unresolved graphics predicate.
///
pub use hyperlimit::Escalation;
#[cfg(feature = "exact")]
/// Controls whether a geometric comparison may consume a terminal approximation.
///
pub use hyperlimit::PredicatePolicy;
#[cfg(feature = "exact")]
/// Describes what an undecided predicate still requires to establish its result.
///
pub use hyperlimit::RefinementNeed;
#[cfg(feature = "exact")]
/// Supplies exact ratios for scene inputs without a binary float conversion.
///
pub use hyperreal::Rational;
#[cfg(feature = "exact")]
/// Retains symbolic coordinate expressions until a rendering operation requests a float.
///
pub use hyperreal::Real;
#[cfg(feature = "exact")]
/// Supplies planar polygon coordinates for triangulation before lifting to a scene.
///
pub use hypertri::Point2;
#[cfg(feature = "exact")]
/// Selects the predicate policy used to triangulate a polygon and its holes.
///
pub use hypertri::TriangulationContext;
#[cfg(feature = "exact")]
/// Carries the mesh and the weakest decision consumed by polygon triangulation.
///
pub use hypertri::TriangulationOutcome;
/// Stores finite linear RGB intensities without clamping them to the unit interval.
///
pub use render::Color3;
/// Groups successive draw vertices in pairs for lines or triples for triangles.
///
pub use render::Primitive;
/// Combines a finite binary64 position with three binary32 color channels.
///
pub use render::RenderVertex64;
#[cfg(feature = "exact")]
/// Retains the chord error bound and segmentation certainty beside the line mesh.
///
pub use scene::CertifiedCurveLineMesh;
#[cfg(feature = "exact")]
/// Keeps boundary and role decisions separate from loop segmentation evidence.
///
pub use scene::CertifiedCurveRegionLineMesh;
#[cfg(feature = "exact")]
/// Locates the vertices for one loop and records its role and subdivision bound.
///
pub use scene::CertifiedCurveRegionLoopLineEvidence;
#[cfg(feature = "exact")]
/// Emit three colored axes with a common origin at the specified Z coordinate.
///
pub use scene::axes_mesh;
#[cfg(feature = "exact")]
/// Subdivide a curve into display chords with a bound under the selected policy.
///
pub use scene::curve_line_mesh;
#[cfg(feature = "exact")]
/// Render a connected path as independent line segments with retained evidence.
///
pub use scene::curve_path_line_mesh;
#[cfg(feature = "exact")]
/// Color each loop by its native material or hole role before combining the chords.
///
pub use scene::curve_region_line_mesh;
#[cfg(feature = "exact")]
/// Lay out a centered XY grid, allowing coincident lines when spacing is zero.
///
pub use scene::grid_mesh;
#[cfg(feature = "exact")]
/// Triangulate a polygon with holes and lift the triangles to a constant Z coordinate.
///
pub use scene::polygon_surface_mesh;
#[cfg(feature = "exact")]
/// Expand indexed triangles into a colored stream while preserving native positions.
///
pub use scene::triangle_mesh;
