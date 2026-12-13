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

#[cfg(feature = "exact")]
pub use camera::ExactCamera;
pub use camera::{ApproxPoint3, Projection64, ScreenPoint, Viewport};
pub use error::{Error, Result};
#[cfg(feature = "exact")]
pub use geometry::{ExactMesh, ExactVertex, TriangleOrientation};
#[cfg(feature = "exact")]
pub use hyperlattice::{Point3, Vector2, Vector3};
#[cfg(feature = "exact")]
pub use hyperlimit::{Certainty, Escalation, PredicatePolicy, RefinementNeed};
#[cfg(feature = "exact")]
pub use hyperreal::{Rational, Real};
#[cfg(feature = "exact")]
pub use hypertri::{Point2, TriangulationContext, TriangulationOutcome};
pub use render::{Color3, Primitive, RenderVertex64};
#[cfg(feature = "exact")]
pub use scene::{
    CertifiedCurveLineMesh, CertifiedCurveRegionLineMesh, CertifiedCurveRegionLoopLineEvidence,
    axes_mesh, curve_line_mesh, curve_path_line_mesh, curve_region_line_mesh, grid_mesh,
    polygon_surface_mesh, triangle_mesh,
};
