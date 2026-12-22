//! Exact planar triangulation and explicit chordal approximations.
//!
//! Both operations use strict predicates for trimmed boundaries. A failed
//! HyperTRI call returns [`TessellationError::Triangulation`]. For mesh
//! buffers reserved here, an unaddressable layout returns
//! [`TessellationError::RefinementOverflow`] and an allocator refusal
//! returns [`TessellationError::Geometry`] with numeric exhaustion.
//! Neither operation publishes a partial mesh or bounds total memory use.

use super::*;
/// Uniform sampling density for a chordal face mesh.
pub use crate::meshing::ChordalApproximationPolicy;
/// Fidelity of the indexed sample points to the exact surface.
pub use crate::meshing::ChordalSourceRelation;
/// Exact indexed triangles of a line-bounded planar face.
pub use crate::meshing::ExactPlanarFaceTriangulation;
/// Typed failures of strict triangulation, sampling and mesh sizing.
pub use crate::meshing::TessellationError;

/// A derived chordal approximation retaining its exact source revision.
#[derive(Clone, Debug)]
pub struct ChordalFaceApproximation {
    /// Keeps the exact model revision and its face arena alive for later queries.
    source: Model,
    /// Sample coordinates, triangle indices and the face slot in that revision.
    data: crate::meshing::ArenaChordalFaceApproximation,
}

impl ChordalFaceApproximation {
    /// Returns the exact source face in its retained revision.
    pub fn source_face(&self) -> FaceRef<'_> {
        FaceRef {
            model: &self.source,
            id: self.data.source_face(),
        }
    }
    /// Returns the source carrier family.
    pub fn source_surface_kind(&self) -> SurfaceKind {
        self.data.source_surface_kind()
    }
    /// Returns the explicitly requested approximation policy.
    pub fn policy(&self) -> ChordalApproximationPolicy {
        self.data.policy()
    }
    /// Certifies each stored point as the exact surface image of its parameter.
    /// The chords carry no distance, normal or trimmed-region coverage guarantee.
    pub fn source_relation(&self) -> ChordalSourceRelation {
        self.data.source_relation()
    }
    /// Borrows face-chart samples in the same vertex order as the spatial points.
    pub fn parameters(&self) -> &[Point2] {
        self.data.parameters()
    }
    /// Borrows the exact surface evaluation at each retained parameter.
    pub fn points(&self) -> &[Point3] {
        self.data.points()
    }
    /// Borrows triangle indices into the samples.
    pub fn triangles(&self) -> &[[usize; 3]] {
        self.data.triangles()
    }
}

/// Triangulate a planar face whose directed boundary images are line segments.
///
/// The mesh retains boundary vertices, including those on holes, and follows
/// face orientation. Each triangle indexes the same vertices in the
/// parameter and spatial arrays. A nonlinear authored pcurve can qualify through its
/// certified line image. Curved boundaries and nonplanar supports return
/// distinct errors. Strict predicates can also fail to decide the triangulation.
pub fn triangulate_planar_face(
    face: FaceRef<'_>,
) -> Result<ExactPlanarFaceTriangulation, TessellationError> {
    crate::meshing::triangulate_planar_face(&face.model.inner, face.id)
}

/// Sample a trimmed face or a complete sphere under the supplied subdivision policy.
///
/// A trimmed face uses the parameter domains of its boundary pcurves. A whole
/// sphere uses a periodic grid with shared poles. Triangle interiors are chords.
/// The returned artifact owns a clone of the source revision for exact queries.
/// A refused mesh reservation returns [`TessellationError::Geometry`] with
/// numeric exhaustion. An unaddressable layout returns [`TessellationError::RefinementOverflow`].
/// The policy specifies sampling density and supplies no total work or memory budget.
pub fn approximate_face_chordally(
    face: FaceRef<'_>,
    policy: ChordalApproximationPolicy,
) -> Result<ChordalFaceApproximation, TessellationError> {
    crate::meshing::approximate_face_chordally(&face.model.inner, face.id, policy).map(|data| {
        ChordalFaceApproximation {
            source: face.model.clone(),
            data,
        }
    })
}
