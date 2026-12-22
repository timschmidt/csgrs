//! Optional exact planar-face triangulation and explicit chordal output.
//!
//! This module derives an index mesh from a validated BREP face without
//! changing or replacing the source model. Line-bounded planar faces can be
//! triangulated exactly. Any explicitly trimmed face has a separate,
//! unmistakably lossy chordal API: its policy controls parameter-space
//! subdivision, every emitted vertex is an exact [`Real`] evaluation of the
//! source surface, and triangle interiors carry no invented error guarantee.

use std::collections::HashMap;
use std::fmt;
use std::num::NonZeroUsize;

use hyperlimit::{PredicateOutcome, compare_reals};

use crate::reservation::{
    copy_slice, geometry_entry, reserve_geometry_slot, reserved_geometry_buffer,
};
use crate::{ArenaModel, FaceId, GeometryError, Orientation, Point2, Point3, Real, SurfaceKind};

/// Use strict predicates for every ear and boundary decision consumed by a face mesh.
const TRIANGULATION_CONTEXT: hypertri::TriangulationContext =
    hypertri::TriangulationContext::new(crate::STRICT_PREDICATES);

/// Exact derived triangulation of one line-bounded planar face.
#[derive(Clone, Debug)]
pub struct ExactPlanarFaceTriangulation {
    /// Exact face-chart coordinates in vertex-index order.
    parameters: Vec<Point2>,
    /// Model-space surface images in the same order as the parameters.
    points: Vec<Point3>,
    /// Face-oriented triples indexing both vertex arrays.
    triangles: Vec<[usize; 3]>,
}

impl ExactPlanarFaceTriangulation {
    /// Returns face-local exact parameter vertices.
    pub fn parameters(&self) -> &[Point2] {
        &self.parameters
    }

    /// Returns exact model-space images of [`Self::parameters`].
    pub fn points(&self) -> &[Point3] {
        &self.points
    }

    /// Returns oriented triangle indices into both vertex arrays.
    pub fn triangles(&self) -> &[[usize; 3]] {
        &self.triangles
    }
}

/// Explicit parameter-space sampling policy for lossy chordal output.
///
/// Each oriented boundary pcurve is divided into
/// [`Self::boundary_segments`] equal exact parameter intervals. HyperTRI then
/// triangulates that sampled parameter polygon, after which every triangle is
/// split into four by exact parameter midpoints for each
/// [`Self::interior_refinement_levels`] level.
///
/// A seam-free complete sphere has no boundary pcurve. For that family,
/// `boundary_segments` divides each longitude quadrant and each latitude
/// hemisphere into that many intervals. Each refinement level doubles both
/// grid dimensions. The seam exists only in the independent artifact.
///
/// This policy deliberately contains no geometric tolerance: until a
/// surface-specific enclosure proves a chord-error bound, such a tolerance
/// would be a request rather than a certificate.
#[derive(Clone, Copy, Debug, Eq, Hash, PartialEq)]
pub struct ChordalApproximationPolicy {
    /// Positive subdivisions per boundary use, or per longitude quadrant on a whole sphere.
    boundary_segments: NonZeroUsize,
    /// Four-way subdivisions of each trimmed-face triangle, or grid doublings on a sphere.
    interior_refinement_levels: u8,
}

impl ChordalApproximationPolicy {
    /// Constructs an explicit uniform parameter-space subdivision policy.
    pub const fn uniform(boundary_segments: NonZeroUsize, interior_refinement_levels: u8) -> Self {
        Self {
            boundary_segments,
            interior_refinement_levels,
        }
    }

    /// Returns boundary intervals per use, or cells per spherical quadrant.
    pub const fn boundary_segments(self) -> NonZeroUsize {
        self.boundary_segments
    }

    /// Returns midpoint refinement levels for trimmed faces, or grid doublings for whole spheres.
    pub const fn interior_refinement_levels(self) -> u8 {
        self.interior_refinement_levels
    }
}

/// Certified relationship between a chordal artifact and its source face.
#[derive(Clone, Copy, Debug, Eq, Hash, PartialEq)]
pub enum ChordalSourceRelation {
    /// Every vertex is an exact surface image of its retained exact parameter.
    ///
    /// Triangle edges and interiors are lossy model-space chords. No Hausdorff,
    /// normal, or curvature error bound is claimed.
    ExactAtVerticesOnly,
}

/// Lossy chordal approximation of a trimmed face or a complete sphere.
///
/// The source BREP remains authoritative and shares no mutable storage with
/// this artifact. `parameters[index]` is retained for every `points[index]`,
/// making the exact-at-vertices relation replayable.
#[derive(Clone, Debug)]
pub struct ArenaChordalFaceApproximation {
    /// Face slot in the arena from which this artifact was derived.
    source_face: FaceId,
    /// Family of the evaluated support surface.
    source_surface_kind: SurfaceKind,
    /// Subdivision policy used for this artifact.
    policy: ChordalApproximationPolicy,
    /// Exact face-chart coordinates in vertex-index order.
    parameters: Vec<Point2>,
    /// Model-space surface images in the same order as the parameters.
    points: Vec<Point3>,
    /// Face-oriented triples indexing both vertex arrays.
    triangles: Vec<[usize; 3]>,
}

impl ArenaChordalFaceApproximation {
    /// Returns the face from which this independent artifact was derived.
    pub const fn source_face(&self) -> FaceId {
        self.source_face
    }

    /// Returns the exact source-surface family.
    pub const fn source_surface_kind(&self) -> SurfaceKind {
        self.source_surface_kind
    }

    /// Returns the explicit policy used to derive this artifact.
    pub const fn policy(&self) -> ChordalApproximationPolicy {
        self.policy
    }

    /// Returns the exact relation certified by construction.
    pub const fn source_relation(&self) -> ChordalSourceRelation {
        ChordalSourceRelation::ExactAtVerticesOnly
    }

    /// Returns the retained exact face parameters.
    pub fn parameters(&self) -> &[Point2] {
        &self.parameters
    }

    /// Returns exact source-surface evaluations of [`Self::parameters`].
    pub fn points(&self) -> &[Point3] {
        &self.points
    }

    /// Returns oriented chordal triangle indices into both vertex arrays.
    pub fn triangles(&self) -> &[[usize; 3]] {
        &self.triangles
    }
}

/// Failure to derive an exact or explicitly chordal face artifact.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum TessellationError {
    /// The model does not contain the requested face.
    InvalidFace(
        /// Arena slot requested by the caller.
        FaceId,
    ),
    /// The face is not supported by a planar exact tessellation.
    UnsupportedSurface(
        /// Family of the source face’s support.
        SurfaceKind,
    ),
    /// A directed boundary image could not be represented as an exact line segment.
    CurvedBoundary,
    /// A boundaryless surface lacks a supported artifact-local parameter mesh.
    MissingFiniteBoundary,
    /// The requested mesh count or storage layout is unaddressable.
    RefinementOverflow,
    /// A parameter-boundary vertex omitted by the triangulation could not be
    /// reinserted into the derived boundary topology.
    BoundarySampleNotRetained,
    /// Exact geometry evaluation, a topology predicate or a mesh reservation failed.
    /// A refused mesh buffer carries numeric exhaustion.
    Geometry(
        /// Underlying geometry diagnostic, including numeric resource exhaustion.
        GeometryError,
    ),
    /// HyperTRI rejected the exact polygon input or could not certify an ear.
    Triangulation(
        /// Cause reported while triangulating the parameter polygon.
        hypertri::Error,
    ),
}

impl fmt::Display for TessellationError {
    /// Describe the rejected face or subdivision, preserving a nested diagnostic’s text.
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidFace(face) => write!(formatter, "invalid face ID {}", face.index()),
            Self::UnsupportedSurface(kind) => {
                write!(
                    formatter,
                    "exact face tessellation does not support {kind:?}"
                )
            }
            Self::CurvedBoundary => {
                formatter.write_str("exact planar tessellation requires line boundary images")
            }
            Self::MissingFiniteBoundary => formatter.write_str(
                "boundaryless face lacks a supported artifact-local parameter tessellation",
            ),
            Self::RefinementOverflow => formatter.write_str("mesh exceeds addressable storage"),
            Self::BoundarySampleNotRetained => {
                formatter.write_str("mesh boundary vertex was not retained")
            }
            Self::Geometry(error) => error.fmt(formatter),
            Self::Triangulation(error) => error.fmt(formatter),
        }
    }
}

impl std::error::Error for TessellationError {
    /// Expose the originating geometry or triangulation error when one exists.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Geometry(error) => Some(error),
            Self::Triangulation(error) => Some(error),
            _ => None,
        }
    }
}

impl From<GeometryError> for TessellationError {
    /// Retain the exact evaluation, numeric or predicate error for inspection.
    fn from(value: GeometryError) -> Self {
        Self::Geometry(value)
    }
}

impl From<hypertri::Error> for TessellationError {
    /// Retain the strict triangulator’s diagnostic for the parameter polygon.
    fn from(value: hypertri::Error) -> Self {
        Self::Triangulation(value)
    }
}

/// Triangulates one validated line-bounded planar face exactly.
///
/// The returned mesh is a derived value. It shares no mutable storage with the
/// source model, preserves every exact parameter/model-space vertex, and
/// orients triangles consistently with the BREP face orientation.
pub fn triangulate_planar_face(
    model: &ArenaModel,
    face_id: FaceId,
) -> Result<ExactPlanarFaceTriangulation, TessellationError> {
    crate::context::strict(|| {
        let face = model
            .face(face_id)
            .ok_or(TessellationError::InvalidFace(face_id))?;
        let surface = model
            .surface(face.surface())
            .expect("validated face surface ID");
        if surface.kind() != SurfaceKind::Plane {
            return Err(TessellationError::UnsupportedSurface(surface.kind()));
        }

        let (parameters, hole_indices) = sampled_boundaries(model, face_id, 1, true)?;

        let triangles = triangulate_boundaries(&parameters, &hole_indices, face.orientation())?;
        let points = surface_samples(surface, &parameters)?;
        Ok(ExactPlanarFaceTriangulation {
            parameters,
            points,
            triangles,
        })
    })
}

/// Derives an explicitly lossy chordal approximation of a trimmed face.
///
/// Every supported surface family is accepted when the face has an explicit
/// finite outer boundary. A complete seam-free sphere is also accepted through
/// an artifact-local periodic mesh. Boundary pcurves of every evaluable family
/// are sampled at exact uniform parameters. All boundary and refinement
/// parameters are computed with [`Real`]. Every output point is then evaluated
/// exactly from the immutable source surface.
///
/// Only vertices are certified to lie on the source. Triangle edges and
/// interiors are model-space chords with no geometric error bound.
pub fn approximate_face_chordally(
    model: &ArenaModel,
    face_id: FaceId,
    policy: ChordalApproximationPolicy,
) -> Result<ArenaChordalFaceApproximation, TessellationError> {
    crate::context::strict(|| {
        let face = model
            .face(face_id)
            .ok_or(TessellationError::InvalidFace(face_id))?;
        let surface = model
            .surface(face.surface())
            .expect("validated face surface ID");
        if face.outer().is_none() && surface.kind() == SurfaceKind::Sphere {
            return approximate_complete_sphere_chordally(
                face_id,
                surface,
                face.orientation(),
                policy,
            );
        }
        let (mut parameters, hole_indices) =
            sampled_boundaries(model, face_id, policy.boundary_segments.get(), false)?;
        let mut triangles = triangulate_boundaries(&parameters, &hole_indices, face.orientation())?;

        check_refined_layout(
            parameters.len(),
            &triangles,
            policy.interior_refinement_levels,
        )?;
        for _ in 0..policy.interior_refinement_levels {
            refine_triangles_at_exact_midpoints(&mut parameters, &mut triangles)?;
        }
        let points = surface_samples(surface, &parameters)?;

        Ok(ArenaChordalFaceApproximation {
            source_face: face_id,
            source_surface_kind: surface.kind(),
            policy,
            parameters,
            points,
            triangles,
        })
    })
}

/// Triangulate the exterior followed by its holes in face-chart order.
/// Give HyperTRI a private copy so its filters warm only the scratch
/// coordinates' approximation caches. Release those points and the flat
/// indices before repairing missing sites and orienting each triangle.
/// A refused copy or split discards the staged triangles.
fn triangulate_boundaries(
    parameters: &[Point2],
    hole_indices: &[usize],
    orientation: Orientation,
) -> Result<Vec<[usize; 3]>, TessellationError> {
    let mut triangles = {
        let vertices = copy_slice(parameters).map_err(mesh_storage_error)?;
        let indices = hypertri::earcut(&TRIANGULATION_CONTEXT, &vertices, hole_indices)?.value;
        let (triples, remainder) = indices.as_chunks::<3>();
        debug_assert!(remainder.is_empty());
        copy_slice(triples).map_err(mesh_storage_error)?
    };
    retain_all_boundary_samples(parameters, &mut triangles)?;
    for triangle in &mut triangles {
        orient_triangle(parameters, triangle, orientation)?;
    }
    Ok(triangles)
}

/// Check the byte extent as well as the element count before building a mesh array.
fn check_layout<T>(count: usize) -> Result<(), TessellationError> {
    std::alloc::Layout::array::<T>(count)
        .map(|_| ())
        .map_err(|_| TessellationError::RefinementOverflow)
}

/// Both the parameters and their spatial images must be indexable in the finished mesh.
fn check_vertex_count(count: usize) -> Result<(), TessellationError> {
    check_layout::<Point2>(count)?;
    check_layout::<Point3>(count)
}

/// Reserve one output array. Report allocator refusal separately from an impossible layout.
fn mesh_buffer<T>(count: usize) -> Result<Vec<T>, TessellationError> {
    reserved_geometry_buffer(count).map_err(mesh_storage_error)
}

/// Convert only a failed mesh layout to overflow. An addressable
/// reservation refused by the allocator keeps its numeric diagnosis.
fn mesh_storage_error(error: GeometryError) -> TessellationError {
    match error {
        GeometryError::Numeric(hyperreal::Problem::OutOfRange) => {
            TessellationError::RefinementOverflow
        }
        other => TessellationError::Geometry(other),
    }
}

/// Evaluate the exact support at each retained parameter, preserving the index order.
fn surface_samples(
    surface: &crate::Surface,
    parameters: &[Point2],
) -> Result<Vec<Point3>, TessellationError> {
    let mut points = mesh_buffer(parameters.len())?;
    for parameter in parameters {
        points.push(surface.evaluate_real(parameter)?);
    }
    Ok(points)
}

/// Sample a periodic longitude grid with one vertex at each pole. Close each
/// ring by index and reverse the triangle winding for a reversed sphere face.
fn approximate_complete_sphere_chordally(
    face_id: FaceId,
    surface: &crate::Surface,
    orientation: Orientation,
    policy: ChordalApproximationPolicy,
) -> Result<ArenaChordalFaceApproximation, TessellationError> {
    let mut segments_per_quadrant = policy.boundary_segments.get();
    for _ in 0..policy.interior_refinement_levels {
        segments_per_quadrant = segments_per_quadrant
            .checked_mul(2)
            .ok_or(TessellationError::RefinementOverflow)?;
    }
    let longitude_count = segments_per_quadrant
        .checked_mul(4)
        .ok_or(TessellationError::RefinementOverflow)?;
    let latitude_band_count = segments_per_quadrant
        .checked_mul(2)
        .ok_or(TessellationError::RefinementOverflow)?;
    let ring_count = latitude_band_count - 1;
    let parameter_count = ring_count
        .checked_mul(longitude_count)
        .and_then(|count| count.checked_add(2))
        .ok_or(TessellationError::RefinementOverflow)?;
    let triangle_count = ring_count
        .checked_mul(longitude_count)
        .and_then(|count| count.checked_mul(2))
        .ok_or(TessellationError::RefinementOverflow)?;

    check_vertex_count(parameter_count)?;
    check_layout::<[usize; 3]>(triangle_count)?;

    let pi = Real::pi();
    let two_pi = &pi * Real::from(2);
    let half_pi = (pi.clone() / Real::from(2)).map_err(GeometryError::Numeric)?;
    let longitude_denominator = Real::from(
        u128::try_from(longitude_count).map_err(|_| TessellationError::RefinementOverflow)?,
    );
    let latitude_denominator = Real::from(
        u128::try_from(latitude_band_count).map_err(|_| TessellationError::RefinementOverflow)?,
    );
    let mut parameters = mesh_buffer(parameter_count)?;
    parameters.push(Point2::new(Real::zero(), -half_pi.clone()));
    for latitude_index in 1..latitude_band_count {
        let latitude_fraction = (Real::from(
            u128::try_from(latitude_index).map_err(|_| TessellationError::RefinementOverflow)?,
        ) / &latitude_denominator)
            .map_err(GeometryError::Numeric)?;
        let latitude = -half_pi.clone() + &pi * latitude_fraction;
        for longitude_index in 0..longitude_count {
            let longitude_fraction = (Real::from(
                u128::try_from(longitude_index)
                    .map_err(|_| TessellationError::RefinementOverflow)?,
            ) / &longitude_denominator)
                .map_err(GeometryError::Numeric)?;
            parameters.push(Point2::new(&two_pi * longitude_fraction, latitude.clone()));
        }
    }
    parameters.push(Point2::new(Real::zero(), half_pi));

    let south = 0;
    let north = parameters.len() - 1;
    let ring_start = |ring: usize| 1 + ring * longitude_count;
    let mut triangles = mesh_buffer(triangle_count)?;
    for longitude in 0..longitude_count {
        let next = (longitude + 1) % longitude_count;
        triangles.push([south, ring_start(0) + next, ring_start(0) + longitude]);
    }
    for ring in 0..ring_count - 1 {
        let lower = ring_start(ring);
        let upper = ring_start(ring + 1);
        for longitude in 0..longitude_count {
            let next = (longitude + 1) % longitude_count;
            triangles.extend_from_slice(&[
                [lower + longitude, lower + next, upper + next],
                [lower + longitude, upper + next, upper + longitude],
            ]);
        }
    }
    let last_ring = ring_start(ring_count - 1);
    for longitude in 0..longitude_count {
        let next = (longitude + 1) % longitude_count;
        triangles.push([last_ring + longitude, last_ring + next, north]);
    }
    if orientation == Orientation::Reversed {
        for triangle in &mut triangles {
            triangle.swap(1, 2);
        }
    }
    debug_assert_eq!(parameters.len(), parameter_count);
    debug_assert_eq!(triangles.len(), triangle_count);
    let points = surface_samples(surface, &parameters)?;
    Ok(ArenaChordalFaceApproximation {
        source_face: face_id,
        source_surface_kind: SurfaceKind::Sphere,
        policy,
        parameters,
        points,
        triangles,
    })
}

/// Flatten the outer loop followed by holes, retaining each directed use's start
/// and excluding its end (the next use supplies it). Exact planar meshing consumes
/// the certified line image; chordal meshing samples the authored pcurve domain.
fn sampled_boundaries(
    model: &ArenaModel,
    face_id: FaceId,
    segments_per_use: usize,
    lines_only: bool,
) -> Result<(Vec<Point2>, Vec<usize>), TessellationError> {
    debug_assert!(segments_per_use > 0);
    let face = model
        .face(face_id)
        .ok_or(TessellationError::InvalidFace(face_id))?;
    let mut hole_indices = mesh_buffer(face.inner().len())?;
    let outer = face
        .outer()
        .ok_or(TessellationError::MissingFiniteBoundary)?;
    let wires = std::iter::once(&outer).chain(face.inner().iter());
    let use_count = wires
        .clone()
        .try_fold(0usize, |count, &id| {
            let wire = model.wire(id).expect("validated face wire ID");
            count.checked_add(wire.edge_uses().len())
        })
        .ok_or(TessellationError::RefinementOverflow)?;
    let sample_count = use_count
        .checked_mul(segments_per_use)
        .ok_or(TessellationError::RefinementOverflow)?;
    check_vertex_count(sample_count)?;
    let mut parameters = mesh_buffer(sample_count)?;
    let denominator = Real::from(
        u128::try_from(segments_per_use).map_err(|_| TessellationError::RefinementOverflow)?,
    );
    for (wire_index, wire_id) in wires.enumerate() {
        if wire_index > 0 {
            hole_indices.push(parameters.len());
        }
        if lines_only {
            // Exact triangulation consumes the geometric line boundary. A
            // validated regular plane/canonical-line correspondence can retain
            // a nonlinear authored pcurve without changing this complete image.
            // Keep one image per edge use so split vertices are preserved.
            for curve in model.model_wire_curve_images(*wire_id)? {
                let Some(hypercurve::CurveGeometry2::Line(line)) = curve.geometry() else {
                    return Err(TessellationError::CurvedBoundary);
                };
                for segment in 0..segments_per_use {
                    let numerator = Real::from(
                        u128::try_from(segment)
                            .map_err(|_| TessellationError::RefinementOverflow)?,
                    );
                    let fraction = (numerator / &denominator).map_err(GeometryError::Numeric)?;
                    parameters.push(Point2::new(
                        line.start().x() + (line.end().x() - line.start().x()) * &fraction,
                        line.start().y() + (line.end().y() - line.start().y()) * &fraction,
                    ));
                }
            }
            continue;
        }
        let wire = model.wire(*wire_id).expect("validated face wire ID");
        for edge_use_id in wire.edge_uses() {
            let edge_use = model
                .edge_use(*edge_use_id)
                .expect("validated wire edge-use ID");
            let pcurve = model
                .pcurve(edge_use.pcurve())
                .expect("validated edge-use pcurve ID");
            let span = pcurve.represented_end()? - pcurve.represented_start()?;
            for segment in 0..segments_per_use {
                let numerator = Real::from(
                    u128::try_from(segment).map_err(|_| TessellationError::RefinementOverflow)?,
                );
                let fraction = (numerator / &denominator).map_err(GeometryError::Numeric)?;
                let parameter = pcurve.represented_start()? + &span * fraction;
                parameters.push(pcurve.evaluate_real(&parameter)?);
            }
        }
    }
    Ok((parameters, hole_indices))
}

/// Identify a mesh edge by its endpoint indices in either direction.
/// Distinct samples at the same spatial position retain distinct IDs.
fn ordered_edge(first: usize, second: usize) -> (usize, usize) {
    (first.min(second), first.max(second))
}

/// Reinsert each unused sample by splitting a singly incident triangle edge at
/// its strict interior. Fail if no such certified boundary segment exists.
/// Reserve each new triangle before replacing its parent. On failure,
/// earlier complete splits may remain in this private scratch mesh.
fn retain_all_boundary_samples(
    parameters: &[Point2],
    triangles: &mut Vec<[usize; 3]>,
) -> Result<(), TessellationError> {
    for sample in 0..parameters.len() {
        if triangles.iter().flatten().any(|index| *index == sample) {
            continue;
        }
        let mut edge_counts = HashMap::<(usize, usize), usize>::new();
        for triangle in triangles.iter() {
            for (first, second) in [
                (triangle[0], triangle[1]),
                (triangle[1], triangle[2]),
                (triangle[2], triangle[0]),
            ] {
                let key = ordered_edge(first, second);
                *geometry_entry(&mut edge_counts, key)
                    .map_err(mesh_storage_error)?
                    .or_default() += 1;
            }
        }

        let mut insertion = None;
        'triangles: for (triangle_index, triangle) in triangles.iter().enumerate() {
            for edge_index in 0..3 {
                let (first, second, opposite) = match edge_index {
                    0 => (triangle[0], triangle[1], triangle[2]),
                    1 => (triangle[1], triangle[2], triangle[0]),
                    _ => (triangle[2], triangle[0], triangle[1]),
                };
                let key = ordered_edge(first, second);
                if edge_counts.get(&key) == Some(&1)
                    && point_strictly_inside_segment(
                        &parameters[sample],
                        &parameters[first],
                        &parameters[second],
                    )?
                {
                    insertion = Some((triangle_index, first, second, opposite));
                    break 'triangles;
                }
            }
        }
        let Some((triangle_index, first, second, opposite)) = insertion else {
            return Err(TessellationError::BoundarySampleNotRetained);
        };
        reserve_geometry_slot(triangles).map_err(mesh_storage_error)?;
        triangles[triangle_index] = [first, sample, opposite];
        triangles.push([sample, second, opposite]);
    }
    Ok(())
}

/// Test collinearity, exclude both endpoints and check both closed coordinate ranges.
fn point_strictly_inside_segment(
    point: &Point2,
    start: &Point2,
    end: &Point2,
) -> Result<bool, GeometryError> {
    let cross =
        (&point.x - &start.x) * (&end.y - &start.y) - (&point.y - &start.y) * (&end.x - &start.x);
    if decided_comparison(&cross, &Real::zero())? != std::cmp::Ordering::Equal {
        return Ok(false);
    }
    let point_is_start = decided_comparison(&point.x, &start.x)? == std::cmp::Ordering::Equal
        && decided_comparison(&point.y, &start.y)? == std::cmp::Ordering::Equal;
    let point_is_end = decided_comparison(&point.x, &end.x)? == std::cmp::Ordering::Equal
        && decided_comparison(&point.y, &end.y)? == std::cmp::Ordering::Equal;
    if point_is_start || point_is_end {
        return Ok(false);
    }
    Ok(coordinate_between(&point.x, &start.x, &end.x)?
        && coordinate_between(&point.y, &start.y, &end.y)?)
}

/// Test closed interval membership with either endpoint order under strict comparison.
fn coordinate_between(value: &Real, first: &Real, second: &Real) -> Result<bool, GeometryError> {
    let order = decided_comparison(first, second)?;
    let (minimum, maximum) = if order == std::cmp::Ordering::Greater {
        (second, first)
    } else {
        (first, second)
    };
    Ok(
        decided_comparison(value, minimum)? != std::cmp::Ordering::Less
            && decided_comparison(value, maximum)? != std::cmp::Ordering::Greater,
    )
}

/// Return strict scalar order or propagate the unresolved predicate and its stage.
fn decided_comparison(first: &Real, second: &Real) -> Result<std::cmp::Ordering, GeometryError> {
    match compare_reals(first, second, crate::STRICT_PREDICATES) {
        PredicateOutcome::Decided { value, .. } => Ok(value),
        PredicateOutcome::Unknown { needed, stage } => {
            Err(GeometryError::PredicateUnresolved { needed, stage })
        }
    }
}

/// Check all requested levels before allocating the first refined mesh. Every
/// retained vertex occurs in a triangle. Three vertex slots per final triangle
/// therefore bound the required storage. Only near the host layout limit do
/// we need to count vertices shared between triangles.
fn check_refined_layout(
    vertices: usize,
    triangles: &[[usize; 3]],
    levels: u8,
) -> Result<(), TessellationError> {
    if levels == 0 {
        return Ok(());
    }
    let final_triangles = (0..levels)
        .try_fold(triangles.len(), |count, _| count.checked_mul(4))
        .ok_or(TessellationError::RefinementOverflow)?;
    check_layout::<[usize; 3]>(final_triangles)?;
    // The addressable triangle layout already holds three usize indices per face.
    if check_vertex_count(3 * final_triangles).is_ok() {
        return Ok(());
    }
    check_vertex_count(refined_vertex_count(vertices, triangles, levels)?)
}

/// Count midpoint indices in a subdivision of indexed triangles. Each undirected
/// edge contributes one new vertex and two child edges. Each distinct triangle
/// contributes three interior edges and four child faces. Count shared indices
/// independently of winding or coincident spatial coordinates. The caller has
/// already checked storage for the final triangle count. Every input triangle
/// has three distinct indices and every input vertex belongs to a triangle.
fn refined_vertex_count(
    mut vertices: usize,
    triangles: &[[usize; 3]],
    levels: u8,
) -> Result<usize, TessellationError> {
    let mut edges = mesh_buffer(3 * triangles.len())?;
    let mut faces = mesh_buffer(triangles.len())?;
    for &triangle in triangles {
        let mut face = triangle;
        face.sort_unstable();
        let [a, b, c] = face;
        edges.extend([[a, b], [a, c], [b, c]]);
        faces.push(face);
    }
    edges.sort_unstable();
    edges.dedup();
    faces.sort_unstable();
    faces.dedup();
    let mut edge_count = edges.len();
    let mut face_count = faces.len();
    for _ in 0..levels {
        // Each intermediate mesh fits within the prechecked final index count.
        vertices += edge_count;
        edge_count = 2 * edge_count + 3 * face_count;
        face_count *= 4;
    }
    Ok(vertices)
}

/// Subdivide each oriented triangle into four, sharing one new vertex per undirected edge.
fn refine_triangles_at_exact_midpoints(
    parameters: &mut Vec<Point2>,
    triangles: &mut Vec<[usize; 3]>,
) -> Result<(), TessellationError> {
    let refined_capacity = triangles
        .len()
        .checked_mul(4)
        .ok_or(TessellationError::RefinementOverflow)?;
    let mut edge_midpoints = HashMap::new();
    let mut refined = mesh_buffer(refined_capacity)?;
    for &[a, b, c] in triangles.iter() {
        let ab = exact_midpoint_index(parameters, &mut edge_midpoints, a, b)?;
        let bc = exact_midpoint_index(parameters, &mut edge_midpoints, b, c)?;
        let ca = exact_midpoint_index(parameters, &mut edge_midpoints, c, a)?;
        refined.extend_from_slice(&[[a, ab, ca], [ab, b, bc], [ca, bc, c], [ab, bc, ca]]);
    }
    *triangles = refined;
    Ok(())
}

/// Reuse the indexed midpoint of an unordered edge or append its exact
/// chart-coordinate average. Secure both the parameter slot and the map
/// entry before publishing either. Earlier midpoints can remain on error.
fn exact_midpoint_index(
    parameters: &mut Vec<Point2>,
    edge_midpoints: &mut HashMap<(usize, usize), usize>,
    first: usize,
    second: usize,
) -> Result<usize, TessellationError> {
    let key = ordered_edge(first, second);
    if let Some(index) = edge_midpoints.get(&key) {
        return Ok(*index);
    }
    let midpoint = Point2::new(
        ((&parameters[first].x + &parameters[second].x) / Real::from(2))
            .map_err(GeometryError::Numeric)?,
        ((&parameters[first].y + &parameters[second].y) / Real::from(2))
            .map_err(GeometryError::Numeric)?,
    );
    let index = parameters.len();
    reserve_geometry_slot(parameters).map_err(mesh_storage_error)?;
    let slot = geometry_entry(edge_midpoints, key).map_err(mesh_storage_error)?;
    parameters.push(midpoint);
    slot.or_insert(index);
    Ok(index)
}

/// Use the signed chart area to order the vertices for the requested face orientation.
fn orient_triangle(
    points: &[Point2],
    triangle: &mut [usize; 3],
    orientation: Orientation,
) -> Result<(), GeometryError> {
    let [first, second, third] = triangle.map(|index| &points[index]);
    let signed_double_area = (&second.x - &first.x) * (&third.y - &first.y)
        - (&second.y - &first.y) * (&third.x - &first.x);
    let order = match compare_reals(&signed_double_area, &Real::zero(), crate::STRICT_PREDICATES) {
        PredicateOutcome::Decided { value, .. } => value,
        PredicateOutcome::Unknown { needed, stage } => {
            return Err(GeometryError::PredicateUnresolved { needed, stage });
        }
    };
    let should_be_positive = orientation == Orientation::Forward;
    if (order == std::cmp::Ordering::Greater) != should_be_positive {
        triangle.swap(1, 2);
    }
    Ok(())
}

#[cfg(test)]
/// Check exact planar meshes, source evaluation of chordal samples and policy limits.
mod tests {
    use super::*;
    use hyperlimit::point3_equal;

    /// Embed an integer fixture coordinate exactly.
    fn r(value: i32) -> Real {
        Real::from(value)
    }

    /// Compare shared midpoint counts with square grids, including a repeated
    /// face with opposite winding. Its indices acquire the same midpoints.
    #[test]
    fn refined_vertex_counts_follow_index_incidence() {
        for triangles in [
            &[[0, 1, 2], [2, 1, 3]][..],
            &[[0, 1, 2], [2, 1, 3], [2, 1, 0]],
        ] {
            for levels in 0..=4 {
                let side = (1usize << levels) + 1;
                assert_eq!(
                    refined_vertex_count(4, triangles, levels).unwrap(),
                    side * side
                );
            }
        }
    }

    /// Check layout decisions on both sides of the host byte limit using the
    /// exact square-grid counts, without allocating any refined mesh.
    #[test]
    fn square_refinement_layout_matches_the_complete_grid() {
        for level in 0..usize::BITS / 2 {
            let n = 1usize << level;
            let vertices = (n + 1) * (n + 1);
            let indexable = std::alloc::Layout::array::<[usize; 3]>(2 * n * n).is_ok()
                && std::alloc::Layout::array::<Point2>(vertices).is_ok()
                && std::alloc::Layout::array::<Point3>(vertices).is_ok();
            let result = check_refined_layout(4, &[[0, 1, 2], [2, 1, 3]], level as u8);
            assert_eq!(
                result,
                if indexable {
                    Ok(())
                } else {
                    Err(TessellationError::RefinementOverflow)
                }
            );
        }
    }

    /// Exercise the five fixed mesh buffers on a cap with one square hole.
    /// Every failed attempt must leave the source available to the next one.
    fn retry_trimmed_storage<T>(mesh: impl Fn() -> Result<T, TessellationError>) -> T {
        use crate::reservation::with_refused_layout;
        for refused in [
            with_refused_layout::<usize, _>(Some(1), 0, &mesh).err(),
            with_refused_layout::<Point2, _>(Some(8), 0, &mesh).err(),
            with_refused_layout::<Point2, _>(Some(8), 1, &mesh).err(),
            with_refused_layout::<[usize; 3], _>(Some(8), 0, &mesh).err(),
            with_refused_layout::<Point3, _>(Some(8), 0, &mesh).err(),
        ] {
            assert_eq!(
                refused,
                Some(TessellationError::Geometry(GeometryError::Numeric(
                    hyperreal::Problem::Exhausted
                )))
            );
        }
        #[cfg(feature = "dispatch-trace")]
        for policy in [
            hypercurve::PredicatePolicy::STRICT,
            hypercurve::PredicatePolicy::APPROXIMATE_512,
        ] {
            hypercurve::evaluate_under(policy, || {
                use hyperreal::dispatch_trace;
                mesh().unwrap();
                dispatch_trace::reset();
                dispatch_trace::with_recording(&mesh).unwrap();
                let trace = dispatch_trace::take_trace();
                assert_eq!(
                    trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
                    50
                );
                assert_eq!(
                    trace.path_count("hyperlimit", "orient2d", "certified-real-det2-filter"),
                    8
                );
            })
            .certified()
            .unwrap();
        }
        mesh().unwrap()
    }

    /// Both public paths recover the perforated cap from a fresh archive.
    /// At one segment per straight use the two parameter polygons coincide.
    #[test]
    fn mesh_storage_trimmed_cap() {
        let (outer, hole) = square_annulus();
        let body = crate::builder::extrude_region(&outer, &[hole], r(0), r(2)).unwrap();
        let archive = body.model().to_json().unwrap();
        let model = crate::RawModel::from_json(&archive, &crate::ArchiveLimits::default())
            .unwrap()
            .validate()
            .unwrap();
        let face = model.faces().nth(1).unwrap();
        let exact = || crate::tessellation::triangulate_planar_face(face);
        let policy = ChordalApproximationPolicy::uniform(NonZeroUsize::MIN, 0);
        let sampled = || crate::tessellation::approximate_face_chordally(face, policy);
        let planar = retry_trimmed_storage(exact);
        let chordal = retry_trimmed_storage(sampled);
        assert_eq!(chordal.source_face(), face);
        assert_eq!(chordal.policy(), policy);
        assert_eq!(
            chordal.source_relation(),
            ChordalSourceRelation::ExactAtVerticesOnly
        );
        assert_eq!(planar.triangles().len(), 8);
        assert_eq!(chordal.parameters(), planar.parameters());
        assert_eq!(chordal.points(), planar.points());
        assert_eq!(chordal.triangles(), planar.triangles());
        assert_eq!(model.to_json().unwrap(), archive);
    }

    /// Restore two collinear sites on the same boundary edge. A failed
    /// reservation must preserve both the original face and any prior split.
    #[test]
    fn mesh_storage_boundary_split() {
        use crate::reservation::with_refused_reservation;
        let points = [(0, 0), (1, 0), (2, 0), (3, 0), (0, 3)].map(|(x, y)| Point2::new(r(x), r(y)));
        let mut triangles = vec![[0, 3, 4]];
        let exhausted =
            TessellationError::Geometry(GeometryError::Numeric(hyperreal::Problem::Exhausted));
        let restore =
            |triangles: &mut Vec<[usize; 3]>| retain_all_boundary_samples(&points, triangles);
        assert_eq!(
            with_refused_reservation::<((usize, usize), usize), _>(0, || restore(&mut triangles)),
            Err(exhausted.clone())
        );
        assert_eq!(triangles, [[0, 3, 4]]);
        assert_eq!(
            with_refused_reservation::<[usize; 3], _>(0, || restore(&mut triangles)),
            Err(exhausted.clone())
        );
        assert_eq!(triangles, [[0, 3, 4]]);
        assert_eq!(
            with_refused_reservation::<((usize, usize), usize), _>(1, || restore(&mut triangles)),
            Err(exhausted)
        );
        assert_eq!(triangles, [[0, 1, 4], [1, 3, 4]]);
        restore(&mut triangles).unwrap();
        assert_eq!(triangles, [[0, 1, 4], [1, 2, 4], [2, 3, 4]]);
    }

    /// The two map directions must share one exact midpoint. A failed
    /// append or map growth must leave both tables ready for another try.
    #[test]
    fn mesh_storage_midpoint() {
        use crate::reservation::with_refused_reservation;
        let endpoints = [Point2::new(r(0), r(1)), Point2::new(r(2), r(5))];
        let mut parameters = endpoints.to_vec();
        let mut midpoints = HashMap::new();
        for refused in [
            with_refused_reservation::<Point2, _>(0, || {
                exact_midpoint_index(&mut parameters, &mut midpoints, 0, 1)
            }),
            with_refused_reservation::<((usize, usize), usize), _>(0, || {
                exact_midpoint_index(&mut parameters, &mut midpoints, 1, 0)
            }),
        ] {
            assert_eq!(
                refused,
                Err(TessellationError::Geometry(GeometryError::Numeric(
                    hyperreal::Problem::Exhausted
                )))
            );
        }
        assert_eq!(parameters, endpoints);
        assert!(midpoints.is_empty());
        for (a, b) in [(1, 0), (0, 1)] {
            assert_eq!(
                exact_midpoint_index(&mut parameters, &mut midpoints, a, b),
                Ok(2)
            );
        }
        assert_eq!(parameters.len(), 3);
        assert_eq!(parameters[2], Point2::new(r(1), r(3)));
        assert_eq!(midpoints.len(), 1);
        assert_eq!(midpoints[&(0, 1)], 2);
    }

    /// A sample away from every edge cannot be restored. The same
    /// storage and incidence diagnostics apply to both meshing APIs.
    #[test]
    fn mesh_storage_diagnostics() {
        let points = [(0, 0), (3, 0), (0, 3), (1, 1)].map(|(x, y)| Point2::new(r(x), r(y)));
        let mut triangles = vec![[0, 1, 2]];
        let missing = retain_all_boundary_samples(&points, &mut triangles).unwrap_err();
        assert_eq!(missing, TessellationError::BoundarySampleNotRetained);
        assert_eq!(missing.to_string(), "mesh boundary vertex was not retained");
        assert_eq!(triangles, [[0, 1, 2]]);
        let overflow = mesh_buffer::<[usize; 3]>(usize::MAX).unwrap_err();
        assert_eq!(overflow, TessellationError::RefinementOverflow);
        assert_eq!(overflow.to_string(), "mesh exceeds addressable storage");
    }

    /// A counterclockwise four-unit square with a clockwise two-unit hole.
    fn square_annulus() -> (Vec<Point2>, Vec<Point2>) {
        let outer = vec![
            Point2::new(r(0), r(0)),
            Point2::new(r(4), r(0)),
            Point2::new(r(4), r(4)),
            Point2::new(r(0), r(4)),
        ];
        let hole = vec![
            Point2::new(r(1), r(1)),
            Point2::new(r(1), r(3)),
            Point2::new(r(3), r(3)),
            Point2::new(r(3), r(1)),
        ];
        (outer, hole)
    }

    /// Check cap vertex images and opposite winding on the two ends of a perforated prism.
    #[test]
    fn exact_planar_face_tessellation_preserves_holes_and_orientation() {
        let (outer, hole) = square_annulus();
        let (model, _) =
            crate::construction::extrude_region(&outer, std::slice::from_ref(&hole), r(0), r(2))
                .unwrap();
        let top = FaceId::from_index(1).unwrap();
        let mesh = triangulate_planar_face(&model, top).unwrap();
        assert_eq!(mesh.parameters().len(), 8);
        assert_eq!(mesh.triangles().len(), 8);
        for (parameter, point) in mesh.parameters().iter().zip(mesh.points()) {
            assert_eq!(
                point3_equal(
                    point,
                    &Point3::new(parameter.x.clone(), parameter.y.clone(), r(2)),
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(true)
            );
        }
        for triangle in mesh.triangles() {
            let [a, b, c] = triangle.map(|index| &mesh.parameters()[index]);
            let signed = (&b.x - &a.x) * (&c.y - &a.y) - (&b.y - &a.y) * (&c.x - &a.x);
            assert_eq!(
                compare_reals(&signed, &Real::zero(), crate::STRICT_PREDICATES).value(),
                Some(std::cmp::Ordering::Greater)
            );
        }

        // Cancel opposite interior half-edges. The top cap must have exactly
        // the authored outer boundary and the oppositely wound hole boundary.
        let mut directed = std::collections::BTreeSet::new();
        for &[a, b, c] in mesh.triangles() {
            for (start, end) in [(a, b), (b, c), (c, a)] {
                if !directed.remove(&(end, start)) {
                    assert!(directed.insert((start, end)));
                }
            }
        }
        for ring in [&outer, &hole] {
            for (start, end) in ring.iter().zip(ring.iter().cycle().skip(1)) {
                let index = |p| {
                    mesh.parameters()
                        .iter()
                        .position(|sample| sample == p)
                        .unwrap()
                };
                assert!(directed.remove(&(index(start), index(end))));
            }
        }
        assert!(directed.is_empty());

        let bottom = FaceId::from_index(0).unwrap();
        let bottom_mesh = triangulate_planar_face(&model, bottom).unwrap();
        for triangle in bottom_mesh.triangles() {
            let [a, b, c] = triangle.map(|index| &bottom_mesh.parameters()[index]);
            let signed = (&b.x - &a.x) * (&c.y - &a.y) - (&b.y - &a.y) * (&c.x - &a.x);
            assert_eq!(
                compare_reals(&signed, &Real::zero(), crate::STRICT_PREDICATES).value(),
                Some(std::cmp::Ordering::Less)
            );
        }
    }

    /// Distinguish curved planar cap boundaries from nonplanar cylinder walls.
    #[test]
    fn exact_planar_path_rejects_curved_and_nonplanar_faces() {
        let (model, _) = crate::construction::cylinder(r(2), r(3)).unwrap();
        assert_eq!(
            triangulate_planar_face(&model, FaceId::from_index(0).unwrap()).unwrap_err(),
            TessellationError::CurvedBoundary
        );
        assert_eq!(
            triangulate_planar_face(&model, FaceId::from_index(2).unwrap()).unwrap_err(),
            TessellationError::UnsupportedSurface(SurfaceKind::Cylinder)
        );
    }

    /// Replay every rational Bézier patch sample and verify refinement uses every vertex.
    #[test]
    fn chordal_output_is_explicit_and_exact_at_every_vertex() {
        let control_points = vec![
            vec![
                Point3::new(r(0), r(0), r(0)),
                Point3::new(r(1), r(0), r(2)),
                Point3::new(r(2), r(0), r(0)),
            ],
            vec![
                Point3::new(r(0), r(1), r(1)),
                Point3::new(r(1), r(1), r(3)),
                Point3::new(r(2), r(1), r(1)),
            ],
            vec![
                Point3::new(r(0), r(2), r(0)),
                Point3::new(r(1), r(2), r(2)),
                Point3::new(r(2), r(2), r(0)),
            ],
        ];
        let patch = crate::TensorPatch::RationalBezier {
            control_points,
            weights: vec![vec![r(1); 3]; 3],
        };
        let (model, faces) = crate::construction::tensor_patch_shell(vec![patch]).unwrap();
        let source_json = model.to_json().unwrap();
        let policy = ChordalApproximationPolicy::uniform(NonZeroUsize::new(1).unwrap(), 2);
        let artifact = approximate_face_chordally(&model, faces[0], policy).unwrap();

        assert_eq!(artifact.source_face(), faces[0]);
        assert_eq!(artifact.source_surface_kind(), SurfaceKind::RationalBezier);
        assert_eq!(artifact.policy(), policy);
        assert_eq!(
            artifact.source_relation(),
            ChordalSourceRelation::ExactAtVerticesOnly
        );
        assert_eq!(artifact.triangles().len(), 32);
        let face = model.face(faces[0]).unwrap();
        let surface = model.surface(face.surface()).unwrap();
        for (parameter, point) in artifact.parameters().iter().zip(artifact.points()) {
            assert_eq!(
                point3_equal(
                    point,
                    &surface.evaluate_real(parameter).unwrap(),
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(true)
            );
        }
        for index in 0..artifact.parameters().len() {
            assert!(
                artifact
                    .triangles()
                    .iter()
                    .flatten()
                    .any(|retained| *retained == index)
            );
        }
        assert_eq!(model.to_json().unwrap(), source_json);
    }

    /// Subdivide a weighted NURBS patch on its authored nonunit knot intervals.
    #[test]
    fn chordal_policy_retains_nurbs_domain_samples() {
        let patch = crate::TensorPatch::Nurbs {
            u_degree: 1,
            v_degree: 1,
            control_points: vec![
                vec![Point3::new(r(0), r(0), r(0)), Point3::new(r(2), r(0), r(1))],
                vec![Point3::new(r(0), r(2), r(1)), Point3::new(r(2), r(2), r(0))],
            ],
            weights: vec![vec![r(1), r(2)], vec![r(1), r(2)]],
            u_knots: vec![r(2), r(2), r(5), r(5)],
            v_knots: vec![r(-3), r(-3), r(1), r(1)],
        };
        let (model, faces) = crate::construction::tensor_patch_shell(vec![patch]).unwrap();
        let policy = ChordalApproximationPolicy::uniform(NonZeroUsize::new(2).unwrap(), 1);
        let artifact = approximate_face_chordally(&model, faces[0], policy).unwrap();
        assert_eq!(artifact.source_surface_kind(), SurfaceKind::Nurbs);
        assert_eq!(artifact.triangles().len(), 24);
        assert!(
            artifact
                .parameters()
                .iter()
                .any(|parameter| parameter.x == r(2) && parameter.y == r(-1))
        );
    }

    /// Verify cylinder cap and wall samples and produce triangles for a toroidal face.
    #[test]
    fn chordal_output_accepts_curved_trims_and_analytic_surfaces() {
        let policy = ChordalApproximationPolicy::uniform(NonZeroUsize::new(3).unwrap(), 1);
        let (cylinder, _) = crate::construction::cylinder(r(2), r(3)).unwrap();
        for face_index in 0..6 {
            let face_id = FaceId::from_index(face_index).unwrap();
            let artifact = approximate_face_chordally(&cylinder, face_id, policy).unwrap();
            let face = cylinder.face(face_id).unwrap();
            let surface = cylinder.surface(face.surface()).unwrap();
            assert_eq!(artifact.source_surface_kind(), surface.kind());
            assert!(!artifact.triangles().is_empty());
            for (parameter, point) in artifact.parameters().iter().zip(artifact.points()) {
                assert_eq!(
                    point3_equal(
                        point,
                        &surface.evaluate_real(parameter).unwrap(),
                        crate::STRICT_PREDICATES
                    )
                    .value(),
                    Some(true)
                );
            }
            for index in 0..artifact.parameters().len() {
                assert!(
                    artifact
                        .triangles()
                        .iter()
                        .flatten()
                        .any(|retained| *retained == index)
                );
            }
        }

        let (torus, _) = crate::construction::torus(r(3), r(1)).unwrap();
        let torus_face = FaceId::from_index(0).unwrap();
        let artifact = approximate_face_chordally(&torus, torus_face, policy).unwrap();
        assert_eq!(artifact.source_surface_kind(), SurfaceKind::Torus);
        assert!(!artifact.triangles().is_empty());
    }

    /// Check wrapped sphere incidence, exact sample images and outward triangle normals.
    #[test]
    fn chordal_output_derives_a_seam_without_mutating_a_whole_sphere() {
        let policy = ChordalApproximationPolicy::uniform(NonZeroUsize::new(1).unwrap(), 1);
        let (sphere, _) = crate::construction::sphere(r(2)).unwrap();
        let source_json = sphere.to_json().unwrap();
        let face_id = FaceId::from_index(0).unwrap();
        let artifact = approximate_face_chordally(&sphere, face_id, policy).unwrap();
        assert_eq!(artifact.source_surface_kind(), SurfaceKind::Sphere);
        assert_eq!(artifact.parameters().len(), 26);
        assert_eq!(artifact.triangles().len(), 48);
        let face = sphere.face(face_id).unwrap();
        let surface = sphere.surface(face.surface()).unwrap();
        for (parameter, point) in artifact.parameters().iter().zip(artifact.points()) {
            assert_eq!(
                point3_equal(
                    point,
                    &surface.evaluate_real(parameter).unwrap(),
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(true)
            );
        }
        for index in 0..artifact.parameters().len() {
            assert!(
                artifact
                    .triangles()
                    .iter()
                    .flatten()
                    .any(|retained| *retained == index)
            );
        }
        for triangle in artifact.triangles() {
            let [a, b, c] = triangle.map(|index| &artifact.points()[index]);
            let normal = (b - a).cross(&(c - a));
            let radial =
                crate::Vector3::new([&a.x + &b.x + &c.x, &a.y + &b.y + &c.y, &a.z + &b.z + &c.z]);
            assert_eq!(
                compare_reals(
                    &normal.dot(&radial),
                    &Real::zero(),
                    crate::STRICT_PREDICATES
                )
                .value(),
                Some(std::cmp::Ordering::Greater)
            );
        }
        assert_eq!(sphere.to_json().unwrap(), source_json);
    }

    /// Reject sphere grid count overflow before any grid is constructed.
    #[test]
    fn chordal_sphere_refinement_overflow_is_explicit() {
        let policy = ChordalApproximationPolicy::uniform(NonZeroUsize::new(1).unwrap(), u8::MAX);
        let (sphere, _) = crate::construction::sphere(r(2)).unwrap();
        assert_eq!(
            approximate_face_chordally(&sphere, FaceId::from_index(0).unwrap(), policy)
                .unwrap_err(),
            TessellationError::RefinementOverflow
        );
    }
}
