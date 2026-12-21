//! CSG grammar over native [`hypermesh::TriangleMesh`] geometry.
//!
//! This module owns modeling vocabulary, not a second mesh carrier. Primitive
//! constructors, transforms, and Boolean composition all accept or return the
//! native Hypermesh type.
//!
//! Primitive constructors return [`ValidationError`] on invalid parameters,
//! undecided strict predicates, unsupported representations, or checked buffer
//! capacity/reservation failures. Dimensions and radii are nonnegative; a
//! supported zero-size collapse yields canonical empty geometry after validation;
//! not every zero parameter describes such a collapse (see the `torus` constructor when enabled).
//! Frustum/cylinder height is directed and may be negative. Sample counts need
//! at least three segments and two sphere/ellipsoid stacks. Nonempty tori need
//! `major_radius > minor_radius`. Only successful results are cached.
//!
//! Exact sampled coordinates are retained; construction does not certify
//! analytic-surface fidelity or inherited provenance. Capacity checks are not
//! total-work or heap-byte budgets. Scalar growth, secondary allocations and
//! cancellation remain outside the constructor resource contract.

use crate::context::{GeometryContext, GeometryDecisions, GeometryOutcome};
use crate::errors::ValidationError;
use crate::session::IntoReal;
use hyperlattice::{Aabb, Matrix4, Point3, Real, Vector3};
use hypermesh::{
    BooleanExpression, BooleanOp, BooleanProgram, HypermeshError, HypermeshResult, Plane,
    Triangle, TriangleMesh,
};
use hyperreal::RealSign;
use std::num::NonZeroU32;

pub mod cache;

use cache::{
    DistributionParameters, PrimitiveParameters, retain_distribution, retain_merge,
    retained_distribution, retained_merge, retained_primitive,
};
#[cfg(feature = "curve")]
use cache::{retain_flatten, retain_slice, retained_flatten, retained_slice};

#[cfg(feature = "curve")]
/// Planar slice output: filled region, unfilled section strings, and path list.
///
/// [`slice_z_with_context`] currently leaves the third component empty. Native
/// source-edge parameters and triangle-incidence records are not retained in
/// this tuple; use [`TriangleMesh::slice_z`] when those records are needed.
pub type SliceResult = (
    hypercurve::CurveRegion2,
    Vec<hypercurve::CurveString2>,
    Vec<hypercurve::CurvePath2>,
);

#[cfg(feature = "metaballs")]
/// Supplies one inverse-square source to the solid field sampler.
///
pub use crate::implicit::metaballs::MetaBall;
#[cfg(feature = "metaballs")]
/// Reports normalized field samples and mesh counts for a metaball extraction.
///
pub use crate::implicit::metaballs::MetaballDiagnostics;
#[cfg(feature = "sdf")]
/// Reports signs relative to the isovalue and extrema of the unshifted field.
///
pub use crate::implicit::sdf::SdfDiagnostics;

/// Classify a primitive parameter under strict policy, preserving undecided failure.
/// The supplied predicate label identifies the decision in `ValidationError`.
fn primitive_sign(value: &Real, predicate: &'static str) -> Result<RealSign, ValidationError> {
    GeometryDecisions::new(GeometryContext::STRICT).sign(value, predicate)
}

/// Certify a nonnegative primitive parameter, retaining the zero/positive sign.
/// A negative sign becomes `NegativeParameter`; inability to decide remains an error.
fn nonnegative(value: &Real, name: &'static str) -> Result<RealSign, ValidationError> {
    match primitive_sign(value, name)? {
        RealSign::Negative => Err(ValidationError::NegativeParameter { name }),
        sign => Ok(sign),
    }
}

/// Check an integer resolution against an inclusive minimum.
/// Failure retains the field name, required minimum and actual supplied count.
pub(crate) const fn sample_minimum(
    value: usize,
    min: usize,
    name: &'static str,
) -> Result<(), ValidationError> {
    if value < min {
        Err(ValidationError::InvalidResolution {
            name,
            min,
            actual: value,
        })
    } else {
        Ok(())
    }
}

/// Validate an optional element count and its inline byte size for a `Vec<T>`.
/// `None`, multiplication overflow, or more than `isize::MAX` bytes becomes
/// `CapacityOverflow`. Does not account for heap data owned by each element,
/// allocator overhead, total work or allocations made elsewhere.
pub(crate) fn capacity<T>(count: Option<usize>) -> Result<usize, ValidationError> {
    count
        .filter(|count| {
            count
                .checked_mul(std::mem::size_of::<T>())
                .is_some_and(|bytes| bytes <= isize::MAX as usize)
        })
        .ok_or(ValidationError::CapacityOverflow)
}

/// Create an empty vector after checked exact reservation for `count` elements.
/// Count/inline-size failure is `CapacityOverflow`; reservation failure is
/// `AllocationFailed`. The vector length remains zero and no elements are initialized.
pub(crate) fn reserved<T>(count: usize) -> Result<Vec<T>, ValidationError> {
    let mut values = Vec::new();
    values
        .try_reserve_exact(capacity::<T>(Some(count))?)
        .map_err(|_| ValidationError::AllocationFailed { elements: count })?;
    Ok(values)
}

/// Reserve room for `additional` elements after checking `len + additional`.
///
/// Overflow of the count or inline byte size is typed separately from reservation
/// failure. Existing length and contents are unchanged; spare capacity may grow.
/// This checks one vector, not a total memory or computation budget.
pub(crate) fn reserve_additional<T>(
    values: &mut Vec<T>,
    additional: usize,
) -> Result<(), ValidationError> {
    let elements = capacity::<T>(values.len().checked_add(additional))?;
    values
        .try_reserve(additional)
        .map_err(|_| ValidationError::AllocationFailed { elements })
}

/// Build `(sin, cos)` pairs at exact angles `2π k / count` for `0 <= k < count`.
/// Requires at least one sample, checks integer conversion and reservation, and
/// does not duplicate the endpoint. Polygon callers impose their stronger minimum.
fn sampled_circle(count: usize) -> Result<Vec<(Real, Real)>, ValidationError> {
    sample_minimum(count, 1, "circle samples")?;
    let denominator =
        Real::from(u64::try_from(count).map_err(|_| ValidationError::CapacityOverflow)?);
    let mut samples = reserved(count)?;
    for index in 0..count {
        let fraction = (Real::from(
            u64::try_from(index).map_err(|_| ValidationError::CapacityOverflow)?,
        ) / &denominator)?;
        let angle = Real::tau() * fraction;
        samples.push((angle.clone().sin(), angle.cos()));
    }
    Ok(samples)
}

/// Convert authored index triples into native triangles with declared-coordinate evidence.
/// Does not check indices, winding, closure, degeneracy or analytic-source fidelity.
/// The iterator collection can allocate outside the checked reservation helpers.
fn indexed(
    positions: Vec<Point3>,
    triangles: impl IntoIterator<Item = [usize; 3]>,
) -> TriangleMesh {
    TriangleMesh::from_construction(
        positions,
        triangles
            .into_iter()
            .map(|[a, b, c]| Triangle::new(a, b, c))
            .collect(),
        hypermesh::ConstructionEvidence::DECLARED_COORDINATES,
    )
}

/// Forward a primitive builder's purported convex mesh to [`indexed`].
/// The name records caller intent; this helper performs no convexity validation
/// and attaches no additional convexity proof.
fn indexed_convex(
    positions: Vec<Point3>,
    triangles: impl IntoIterator<Item = [usize; 3]>,
) -> TriangleMesh {
    indexed(positions, triangles)
}

/// Canonical empty mesh with no positions or triangles and declared-coordinate evidence.
/// No prior construction history or analytic source is implied by this new value.
pub fn empty() -> TriangleMesh {
    TriangleMesh::from_construction(
        Vec::new(),
        Vec::new(),
        hypermesh::ConstructionEvidence::DECLARED_COORDINATES,
    )
}

/// Axis-aligned cube spanning `[0, width]` on each axis.
///
/// Imports width exactly and delegates to [`cuboid`] under strict predicates.
/// A negative or undecided width fails; zero produces canonical empty geometry.
pub fn cube(width: impl IntoReal) -> Result<TriangleMesh, ValidationError> {
    let width = width.into_real()?;
    cuboid(width.clone(), width.clone(), width)
}

/// Axis-aligned cuboid with its minimum corner at the origin.
///
/// Width, length and height are X/Y/Z dimensions. All must be certified
/// nonnegative under strict predicates, even if another dimension is zero.
/// A zero dimension returns canonical empty geometry; positive dimensions produce
/// eight exact corners and twelve triangles. Successful meshes may be reused by
/// the structural-parameter [`cache`] without changing those coordinates.
pub fn cuboid(
    width: impl IntoReal,
    length: impl IntoReal,
    height: impl IntoReal,
) -> Result<TriangleMesh, ValidationError> {
    let width = width.into_real()?;
    let length = length.into_real()?;
    let height = height.into_real()?;
    let parameters =
        PrimitiveParameters::Cuboid(width.clone(), length.clone(), height.clone());
    retained_primitive(parameters, || cuboid_uncached(width, length, height))
}

/// Validate XYZ dimensions, then emit eight corners and twelve authored triangles.
/// All signs are checked before accepting a zero-dimension collapse as empty.
/// This fixed-size builder does not pass its allocations through `reserved`.
fn cuboid_uncached(
    width: Real,
    length: Real,
    height: Real,
) -> Result<TriangleMesh, ValidationError> {
    let signs = [
        nonnegative(&width, "width")?,
        nonnegative(&length, "length")?,
        nonnegative(&height, "height")?,
    ];
    if signs.contains(&RealSign::Zero) {
        return Ok(empty());
    }
    let zero = Real::zero();
    let positions = vec![
        Point3::new(zero.clone(), zero.clone(), zero.clone()),
        Point3::new(width.clone(), zero.clone(), zero.clone()),
        Point3::new(width.clone(), length.clone(), zero.clone()),
        Point3::new(zero.clone(), length.clone(), zero),
        Point3::new(Real::zero(), Real::zero(), height.clone()),
        Point3::new(width.clone(), Real::zero(), height.clone()),
        Point3::new(width, length.clone(), height.clone()),
        Point3::new(Real::zero(), length, height),
    ];
    Ok(indexed_convex(
        positions,
        [
            [0, 3, 2],
            [0, 2, 1],
            [4, 5, 6],
            [4, 6, 7],
            [0, 1, 5],
            [0, 5, 4],
            [3, 7, 6],
            [3, 6, 2],
            [0, 4, 7],
            [0, 7, 3],
            [1, 2, 6],
            [1, 6, 5],
        ],
    ))
}

/// Tessellated sphere centered at the origin, with its poles on the Y axis.
///
/// Requires nonnegative radius, at least three longitude segments and two
/// pole-to-pole stacks. Resolution and primary capacities are checked even for
/// zero radius, which then returns canonical empty geometry. Nonempty output
/// has `segments * (stacks - 1) + 2` positions and
/// `2 * segments * (stacks - 1)` triangles.
///
/// At longitude θ and polar angle φ, the point is
/// `(r cos θ sin φ, r cos φ, r sin θ sin φ)`. Trigonometric coordinates remain
/// native exact expressions, but faces form a sampled polyhedron, not an analytic
/// sphere. Construction evidence records sampling; no surface error bound is returned.
pub fn sphere(
    radius: impl IntoReal,
    segments: usize,
    stacks: usize,
) -> Result<TriangleMesh, ValidationError> {
    let radius = radius.into_real()?;
    let parameters = PrimitiveParameters::Sphere(radius.clone(), segments, stacks);
    retained_primitive(parameters, || sphere_uncached(radius, segments, stacks))
}

/// Build a longitude/latitude polyhedron with shared north and south poles.
/// Validate segment/stack minima, radius sign and primary capacities before an
/// empty-radius return. Nonempty results carry the sampling qualification.
fn sphere_uncached(
    radius: Real,
    segments: usize,
    stacks: usize,
) -> Result<TriangleMesh, ValidationError> {
    sample_minimum(segments, 3, "segments")?;
    sample_minimum(stacks, 2, "stacks")?;
    let radius_sign = nonnegative(&radius, "radius")?;
    let position_capacity = capacity::<Point3>(
        segments
            .checked_mul(stacks - 1)
            .and_then(|count| count.checked_add(2)),
    )?;
    let triangle_capacity = capacity::<[usize; 3]>(
        segments
            .checked_mul(stacks - 1)
            .and_then(|count| count.checked_mul(2)),
    )?;
    if radius_sign == RealSign::Zero {
        return Ok(empty());
    }
    let mut positions = reserved(position_capacity)?;
    let mut triangles = reserved(triangle_capacity)?;
    let longitudes = sampled_circle(segments)?;
    let stack_count =
        Real::from(u64::try_from(stacks).map_err(|_| ValidationError::CapacityOverflow)?);
    let mut latitudes = reserved(stacks - 1)?;
    for stack in 1..stacks {
        let fraction = (Real::from(
            u64::try_from(stack).map_err(|_| ValidationError::CapacityOverflow)?,
        ) / &stack_count)?;
        let angle = Real::pi() * fraction;
        latitudes.push((angle.clone().sin(), angle.cos()));
    }
    positions.push(Point3::new(Real::zero(), radius.clone(), Real::zero()));
    for (longitude_sin, longitude_cos) in &longitudes {
        positions.extend(latitudes.iter().map(|(latitude_sin, latitude_cos)| {
            Point3::new(
                radius.clone() * longitude_cos.clone() * latitude_sin.clone(),
                radius.clone() * latitude_cos.clone(),
                radius.clone() * longitude_sin.clone() * latitude_sin.clone(),
            )
        }));
    }
    let south = positions.len();
    positions.push(Point3::new(Real::zero(), -radius, Real::zero()));
    for longitude in 0..segments {
        let next = (longitude + 1) % segments;
        let slot = |longitude: usize, latitude: usize| {
            if latitude == 0 {
                0
            } else if latitude == stacks {
                south
            } else {
                1 + longitude * (stacks - 1) + latitude - 1
            }
        };
        triangles.push([slot(longitude, 0), slot(next, 1), slot(longitude, 1)]);
        for latitude in 1..stacks - 1 {
            triangles.push([
                slot(longitude, latitude),
                slot(next, latitude),
                slot(next, latitude + 1),
            ]);
            triangles.push([
                slot(longitude, latitude),
                slot(next, latitude + 1),
                slot(longitude, latitude + 1),
            ]);
        }
        triangles.push([
            slot(longitude, stacks - 1),
            slot(next, stacks - 1),
            slot(longitude, stacks),
        ]);
    }
    Ok(
        indexed_convex(positions, triangles).with_inherited_construction(
            hypermesh::ConstructionEvidence::DECLARED_COORDINATES.with_sampling(),
        ),
    )
}

/// Tessellated cylinder from the origin to `(0, 0, height)`.
///
/// Height is directed and may be negative. Radius must be nonnegative and at
/// least three segments are required. Delegates to [`frustum`] with equal radii;
/// zero height or radius yields empty geometry after validation. Nonempty output
/// is a sampled polygonal solid with construction qualifications.
pub fn cylinder(
    radius: impl IntoReal,
    height: impl IntoReal,
    segments: usize,
) -> Result<TriangleMesh, ValidationError> {
    let radius = radius.into_real()?;
    let height = height.into_real()?;
    frustum(radius.clone(), radius, height, segments)
}

/// Tessellated ellipsoid obtained by scaling the sampled unit sphere along XYZ.
///
/// All three radii must be nonnegative; segment/stack requirements match [`sphere`].
/// Sign and primary capacity checks precede an empty result for any zero radius.
/// Positive radii preserve the unit sphere's angular lattice and sampling history;
/// exact coordinates do not make the triangular surface an analytic ellipsoid.
pub fn ellipsoid(
    radius_x: impl IntoReal,
    radius_y: impl IntoReal,
    radius_z: impl IntoReal,
    segments: usize,
    stacks: usize,
) -> Result<TriangleMesh, ValidationError> {
    let radius_x = radius_x.into_real()?;
    let radius_y = radius_y.into_real()?;
    let radius_z = radius_z.into_real()?;
    let parameters = PrimitiveParameters::Ellipsoid(
        radius_x.clone(),
        radius_y.clone(),
        radius_z.clone(),
        segments,
        stacks,
    );
    retained_primitive(parameters, || {
        ellipsoid_uncached(radius_x, radius_y, radius_z, segments, stacks)
    })
}

/// Validate all radii and counts before scaling a sampled unit sphere.
/// A certified zero radius yields canonical empty geometry; negative or unresolved
/// radii fail even when another radius is zero. The unit-sphere sampling history
/// is carried through the strict scale operation.
fn ellipsoid_uncached(
    radius_x: Real,
    radius_y: Real,
    radius_z: Real,
    segments: usize,
    stacks: usize,
) -> Result<TriangleMesh, ValidationError> {
    sample_minimum(segments, 3, "segments")?;
    sample_minimum(stacks, 2, "stacks")?;
    let signs = [
        nonnegative(&radius_x, "radius_x")?,
        nonnegative(&radius_y, "radius_y")?,
        nonnegative(&radius_z, "radius_z")?,
    ];
    capacity::<Point3>(
        segments
            .checked_mul(stacks - 1)
            .and_then(|count| count.checked_add(2)),
    )?;
    capacity::<[usize; 3]>(
        segments
            .checked_mul(stacks - 1)
            .and_then(|count| count.checked_mul(2)),
    )?;
    if signs.contains(&RealSign::Zero) {
        return Ok(empty());
    }
    scale(
        &sphere(Real::one(), segments, stacks)?,
        radius_x,
        radius_y,
        radius_z,
    )
}

/// Tessellated conical frustum from the origin to `(0, 0, height)`.
///
/// Height is signed. Bottom/top radii belong to the start/end centers respectively
/// and must be nonnegative. Delegates to [`frustum_between`], including its sample
/// phase, cone-tip, empty-collapse and typed-failure rules.
pub fn frustum(
    radius_bottom: impl IntoReal,
    radius_top: impl IntoReal,
    height: impl IntoReal,
    segments: usize,
) -> Result<TriangleMesh, ValidationError> {
    let radius_bottom = radius_bottom.into_real()?;
    let radius_top = radius_top.into_real()?;
    let height = height.into_real()?;
    frustum_between(
        Point3::origin(),
        Point3::new(Real::zero(), Real::zero(), height),
        radius_bottom,
        radius_top,
        segments,
    )
}

/// Tessellated conical frustum between two exact points.
///
/// Sample `k` of `segments` lies at angle `2 pi k / segments` in the frame
/// `(u, v)` that `Vector3::orthonormal_basis_checked` returns for the axis.
/// For the +Z axis of [`cylinder`] and [`frustum`], `u = -y` and `v = +x`,
/// so sample 0 is at `(0, -radius)` and the samples run counterclockwise
/// seen from +Z. `curve::circle` and OpenSCAD start at
/// `(radius, 0)`; the two sample sets coincide only when `segments` is a
/// multiple of four.
///
/// Requires at least three segments and nonnegative endpoint radii. Resolution,
/// radius signs and primary capacities are checked before empty collapse. A zero
/// radius at one end is a cone tip; two zero radii or coincident centers give
/// canonical empty geometry. Otherwise axis normalization and basis construction
/// must succeed. Nonempty output records sampling without an analytic fidelity bound.
pub fn frustum_between(
    start: Point3,
    end: Point3,
    start_radius: impl IntoReal,
    end_radius: impl IntoReal,
    segments: usize,
) -> Result<TriangleMesh, ValidationError> {
    let start_radius = start_radius.into_real()?;
    let end_radius = end_radius.into_real()?;
    let parameters = PrimitiveParameters::FrustumBetween(
        Box::new(start.clone()),
        Box::new(end.clone()),
        start_radius.clone(),
        end_radius.clone(),
        segments,
    );
    retained_primitive(parameters, || {
        frustum_between_uncached(start, end, start_radius, end_radius, segments)
    })
}

/// Emit endpoint cap fans and connecting sides in an orthonormal axis frame.
/// Zero endpoint radii become cone tips; coincident centers or two zero radii
/// yield empty geometry after resolution, sign and primary capacity checks.
/// Native normalization or frame construction may fail even after axis classification.
fn frustum_between_uncached(
    start: Point3,
    end: Point3,
    start_radius: Real,
    end_radius: Real,
    segments: usize,
) -> Result<TriangleMesh, ValidationError> {
    sample_minimum(segments, 3, "segments")?;
    let bottom_degenerate = nonnegative(&start_radius, "start_radius")? == RealSign::Zero;
    let top_degenerate = nonnegative(&end_radius, "end_radius")? == RealSign::Zero;
    let position_capacity =
        capacity::<Point3>(segments.checked_mul(2).and_then(|count| count.checked_add(2)))?;
    let triangle_capacity = capacity::<[usize; 3]>(segments.checked_mul(4))?;
    let direction = &end - &start;
    let direction_sign = primitive_sign(&direction.dot(&direction), "frustum length squared")?;
    if direction_sign == RealSign::Zero || (bottom_degenerate && top_degenerate) {
        return Ok(empty());
    }
    let axis = direction.normalize_checked()?;
    let (axis_x, axis_y) = axis.orthonormal_basis_checked()?;
    let mut positions = reserved(position_capacity)?;
    let mut triangles = reserved(triangle_capacity)?;
    let samples = sampled_circle(segments)?;
    let bottom_center = positions.len();
    positions.push(start.clone());
    let top_center = positions.len();
    positions.push(end.clone());
    let bottom_base = positions.len();
    if !bottom_degenerate {
        positions.extend(samples.iter().map(|(sin, cos)| {
            start.clone()
                + axis_x.clone() * (start_radius.clone() * cos.clone())
                + axis_y.clone() * (start_radius.clone() * sin.clone())
        }));
    }
    let top_base = positions.len();
    if !top_degenerate {
        positions.extend(samples.iter().map(|(sin, cos)| {
            end.clone()
                + axis_x.clone() * (end_radius.clone() * cos.clone())
                + axis_y.clone() * (end_radius.clone() * sin.clone())
        }));
    }
    for index in 0..segments {
        let next = (index + 1) % segments;
        if !bottom_degenerate {
            triangles.push([bottom_center, bottom_base + next, bottom_base + index]);
        }
        if !top_degenerate {
            triangles.push([top_center, top_base + index, top_base + next]);
        }
        match (bottom_degenerate, top_degenerate) {
            (true, false) => {
                triangles.push([bottom_center, top_base + next, top_base + index])
            },
            (false, true) => {
                triangles.push([bottom_base + index, bottom_base + next, top_center])
            },
            (false, false) => {
                triangles.push([bottom_base + index, bottom_base + next, top_base + next]);
                triangles.push([bottom_base + index, top_base + next, top_base + index]);
            },
            (true, true) => {},
        }
    }
    Ok(
        indexed_convex(positions, triangles).with_inherited_construction(
            hypermesh::ConstructionEvidence::DECLARED_COORDINATES.with_sampling(),
        ),
    )
}

/// Exact regular octahedron with vertices at ±`radius` on the coordinate axes.
///
/// The nonnegative radius is the circumradius, not the edge length. Strict sign
/// failure is typed; zero gives canonical empty geometry. Positive radius gives
/// six vertices and eight faces without sampling an analytic surface.
pub fn octahedron(radius: impl IntoReal) -> Result<TriangleMesh, ValidationError> {
    let radius = radius.into_real()?;
    let parameters = PrimitiveParameters::Octahedron(radius.clone());
    retained_primitive(parameters, || octahedron_uncached(radius))
}

/// Validate radius and emit six axial vertices with eight fixed triangular faces.
/// Zero radius yields canonical empty geometry; no sampling approximation is introduced.
fn octahedron_uncached(radius: Real) -> Result<TriangleMesh, ValidationError> {
    if nonnegative(&radius, "radius")? == RealSign::Zero {
        return Ok(empty());
    }
    let negative = -radius.clone();
    Ok(indexed_convex(
        vec![
            Point3::new(radius.clone(), Real::zero(), Real::zero()),
            Point3::new(negative.clone(), Real::zero(), Real::zero()),
            Point3::new(Real::zero(), radius.clone(), Real::zero()),
            Point3::new(Real::zero(), negative.clone(), Real::zero()),
            Point3::new(Real::zero(), Real::zero(), radius),
            Point3::new(Real::zero(), Real::zero(), negative),
        ],
        [
            [4, 0, 2],
            [4, 2, 1],
            [4, 1, 3],
            [4, 3, 0],
            [5, 2, 0],
            [5, 1, 2],
            [5, 3, 1],
            [5, 0, 3],
        ],
    ))
}

/// Exact regular icosahedron centered at the origin with the given circumradius.
///
/// The nonnegative radius scales normalized golden-ratio vertices. Positive radius
/// gives twelve vertices and twenty faces; zero gives canonical empty geometry.
/// Uses strict sign validation and native algebraic coordinates, not float vertices.
pub fn icosahedron(radius: impl IntoReal) -> Result<TriangleMesh, ValidationError> {
    let radius = radius.into_real()?;
    let parameters = PrimitiveParameters::Icosahedron(radius.clone());
    retained_primitive(parameters, || icosahedron_uncached(radius))
}

/// Scale twelve normalized golden-ratio vertices and emit twenty fixed faces.
/// Radius is the circumradius. Zero yields empty geometry; square-root and
/// normalization expectations concern the fixed positive canonical construction.
fn icosahedron_uncached(radius: Real) -> Result<TriangleMesh, ValidationError> {
    if nonnegative(&radius, "radius")? == RealSign::Zero {
        return Ok(empty());
    }
    let phi =
        (Real::one() + Real::from(5_u8).sqrt().expect("five is positive")) / Real::from(2_u8);
    let phi = phi?;
    let raw = [
        [-Real::one(), phi.clone(), Real::zero()],
        [Real::one(), phi.clone(), Real::zero()],
        [-Real::one(), -phi.clone(), Real::zero()],
        [Real::one(), -phi.clone(), Real::zero()],
        [Real::zero(), -Real::one(), phi.clone()],
        [Real::zero(), Real::one(), phi.clone()],
        [Real::zero(), -Real::one(), -phi.clone()],
        [Real::zero(), Real::one(), -phi.clone()],
        [phi.clone(), Real::zero(), -Real::one()],
        [phi.clone(), Real::zero(), Real::one()],
        [-phi.clone(), Real::zero(), -Real::one()],
        [-phi, Real::zero(), Real::one()],
    ];
    let positions = raw
        .into_iter()
        .map(|[x, y, z]| {
            let vector = Vector3::from_xyz(x, y, z);
            let unit = vector
                .normalize_checked()
                .expect("canonical icosahedron vertices are nonzero");
            Point3::origin() + unit * radius.clone()
        })
        .collect();
    Ok(indexed_convex(
        positions,
        [
            [0, 11, 5],
            [0, 5, 1],
            [0, 1, 7],
            [0, 7, 10],
            [0, 10, 11],
            [1, 5, 9],
            [5, 11, 4],
            [11, 10, 2],
            [10, 7, 6],
            [7, 1, 8],
            [3, 9, 4],
            [3, 4, 2],
            [3, 2, 6],
            [3, 6, 8],
            [3, 8, 9],
            [4, 9, 5],
            [2, 4, 11],
            [6, 2, 10],
            [8, 6, 7],
            [9, 8, 1],
        ],
    ))
}

/// Tessellated arrow on the segment from `start` to `start + direction`.
///
/// Requires at least three segments. A certified zero direction yields empty
/// geometry after primary capacity checks. For length L, the shaft occupies 4L/5
/// with radius 3L/100; the head occupies L/5 with base radius 3L/50. Ordinarily
/// the tip is at the end. With `mirrored`, the tip is at `start` and the shaft
/// extends toward the end; this does not reflect coordinates through a plane.
///
/// Builds three sampled rings, cap fans, shoulders and side triangles. Strict face
/// orientation decisions precede shared-edge orientation propagation and a final
/// aggregate orientation decision. Zero orientation yields `UnsupportedPrimitive`;
/// undecided predicates and native normalization failures remain typed. The edge
/// pass is not a general mesh-validity certificate. Adjacency tables and scalar
/// expression allocations are outside the primary checked buffer reservations.
/// Nonempty output retains sampling qualifications and is not primitive-cached.
pub fn arrow(
    start: Point3,
    direction: Vector3,
    segments: usize,
    mirrored: bool,
) -> Result<TriangleMesh, ValidationError> {
    sample_minimum(segments, 3, "segments")?;
    let position_capacity =
        capacity::<Point3>(segments.checked_mul(3).and_then(|count| count.checked_add(2)))?;
    let triangle_capacity = capacity::<[usize; 3]>(segments.checked_mul(7))?;
    let squared_length = direction.dot(&direction);
    if primitive_sign(&squared_length, "arrow length squared")? == RealSign::Zero {
        return Ok(empty());
    }
    let axis = direction.normalize_checked()?;
    let (axis_x, axis_y) = axis.orthonormal_basis_checked()?;
    let length = squared_length.sqrt()?;
    let ratio = |numerator: u8, denominator: u8| {
        (Real::from(numerator) / Real::from(denominator))
            .expect("arrow ratio denominator is nonzero")
    };
    let shaft_length = length.clone() * ratio(4, 5);
    let head_length = length.clone() - shaft_length.clone();
    let shaft_radius = length.clone() * ratio(3, 100);
    let head_radius = length * ratio(3, 50);
    let end = start.clone() + direction;
    let joint = if mirrored {
        start.clone() + axis.clone() * head_length
    } else {
        start.clone() + axis.clone() * shaft_length
    };
    let (shaft_start, shaft_end, tip, shoulder_faces_positive) = if mirrored {
        (joint.clone(), end, start, true)
    } else {
        (start, joint.clone(), end, false)
    };
    let samples = sampled_circle(segments)?;
    let ring = |center: &Point3, radius: &Real| {
        samples
            .iter()
            .map(|(sin, cos)| {
                center.clone()
                    + axis_x.clone() * (radius.clone() * cos.clone())
                    + axis_y.clone() * (radius.clone() * sin.clone())
            })
            .collect::<Vec<_>>()
    };
    let mut positions = reserved(position_capacity)?;
    let shaft_start_center = positions.len();
    positions.push(shaft_start.clone());
    let tip_index = positions.len();
    positions.push(tip);
    let shaft_start_ring = positions.len();
    positions.extend(ring(&shaft_start, &shaft_radius));
    let shaft_joint_ring = positions.len();
    positions.extend(ring(&shaft_end, &shaft_radius));
    let head_joint_ring = positions.len();
    positions.extend(ring(&joint, &head_radius));
    let mut triangles = reserved(triangle_capacity)?;
    for index in 0..segments {
        let next = (index + 1) % segments;
        if mirrored {
            triangles.push([
                shaft_start_ring + index,
                shaft_start_ring + next,
                shaft_start_center,
            ]);
        } else {
            triangles.push([
                shaft_start_center,
                shaft_start_ring + next,
                shaft_start_ring + index,
            ]);
        }
        triangles.push([
            shaft_start_ring + index,
            shaft_start_ring + next,
            shaft_joint_ring + next,
        ]);
        triangles.push([
            shaft_start_ring + index,
            shaft_joint_ring + next,
            shaft_joint_ring + index,
        ]);
        let mut shoulder_a = [
            shaft_joint_ring + index,
            head_joint_ring + next,
            head_joint_ring + index,
        ];
        let mut shoulder_b = [
            shaft_joint_ring + index,
            shaft_joint_ring + next,
            head_joint_ring + next,
        ];
        if shoulder_faces_positive {
            shoulder_a.swap(1, 2);
            shoulder_b.swap(1, 2);
        }
        triangles.push(shoulder_a);
        triangles.push(shoulder_b);
        if mirrored {
            triangles.push([tip_index, head_joint_ring + index, head_joint_ring + next]);
        } else {
            triangles.push([head_joint_ring + index, tip_index, head_joint_ring + next]);
        }
    }
    let interior = shaft_start.clone() + (shaft_end - shaft_start) * ratio(1, 2);
    for triangle in &mut triangles {
        let [a, b, c] = triangle.map(|index| &positions[index]);
        let normal = (b - a).cross(&(c - a));
        let outward = a.to_vector() + b.to_vector() + c.to_vector()
            - interior.to_vector() * Real::from(3_u8);
        let orientation = normal.dot(&outward);
        let faces_inward = match primitive_sign(&orientation, "arrow face orientation")? {
            RealSign::Negative => true,
            RealSign::Positive => false,
            RealSign::Zero => {
                return Err(ValidationError::UnsupportedPrimitive {
                    reason: "zero arrow face orientation",
                });
            },
        };
        if faces_inward {
            triangle.swap(1, 2);
        }
    }
    let mut edge_uses = std::collections::HashMap::<(usize, usize), Vec<(usize, bool)>>::new();
    for (triangle_index, triangle) in triangles.iter().enumerate() {
        for (a, b) in [
            (triangle[0], triangle[1]),
            (triangle[1], triangle[2]),
            (triangle[2], triangle[0]),
        ] {
            edge_uses
                .entry((a.min(b), a.max(b)))
                .or_default()
                .push((triangle_index, a < b));
        }
    }
    let mut adjacency = vec![Vec::<(usize, bool)>::new(); triangles.len()];
    for uses in edge_uses.values() {
        if let [(first, first_direction), (second, second_direction)] = uses.as_slice() {
            let toggle = first_direction == second_direction;
            adjacency[*first].push((*second, toggle));
            adjacency[*second].push((*first, toggle));
        }
    }
    let mut flips = vec![None; triangles.len()];
    for seed in 0..triangles.len() {
        if flips[seed].is_some() {
            continue;
        }
        flips[seed] = Some(false);
        let mut queue = std::collections::VecDeque::from([seed]);
        while let Some(current) = queue.pop_front() {
            for &(neighbor, toggle) in &adjacency[current] {
                let required = flips[current].expect("queued faces are oriented") ^ toggle;
                if flips[neighbor].is_none() {
                    flips[neighbor] = Some(required);
                    queue.push_back(neighbor);
                }
            }
        }
    }
    for (triangle, flip) in triangles.iter_mut().zip(flips) {
        if flip == Some(true) {
            triangle.swap(1, 2);
        }
    }
    let orientation_score = triangles.iter().fold(Real::zero(), |score, triangle| {
        let [a, b, c] = triangle.map(|index| &positions[index]);
        let normal = (b - a).cross(&(c - a));
        let outward = a.to_vector() + b.to_vector() + c.to_vector()
            - interior.to_vector() * Real::from(3_u8);
        score + normal.dot(&outward)
    });
    match primitive_sign(&orientation_score, "arrow orientation")? {
        RealSign::Negative => {
            for triangle in &mut triangles {
                triangle.swap(1, 2);
            }
        },
        RealSign::Positive => {},
        RealSign::Zero => {
            return Err(ValidationError::UnsupportedPrimitive {
                reason: "zero arrow orientation",
            });
        },
    }
    Ok(indexed(positions, triangles).with_inherited_construction(
        hypermesh::ConstructionEvidence::DECLARED_COORDINATES.with_sampling(),
    ))
}

/// Tessellated ring torus around the Z axis.
///
/// Major radius measures the tube-center circle; minor radius is the tube radius.
/// Both radii must be nonnegative and both sample counts at least three, with
/// primary capacity checks before an empty return for zero minor radius. For a
/// nonzero minor radius, strict predicates must prove `major_radius > minor_radius`;
/// horn/spindle cases are unsupported and an undecided comparison remains typed.
///
/// Nonempty output has `major_segments * minor_segments` vertices and twice as
/// many triangles on the periodic angular grid. Exact sample coordinates retain
/// their definitions, but the sampled mesh is not the analytic torus.
#[cfg(feature = "curve")]
pub fn torus(
    major_radius: impl IntoReal,
    minor_radius: impl IntoReal,
    major_segments: usize,
    minor_segments: usize,
) -> Result<TriangleMesh, ValidationError> {
    let major_radius = major_radius.into_real()?;
    let minor_radius = minor_radius.into_real()?;
    let parameters = PrimitiveParameters::Torus(
        major_radius.clone(),
        minor_radius.clone(),
        major_segments,
        minor_segments,
    );
    retained_primitive(parameters, || {
        torus_uncached(major_radius, minor_radius, major_segments, minor_segments)
    })
}

#[cfg(feature = "curve")]
/// Validate the ring-torus domain and emit a periodic major/minor angular grid.
/// Both sample counts, radius signs and primary capacities are checked before
/// accepting zero tube radius as empty. Each grid quad becomes two triangles;
/// nonempty output retains the sampling qualification.
fn torus_uncached(
    major_radius: Real,
    minor_radius: Real,
    major_segments: usize,
    minor_segments: usize,
) -> Result<TriangleMesh, ValidationError> {
    sample_minimum(major_segments, 3, "major_segments")?;
    sample_minimum(minor_segments, 3, "minor_segments")?;
    nonnegative(&major_radius, "major_radius")?;
    let minor_sign = nonnegative(&minor_radius, "minor_radius")?;
    let position_capacity = capacity::<Point3>(major_segments.checked_mul(minor_segments))?;
    let triangle_capacity = capacity::<[usize; 3]>(position_capacity.checked_mul(2))?;
    if minor_sign == RealSign::Zero {
        return Ok(empty());
    }
    if primitive_sign(
        &(&major_radius - &minor_radius),
        "torus major radius > minor radius",
    )? != RealSign::Positive
    {
        return Err(ValidationError::UnsupportedPrimitive {
            reason: "only ring tori (major_radius > minor_radius) are supported",
        });
    }
    let mut positions = reserved(position_capacity)?;
    let major = sampled_circle(major_segments)?;
    let minor = sampled_circle(minor_segments)?;
    for (major_sin, major_cos) in &major {
        for (minor_sin, minor_cos) in &minor {
            let radial = major_radius.clone() + minor_radius.clone() * minor_cos.clone();
            positions.push(Point3::new(
                radial.clone() * major_cos.clone(),
                radial * major_sin.clone(),
                minor_radius.clone() * minor_sin.clone(),
            ));
        }
    }
    let mut triangles = reserved(triangle_capacity)?;
    for major_index in 0..major_segments {
        let next_major = (major_index + 1) % major_segments;
        for minor_index in 0..minor_segments {
            let next_minor = (minor_index + 1) % minor_segments;
            let a = major_index * minor_segments + minor_index;
            let b = next_major * minor_segments + minor_index;
            let c = next_major * minor_segments + next_minor;
            let d = major_index * minor_segments + next_minor;
            triangles.push([a, b, c]);
            triangles.push([a, c, d]);
        }
    }
    Ok(indexed(positions, triangles).with_inherited_construction(
        hypermesh::ConstructionEvidence::DECLARED_COORDINATES.with_sampling(),
    ))
}

/// Extrudes a sampled teardrop from Z = 0 to the signed `height`.
///
/// The XY profile has its tip at the origin and a semicircular end of radius
/// `width / 2`, centered at `(0, length - width / 2)`. Requires positive width
/// and length, `length > width / 2`, at least two `shape_segments`, and nonzero
/// height. The semicircle is represented by chords with exact angular samples.
///
/// Profile construction runs before extrusion validation. Both stages use
/// `context`, propagate typed failures, and contribute to the returned predicate
/// receipt. That receipt does not bound the sampled profile's analytic error.
#[cfg(feature = "curve")]
pub fn teardrop_cylinder(
    width: Real,
    length: Real,
    height: Real,
    shape_segments: usize,
    context: crate::GeometryContext,
) -> Result<crate::GeometryOutcome<TriangleMesh>, ValidationError> {
    let decisions = crate::context::GeometryDecisions::new(context);
    let profile = decisions.consume_geometry(crate::curve::teardrop_with_context(
        width,
        length,
        shape_segments,
        context,
    )?);
    let mesh =
        decisions.consume_geometry(crate::curve::try_extrude(&profile, height, context)?);
    Ok(decisions.finish_mesh(mesh))
}

/// Extrudes a sampled involute gear from Z = 0 to the signed `thickness`.
///
/// Profile parameters follow [`crate::curve::involute_gear`], including its
/// positive-module, tooth-count, flank-resolution, pressure-angle and derived
/// tooth-width constraints. Thickness must be nonzero. Profile construction
/// precedes extrusion, and both stages contribute their local certainty under
/// `context`. Exact coordinates describe the sampled polygonal gear; no
/// analytic-fidelity error bound is supplied.
#[cfg(feature = "curve")]
pub fn spur_gear_involute(
    module: Real,
    teeth: usize,
    pressure_angle_degrees: Real,
    clearance: Real,
    backlash: Real,
    segments_per_flank: usize,
    thickness: Real,
    context: crate::GeometryContext,
) -> Result<crate::GeometryOutcome<TriangleMesh>, ValidationError> {
    let decisions = GeometryDecisions::new(context);
    let profile = decisions.consume_geometry(crate::curve::involute_gear_with_context(
        module,
        teeth,
        pressure_angle_degrees,
        clearance,
        backlash,
        segments_per_flank,
        context,
    )?);
    let mesh =
        decisions.consume_geometry(crate::curve::try_extrude(&profile, thickness, context)?);
    Ok(decisions.finish_mesh(mesh))
}

/// Extrudes a sampled cycloidal gear from Z = 0 to the signed `thickness`.
///
/// Profile parameters follow [`crate::curve::cycloidal_gear`], including its
/// positive-module/generating-radius, tooth-count, flank-resolution and
/// noncrossing-flank constraints. Thickness must be nonzero. Profile construction
/// precedes extrusion; the returned receipt combines both stages under `context`.
/// The modeled boundary is the sampled polygon, without an analytic error bound.
#[cfg(feature = "curve")]
pub fn spur_gear_cycloid(
    module: Real,
    teeth: usize,
    generating_radius: Real,
    clearance: Real,
    segments_per_flank: usize,
    thickness: Real,
    context: crate::GeometryContext,
) -> Result<crate::GeometryOutcome<TriangleMesh>, ValidationError> {
    let decisions = GeometryDecisions::new(context);
    let profile = decisions.consume_geometry(crate::curve::cycloidal_gear_with_context(
        module,
        teeth,
        generating_radius,
        clearance,
        segments_per_flank,
        context,
    )?);
    let mesh =
        decisions.consume_geometry(crate::curve::try_extrude(&profile, thickness, context)?);
    Ok(decisions.finish_mesh(mesh))
}

/// Twists a sampled involute gear through a sequence of triangulated sections.
///
/// Profile parameters follow [`crate::curve::involute_gear`]. Despite its name,
/// `helix_angle_degrees` is passed directly as the **total twist** about +Z,
/// without conversion from a tooth helix angle or pitch radius. Section `i`
/// lies at `thickness * i / slices` and is rotated by
/// `helix_angle_degrees * i / slices`; its XY scale remains one.
///
/// Requires nonzero signed thickness and at least one slice. Profile construction
/// runs first. [`crate::curve::extrude_twisted`] triangulates each section band
/// and checks closure, without certifying absence of self-intersection or
/// fidelity to an analytic helical surface. Both stages contribute certainty
/// under `context`, and their errors propagate unchanged.
#[cfg(feature = "curve")]
#[allow(clippy::too_many_arguments)]
pub fn helical_involute_gear(
    module: Real,
    teeth: usize,
    pressure_angle_degrees: Real,
    clearance: Real,
    backlash: Real,
    segments_per_flank: usize,
    thickness: Real,
    helix_angle_degrees: Real,
    slices: usize,
    context: crate::GeometryContext,
) -> Result<crate::GeometryOutcome<TriangleMesh>, ValidationError> {
    let decisions = GeometryDecisions::new(context);
    let region = decisions.consume_geometry(crate::curve::involute_gear_with_context(
        module,
        teeth,
        pressure_angle_degrees,
        clearance,
        backlash,
        segments_per_flank,
        context,
    )?);
    let mesh = decisions.consume_geometry(crate::curve::extrude_twisted(
        &region,
        thickness,
        helix_angle_degrees,
        [Real::one(), Real::one()],
        slices,
        context,
    )?);
    Ok(decisions.finish_mesh(mesh))
}

/// Builds native triangle geometry from simple planar polygon index rows.
///
/// Faces retain their authored winding and may form an open surface. A repeated
/// closing coordinate at a distinct index is accepted; repeating an index in
/// one face is invalid. Crossed or self-touching faces are rejected. Each face
/// must have at least three indices and a nondegenerate planar support.
/// This does not validate the topology of the complete collection of faces.
///
/// Uses [`GeometryContext::STRICT`] and returns the mesh without a separate
/// predicate receipt; see [`polyhedron_with_context`] for explicit policy.
pub fn polyhedron(
    points: &[[Real; 3]],
    faces: &[&[usize]],
) -> Result<TriangleMesh, ValidationError> {
    polyhedron_with_context(points, faces, GeometryContext::STRICT)
        .map(GeometryOutcome::into_value)
}

/// Triangulates polyhedron faces with the selected policy and aggregate certainty.
///
/// Checks face lengths, distinct indices, bounds, planarity and simple-ring
/// triangulation in that order for each face. Coordinate projection drops a
/// nonzero normal component without normalizing the support vectors. Approximate
/// terminal consumption is retained in the receipt and mesh construction evidence.
///
/// All supplied positions are retained, including unused rows. No faces yields
/// a position-only mesh when `points` is nonempty; only two empty inputs produce
/// canonical empty geometry. Admission of individual faces does not certify a
/// closed or embedded solid, nor validate unused coordinates.
pub fn polyhedron_with_context(
    points: &[[Real; 3]],
    faces: &[&[usize]],
    context: GeometryContext,
) -> Result<GeometryOutcome<TriangleMesh>, ValidationError> {
    let decisions = GeometryDecisions::new(context);
    let mut positions = reserved(points.len())?;
    positions.extend(
        points
            .iter()
            .map(|[x, y, z]| Point3::new(x.clone(), y.clone(), z.clone())),
    );
    let mut triangles = Vec::new();
    for face in faces {
        if face.len() < 3
            || face
                .iter()
                .enumerate()
                .any(|(index, value)| face[index + 1..].contains(value))
        {
            return Err(ValidationError::InvalidArguments);
        }
        for &index in *face {
            if index >= positions.len() {
                return Err(ValidationError::IndexOutOfRangeWithLen {
                    index,
                    len: positions.len(),
                });
            }
        }
        let mut points = reserved(face.len())?;
        points.extend(face.iter().map(|&index| &positions[index]));
        let (ring, _) = triangulate_planar_ring(&points, &decisions)?;
        reserve_additional(&mut triangles, ring.triangles.len() / 3)?;
        triangles.extend(ring.triangles.as_chunks::<3>().0.iter().map(|triangle| {
            Triangle::new(face[triangle[0]], face[triangle[1]], face[triangle[2]])
        }));
    }
    Ok(decisions.finish_mesh(TriangleMesh::from_construction(
        positions,
        triangles,
        hypermesh::ConstructionEvidence::DECLARED_COORDINATES,
    )))
}

/// Projects and triangulates one planar ring, retaining each predicate receipt.
///
/// The returned unnormalized normal is the support-triple cross product, negated
/// when the projected ring winds negatively, so it follows the whole boundary's
/// orientation. Triangle indices refer to the original point rows. Requires at
/// least three input points; projection and Hypertri enforce support, planarity
/// and simple-ring constraints, with typed failures propagated.
fn triangulate_planar_ring(
    points: &[&Point3],
    decisions: &GeometryDecisions,
) -> Result<(hypertri::SimpleRingTriangulation, Vector3), ValidationError> {
    let (projected, normal) = project_planar_ring(points, decisions)?;
    let ring = decisions.consume_triangulation(hypertri::triangulate_simple_ring(
        &decisions.triangulation_context(),
        &projected,
    )?);
    // Projection aligns its positive orientation with the support triple.
    // A concave ring's whole boundary can have the opposite winding.
    let normal = if ring.winding == hypertri::Sign::Negative {
        -normal
    } else {
        normal
    };
    Ok((ring, normal))
}

/// Selects the coordinate to drop when projecting a plane with normal `normal`
/// onto the other two coordinates, with the sign of that normal component.
///
/// The projection is one-to-one exactly when the dropped component is nonzero,
/// so any component the policy classifies as nonzero is sufficient; no comparison of
/// magnitudes or normalization is needed. Components are tried in axis order,
/// and an undecided component does not block a later component's classification.
/// `Ok(None)` means every component was classified as zero. When none is
/// classified nonzero and some are undecided, the last error is returned.
/// Approximate classifications remain qualified through `decisions`; they do
/// not establish the mathematical projection condition by proof.
pub(crate) fn certified_projection_axis(
    normal: &[Real; 3],
    predicate: &'static str,
    decisions: &GeometryDecisions,
) -> Result<Option<(usize, RealSign)>, ValidationError> {
    let mut blocker = None;
    for (axis, value) in normal.iter().enumerate() {
        match decisions.sign(value, predicate) {
            Ok(RealSign::Zero) => {},
            Ok(sign) => return Ok(Some((axis, sign))),
            Err(error) => blocker = Some(error),
        }
    }
    blocker.map_or(Ok(None), Err)
}

/// Finds a planar support and projects onto an oriented coordinate plane.
///
/// Requires at least three points. Searches pairs with the first point for a
/// nondegenerate support, deferring failed decisions while a later pair may
/// succeed. If none succeeds, returns the last blocker or `InvalidArguments`.
/// Every point must then classify as coplanar under the supplied policy.
///
/// Drops the first normal component classified nonzero, using cyclic coordinate
/// order and negating the second coordinate for a negative component. The
/// returned support normal is unnormalized. Avoiding normalization removes
/// unnecessary square roots and strict scalar guards; simple-ring validation
/// remains the caller's responsibility. Consumed approximate decisions remain
/// recorded in `decisions`.
fn project_planar_ring(
    points: &[&Point3],
    decisions: &GeometryDecisions,
) -> Result<(Vec<hypertri::Point2>, Vector3), ValidationError> {
    let origin = points[0];
    let mut normal = None;
    let mut blocker = None;
    'support: for left in 1..points.len() - 1 {
        for right in left + 1..points.len() {
            match hypermesh::Plane::points_are_nondegenerate(
                decisions.mesh_context(),
                origin,
                points[left],
                points[right],
            ) {
                Ok(outcome) => {
                    if decisions.consume_mesh(outcome) {
                        normal =
                            Some((points[left] - origin).cross(&(points[right] - origin)));
                        break 'support;
                    }
                },
                Err(error) => blocker = Some(ValidationError::Mesh(error)),
            }
        }
    }
    let normal = normal.ok_or_else(|| blocker.unwrap_or(ValidationError::InvalidArguments))?;
    for point in points {
        if decisions.sign(&normal.dot(&(*point - origin)), "ring planarity")? != RealSign::Zero
        {
            return Err(ValidationError::InvalidArguments);
        }
    }
    let (axis, sign) =
        certified_projection_axis(&normal.0, "ring projection normal", decisions)?
            .ok_or(ValidationError::InvalidArguments)?;
    let mut projected = reserved(points.len())?;
    projected.extend(points.iter().map(|point| {
        let (u, v) = match axis {
            0 => (point.y.clone(), point.z.clone()),
            1 => (point.z.clone(), point.x.clone()),
            _ => (point.x.clone(), point.y.clone()),
        };
        hypertri::Point2::new(u, if sign == RealSign::Negative { -v } else { v })
    }));
    Ok((projected, normal))
}

/// Computes one regularized Boolean under [`GeometryContext::STRICT`].
///
/// Use [`boolean_with_context`] to select a predicate policy and retain the
/// operation's aggregate certainty.
pub fn boolean(
    left: &TriangleMesh,
    right: &TriangleMesh,
    operation: BooleanOp,
) -> HypermeshResult<TriangleMesh> {
    boolean_with_context(left, right, operation, GeometryContext::STRICT)
        .map(GeometryOutcome::into_value)
}

/// Computes one regularized Boolean with the selected predicate policy.
///
/// The context applies to input validation, the Boolean operation, and output
/// certification. The returned certainty records whether any predicate consumed
/// the approximate 512-bit terminal; choosing an approximate context does not
/// by itself make a certified result approximate.
///
/// Canonical empty geometry (no positions and no triangles) is a valid operand.
/// The other operand is still validated and regularized by Hypermesh, including
/// when the requested set is empty. A mesh missing only positions or only
/// triangles is not canonical empty geometry and remains a typed input error.
/// Two canonical empties return empty geometry without calling the kernel.
///
/// Input construction qualifications are combined even when the result is empty;
/// they remain separate from the operation-local predicate receipt. For one empty
/// operand, input-specific kernel errors retain the original left/right index.
pub fn boolean_with_context(
    left: &TriangleMesh,
    right: &TriangleMesh,
    operation: BooleanOp,
    context: GeometryContext,
) -> HypermeshResult<GeometryOutcome<TriangleMesh>> {
    let decisions = GeometryDecisions::new(context);
    decisions.record_construction(
        left.construction_evidence()
            .combine(right.construction_evidence()),
    );
    let left_empty = left.positions.is_empty() && left.triangles.is_empty();
    let right_empty = right.positions.is_empty() && right.triangles.is_empty();
    let outcome = match (left_empty, right_empty) {
        (true, true) => return Ok(decisions.finish_mesh(empty())),
        (false, false) => hypermesh::boolean(
            decisions.mesh_context(),
            &[left.as_ref(), right.as_ref()],
            BooleanProgram::Operation(operation),
        )?,
        _ => {
            // Bridge the kernel's nonempty-input contract with its own truth
            // program. Returning the operand directly would skip validation
            // and leave repeated/canceling PWN boundaries unregularized.
            let (operand, mesh_index, winding) = if left_empty {
                (right, 1, [0, 1])
            } else {
                (left, 0, [1, 0])
            };
            let node = if operation.contains(&winding) {
                BooleanExpression::Operand(0)
            } else {
                BooleanExpression::False
            };
            hypermesh::boolean(
                decisions.mesh_context(),
                &[operand.as_ref()],
                BooleanProgram::Expressions {
                    nodes: &[node],
                    roots: &[0],
                },
            )
            .map_err(|error| match error {
                HypermeshError::EmptyMesh { .. } => HypermeshError::EmptyMesh { mesh_index },
                HypermeshError::DegenerateTriangle { triangle_index, .. } => {
                    HypermeshError::DegenerateTriangle {
                        mesh_index,
                        triangle_index,
                    }
                },
                HypermeshError::OpenInput { boundary_edges, .. } => {
                    HypermeshError::OpenInput {
                        mesh_index,
                        boundary_edges,
                    }
                },
                HypermeshError::NonPwnInput {
                    unbalanced_edges, ..
                } => HypermeshError::NonPwnInput {
                    mesh_index,
                    unbalanced_edges,
                },
                other => other,
            })?
        },
    };
    let batch = decisions.consume_mesh(outcome);
    let mesh = TriangleMesh::try_from(batch)?;
    Ok(decisions.finish_mesh(mesh))
}

/// Applies a nonsingular homogeneous transform under [`GeometryContext::STRICT`].
///
/// Uses [`transform_with_context`]'s finite-triangle and orientation rules,
/// returning the mesh without a separate predicate receipt. Source construction
/// qualifications remain attached to the mesh.
pub fn transform(
    mesh: &TriangleMesh,
    matrix: &Matrix4,
) -> Result<TriangleMesh, ValidationError> {
    transform_with_context(mesh, matrix, GeometryContext::STRICT)
        .map(GeometryOutcome::into_value)
}

/// Applies a nonsingular homogeneous transform with policy-qualified orientation.
///
/// Classifies the determinant before processing the mesh, rejecting zero even
/// for empty input. A negative determinant reverses every transformed triangle's
/// winding. The native transform validates indices and requires a nonzero
/// homogeneous scale at every position, with the same sign at all vertices of
/// each triangle. Separate components may have opposite scale signs. A point at
/// infinity or triangle crossing infinity is a typed unbounded result.
///
/// Preserves source construction qualifications and records local predicate
/// certainty. This does not certify source closure, manifoldness or embedding.
pub fn transform_with_context(
    mesh: &TriangleMesh,
    matrix: &Matrix4,
    context: GeometryContext,
) -> Result<GeometryOutcome<TriangleMesh>, ValidationError> {
    let decisions = GeometryDecisions::new(context);
    let orientation = decisions.sign(&matrix.determinant(), "transform determinant")?;
    if orientation == RealSign::Zero {
        return Err(ValidationError::InvalidArguments);
    }
    let transformed = try_transform_with_known_orientation(
        mesh,
        matrix,
        orientation == RealSign::Negative,
        &decisions,
    )?;
    Ok(decisions.finish_mesh(transformed))
}

/// Transforms through Hypermesh, retaining its receipt and optionally reversing winding.
///
/// Callers establish nonsingularity and the orientation sign (or a construction
/// identity such as reflection) before calling. This helper does not test the
/// determinant; native index and projective-finiteness checks still run. Winding
/// reversal preserves the transformed mesh's construction evidence.
fn try_transform_with_known_orientation(
    mesh: &TriangleMesh,
    matrix: &Matrix4,
    reverse_winding: bool,
    decisions: &GeometryDecisions,
) -> Result<TriangleMesh, ValidationError> {
    let transformed =
        decisions.consume_mesh(mesh.try_transformed(decisions.mesh_context(), matrix)?);
    Ok(if reverse_winding {
        transformed.reversed_winding()
    } else {
        transformed
    })
}

/// Rotates by Euler angles in degrees under [`GeometryContext::STRICT`].
///
/// Applies X, then Y, then Z rotation, equivalently `Rz * Ry * Rx` to column
/// vectors. Inputs use exact [`IntoReal`] conversion; coordinates are not rounded
/// to floating point. See [`rotate_with_context`] for the receipt-bearing form.
pub fn rotate(
    mesh: &TriangleMesh,
    x: impl IntoReal,
    y: impl IntoReal,
    z: impl IntoReal,
) -> Result<TriangleMesh, ValidationError> {
    let x = x.into_real()?;
    let y = y.into_real()?;
    let z = z.into_real()?;
    rotate_with_context(mesh, x, y, z, GeometryContext::STRICT)
        .map(GeometryOutcome::into_value)
}

/// Applies the native `Rz * Ry * Rx` Euler rotation in degrees with a receipt.
///
/// Hypermesh constructs the rotation from exact sine/cosine expressions and
/// validates indices through its transform path. The known rotation identity
/// avoids a separate determinant classification. Construction qualifications
/// survive the operation; the receipt records only its consumed predicates.
pub fn rotate_with_context(
    mesh: &TriangleMesh,
    x: Real,
    y: Real,
    z: Real,
    context: GeometryContext,
) -> Result<GeometryOutcome<TriangleMesh>, ValidationError> {
    let decisions = GeometryDecisions::new(context);
    let rotated = decisions.consume_mesh(mesh.try_rotated_xyz_degrees(
        decisions.mesh_context(),
        x,
        y,
        z,
    )?);
    Ok(decisions.finish_mesh(rotated))
}

/// Scales about the origin along each axis under [`GeometryContext::STRICT`].
///
/// Inputs use exact [`IntoReal`] conversion. All factors must be nonzero;
/// negative factors are allowed, with winding corrected for an odd number of
/// reflections. See [`scale_with_context`] for explicit policy and certainty.
pub fn scale(
    mesh: &TriangleMesh,
    x: impl IntoReal,
    y: impl IntoReal,
    z: impl IntoReal,
) -> Result<TriangleMesh, ValidationError> {
    let x = x.into_real()?;
    let y = y.into_real()?;
    let z = z.into_real()?;
    scale_with_context(mesh, x, y, z, GeometryContext::STRICT).map(GeometryOutcome::into_value)
}

/// Scales with the selected policy, rejecting collapsed axes and retaining certainty.
///
/// Classifies all three factors in X/Y/Z order before inspecting the mesh,
/// including for empty input. A zero factor returns `InvalidArguments`; an
/// unresolved classification remains an error. An odd number of negative factors
/// reverses triangle winding. Native index checks and inherited construction
/// qualifications are retained through the transform.
pub fn scale_with_context(
    mesh: &TriangleMesh,
    x: Real,
    y: Real,
    z: Real,
    context: GeometryContext,
) -> Result<GeometryOutcome<TriangleMesh>, ValidationError> {
    let decisions = GeometryDecisions::new(context);
    let signs = [&x, &y, &z]
        .map(|value| decisions.sign(value, "scale axis"))
        .into_iter()
        .collect::<Result<Vec<_>, _>>()?;
    if signs.contains(&RealSign::Zero) {
        return Err(ValidationError::InvalidArguments);
    }
    let reverse_winding = signs
        .iter()
        .filter(|sign| **sign == RealSign::Negative)
        .count()
        % 2
        == 1;
    let scaled = try_transform_with_known_orientation(
        mesh,
        &Matrix4::affine_nonuniform_scale([x, y, z]),
        reverse_winding,
        &decisions,
    )?;
    Ok(decisions.finish_mesh(scaled))
}

/// Reflects across a plane under [`GeometryContext::STRICT`], correcting winding.
///
/// The plane need not have a unit normal. Invalid or undecidable plane geometry
/// returns an error, including for empty input. See [`mirror_with_context`] for
/// the explicit policy and predicate receipt.
pub fn mirror(mesh: &TriangleMesh, plane: &Plane) -> Result<TriangleMesh, ValidationError> {
    mirror_with_context(mesh, plane, GeometryContext::STRICT).map(GeometryOutcome::into_value)
}

/// Reflects across a plane with the selected policy and aggregate certainty.
///
/// For `n · x + d = 0`, uses Hypermesh's reflection
/// `x - 2 (n · x + d) n / (n · n)`, then reverses every triangle. The nonzero
/// normal requirement is checked before transforming the mesh. Plane and
/// transform receipts are combined; source construction qualifications persist.
pub fn mirror_with_context(
    mesh: &TriangleMesh,
    plane: &Plane,
    context: GeometryContext,
) -> Result<GeometryOutcome<TriangleMesh>, ValidationError> {
    let decisions = GeometryDecisions::new(context);
    let matrix = decisions.consume_mesh(plane.reflection_matrix(decisions.mesh_context())?);
    // A valid plane reflection always reverses orientation.
    let mirrored = try_transform_with_known_orientation(mesh, &matrix, true, &decisions)?;
    Ok(decisions.finish_mesh(mirrored))
}

/// Splits each triangle into four per level using exact edge midpoints.
///
/// Adjacent triangles with the same undirected index edge share its midpoint;
/// coincident edges with different indices are not welded. Winding and inherited
/// construction evidence are retained. This refines the existing piecewise
/// planar surface without smoothing it or validating its embedding.
///
/// All indices must refer to original positions. Native subdivision checks
/// final triangle storage before splitting and reports scalar and working
/// buffer reservation failures. It has no total-work or byte budget.
pub fn subdivide(
    mesh: &TriangleMesh,
    levels: NonZeroU32,
) -> hypermesh::HypermeshResult<TriangleMesh> {
    mesh.subdivide_triangles(levels)
}

/// Clones native geometry without rebuilding or changing its coordinates.
///
/// Hyperreal owns coordinate normalization; native meshes have no authored face
/// normals or duplicated polygon planes to renormalize here. This compatibility
/// operation performs no additional simplification or topology validation.
pub fn renormalized(mesh: &TriangleMesh) -> TriangleMesh {
    // Native geometry does not store authored face normals or duplicated
    // polygon planes. Hyperreal coordinates normalize themselves, so there is
    // no mesh-side state to rebuild.
    mesh.clone()
}

/// Promotes the mesh's lossy finite binary64 projection back into exact scalars.
///
/// The new exact coordinates denote the projected binary values, which can
/// differ from the source coordinates. Inherited construction evidence is retained
/// and marked with coordinate projection. Triangle indices are copied without
/// revalidation; no topology-preservation or approximation-error bound is given.
/// Returns `None` if a coordinate has no finite projection or cannot be promoted.
pub fn materialize_finite(mesh: &TriangleMesh) -> Option<TriangleMesh> {
    mesh.materialize_finite()
}

/// Checks that every indexed edge occurs once in each direction.
///
/// Returns false for no triangles, out-of-range indices, repeated indices within
/// a triangle, or incorrect edge pairing. Uses indices alone: coincident points
/// are not welded, geometric degeneracy and intersections are not tested, and
/// vertex links are not checked. A true result is an edge-pairing check, not a
/// complete geometric or topological manifold certificate.
/// This legacy function allocates its edge table infallibly. For typed index
/// and reservation failures use [`TriangleMesh::has_paired_indexed_edges`].
#[deprecated(
    since = "0.23.0",
    note = "use TriangleMesh::has_paired_indexed_edges and handle index and storage errors"
)]
#[expect(
    deprecated,
    reason = "preserve the Boolean API for one migration release"
)]
pub fn is_closed_manifold(mesh: &TriangleMesh) -> bool {
    mesh.is_closed_manifold()
}

/// Reverses every triangle's winding while retaining positions and construction evidence.
///
/// Shares the immutable position buffer and creates reversed index rows. No
/// validation or Boolean regularization is performed; this is not construction
/// of the unbounded set complement of a solid.
pub fn inverse(mesh: &TriangleMesh) -> TriangleMesh {
    mesh.reversed_winding()
}

/// Optional inputs of the feature-gated sampled-field constructors:
/// `sdf_with_context`, `sdf_expr_with_context` and `metaballs_with_context`.
///
/// The predicate policy is not an option: it is always passed explicitly.
#[cfg(any(feature = "sdf", feature = "metaballs"))]
#[derive(Clone, Copy, Debug, Default, Eq, Hash, PartialEq)]
#[non_exhaustive]
pub struct SampleOptions {
    /// Collect sample statistics, off by default. Adds a sign classification per
    /// sample and minimum/maximum comparisons after the first, under the selected
    /// policy. These can fail or consume additional approximate certainty.
    /// Expression diagnostics also collect a separate strict-sign lossy preview.
    pub diagnostics: bool,
}

#[cfg(any(feature = "sdf", feature = "metaballs"))]
impl SampleOptions {
    /// Options that request diagnostics.
    pub const fn with_diagnostics() -> Self {
        Self { diagnostics: true }
    }

    /// Attach the supplied report only when requested, leaving the mesh unchanged.
    /// Collection is controlled upstream; this helper only retains or drops data.
    fn retain<D>(self, (mesh, diagnostics): (TriangleMesh, D)) -> SampledMesh<D> {
        SampledMesh {
            mesh,
            diagnostics: self.diagnostics.then_some(diagnostics),
        }
    }
}

/// A sampled mesh with the diagnostics its [`SampleOptions`] requested.
///
/// Sampler constructors honor the requested presence of diagnostics. Public
/// fields may be authored independently; this carrier does not validate a
/// report against its mesh or certify fidelity to a continuous field.
#[cfg(any(feature = "sdf", feature = "metaballs"))]
#[derive(Clone, Debug, PartialEq)]
pub struct SampledMesh<D> {
    /// Native-coordinate sampled proposal, retaining its construction qualifications.
    pub mesh: TriangleMesh,
    /// Sampler-produced results use `Some` exactly when diagnostics were requested.
    pub diagnostics: Option<D>,
}

/// Samples inverse-square metaballs through the native exact-coordinate sampler.
///
/// This uses the continuous normalized field `(iso-I)/(iso+I)`, extended to -1
/// at centers, with I the sum of exact inverse-square influences. Numerical
/// certainty concerns the sampled proposal, not its fidelity to the analytic
/// field. Radii and iso must be positive, padding nonnegative, and each grid
/// dimension at least two. Invalid or undecided input and sampling failures are
/// typed errors; an empty source list succeeds only after parameter validation.
/// Uses [`GeometryContext::STRICT`] without diagnostics or a separate receipt;
/// mesh construction qualifications remain. See [`metaballs_with_context`].
#[cfg(feature = "metaballs")]
pub fn metaballs(
    balls: &[MetaBall],
    resolution: (usize, usize, usize),
    iso_value: impl IntoReal,
    padding: impl IntoReal,
) -> Result<TriangleMesh, ValidationError> {
    let iso_value = iso_value.into_real()?;
    let padding = padding.into_real()?;
    metaballs_with_context(
        balls,
        resolution,
        iso_value,
        padding,
        GeometryContext::STRICT,
        SampleOptions::default(),
    )
    .map(|outcome| outcome.value.mesh)
}

/// Samples metaballs with the selected meshing policy, retaining local certainty.
/// Native field construction and its conservative bounds remain strict.
/// Diagnostics are collected only when `options` requests them.
///
/// A nonempty field adds one sample beyond each side of its conservative bounds,
/// so the actual resolution is the requested tuple plus two per axis. Both grid
/// counts are checked before the empty-source shortcut. Empty-source diagnostics
/// retain the requested dimensions with zero samples. Evaluation failures carry
/// bordered grid indices and their native cause. The sampled mesh retains
/// sampling provenance without a continuous-field topology certificate.
#[cfg(feature = "metaballs")]
pub fn metaballs_with_context(
    balls: &[MetaBall],
    resolution: (usize, usize, usize),
    iso_value: Real,
    padding: Real,
    context: GeometryContext,
    options: SampleOptions,
) -> Result<GeometryOutcome<SampledMesh<MetaballDiagnostics>>, ValidationError> {
    crate::implicit::metaballs::sample(
        balls,
        resolution,
        iso_value,
        padding,
        options.diagnostics,
        context,
    )
    .map(|outcome| outcome.map(|sampled| options.retain(sampled)))
}

/// Samples an exact scalar field with native-real Surface Nets.
///
/// Coordinates remain [`Real`] throughout construction. The regular sample
/// grid still defines proposal topology; this is not a continuous-field
/// topology certificate. Each grid dimension must be at least two. Invalid
/// dimensions, undecided predicates, capacity failures and extraction errors
/// return `Err`; successful empty geometry remains `Ok`.
///
/// Samples `field(point) - iso_value` on the inclusive axis-aligned grid from
/// `min` to `max`, using strict predicates and no diagnostics. Values below zero
/// are inside; zero follows the nonnegative ownership rule. The boundary is not
/// capped, and field values need not be metric distances. Bounds are not reordered
/// or prevalidated for positive extent. See [`sdf_with_context`] for a receipt.
#[cfg(feature = "sdf")]
pub fn sdf(
    field: impl Fn(&Point3) -> Real,
    resolution: (usize, usize, usize),
    min: Point3,
    max: Point3,
    iso_value: impl IntoReal,
) -> Result<TriangleMesh, ValidationError> {
    let iso_value = iso_value.into_real()?;
    sdf_with_context(
        field,
        resolution,
        min,
        max,
        iso_value,
        GeometryContext::STRICT,
        SampleOptions::default(),
    )
    .map(|outcome| outcome.value.mesh)
}

/// Samples a Hypersdf expression with native-real Surface Nets.
///
/// Coordinates remain [`Real`] throughout construction. The regular sample
/// grid still defines proposal topology; this is not a continuous-field
/// topology certificate. Each grid dimension must be at least two. Invalid
/// dimensions, undecided predicates, capacity failures and extraction errors
/// return `Err`; successful empty geometry remains `Ok`.
/// Uses [`GeometryContext::STRICT`] without diagnostics. The inclusive grid,
/// iso shift, uncapped boundary and bounds rules match [`sdf`]. Expression
/// evaluation errors retain sample indices and their Hypersdf cause.
#[cfg(feature = "sdf")]
pub fn sdf_expr(
    expression: hypersdf::SdfExpr,
    resolution: (usize, usize, usize),
    min: Point3,
    max: Point3,
    iso_value: impl IntoReal,
) -> Result<TriangleMesh, ValidationError> {
    let iso_value = iso_value.into_real()?;
    sdf_expr_with_context(
        expression,
        resolution,
        min,
        max,
        iso_value,
        GeometryContext::STRICT,
        SampleOptions::default(),
    )
    .map(|outcome| outcome.value.mesh)
}

/// Samples and meshes a scalar field with the selected policy, retaining errors and certainty.
/// As with [`sdf`], numerical certainty covers decisions on the sampled proposal,
/// without certifying its fidelity to the continuous field.
/// Diagnostics are collected only when `options` requests them.
///
/// Validates dimensions before calling `field` once per point in X-fast, then Y,
/// then Z order. The callback supplies native values; no metric property is
/// assumed. The complete grid is sampled before extraction. Diagnostic signs
/// refer to `field - iso_value`, while extrema refer to unshifted field values.
/// Both use `context` and contribute to local certainty. No Hypersdf preview is
/// generated for callbacks. Reported errors return no partial mesh or diagnostics.
/// Descending bounds reverse sampling along the corresponding axes. For a
/// nonsingular grid, world-space face winding still points out of the negative
/// sampled region. A collapsed axis can yield degenerate geometry. A crossing
/// selected by an approximate sample sign still requires a certified parameter
/// on the closed grid edge. Exterior and unresolved parameters fail extraction.
#[cfg(feature = "sdf")]
pub fn sdf_with_context(
    field: impl Fn(&Point3) -> Real,
    resolution: (usize, usize, usize),
    min: Point3,
    max: Point3,
    iso_value: Real,
    context: GeometryContext,
    options: SampleOptions,
) -> Result<GeometryOutcome<SampledMesh<SdfDiagnostics>>, ValidationError> {
    crate::implicit::sdf::sample_with_context(
        |point| Ok(field(point)),
        resolution,
        min,
        max,
        iso_value,
        options.diagnostics,
        context,
    )
    .map(|outcome| outcome.map(|sampled| options.retain(sampled)))
}

/// Samples a Hypersdf expression and meshes its scalar values with the selected policy.
/// Expression domain and branch checks remain strict even when meshing permits
/// approximate predicates. Evaluation errors retain their cause and sample index.
/// Requested diagnostics include a lossy expression preview whose sign counts
/// require strict proofs even under an approximate meshing policy. The main
/// diagnostic sign counts and unshifted extrema use `context`; they may consume
/// approximate certainty. Unknown strict signs remain explicit in the preview.
/// Grid placement, extraction and uncapped boundaries follow [`sdf_with_context`].
#[cfg(feature = "sdf")]
pub fn sdf_expr_with_context(
    expression: hypersdf::SdfExpr,
    resolution: (usize, usize, usize),
    min: Point3,
    max: Point3,
    iso_value: Real,
    context: GeometryContext,
    options: SampleOptions,
) -> Result<GeometryOutcome<SampledMesh<SdfDiagnostics>>, ValidationError> {
    crate::implicit::sdf::sample_expr_with_context(
        expression,
        resolution,
        min,
        max,
        iso_value,
        options.diagnostics,
        context,
    )
    .map(|outcome| outcome.map(|sampled| options.retain(sampled)))
}

/// Samples a gyroid field-value band clipped to the axis-aligned bounds of `bounds`.
///
/// The field is `sin x cos y + sin y cos z + sin z cos x` after multiplying model
/// coordinates by `2π / scale`. Thus `scale` is a positive spatial period.
/// `wall_thickness` is the nonnegative width of the interval about `iso_value`
/// in field-value units, not a Euclidean wall distance.
///
/// Uses strict bounds/predicates and tetrahedral interpolation of the band clipped
/// to the box. For each axis, samples `resolution + 2` points at spacing
/// `box_span / resolution`, starting half a step outside. Requires resolution >= 2
/// and checked count arithmetic. Source triangles are not used as a clipping solid.
/// Missing bounds or zero thickness returns empty after parameter validation.
/// Sampling provenance remains; no continuous-field fidelity or closure certificate
/// is established by this constructor.
#[cfg(feature = "sdf")]
pub fn gyroid_solid(
    bounds: &TriangleMesh,
    resolution: usize,
    scale: impl IntoReal,
    iso_value: impl IntoReal,
    wall_thickness: impl IntoReal,
) -> Result<TriangleMesh, ValidationError> {
    let scale = scale.into_real()?;
    let iso_value = iso_value.into_real()?;
    let wall_thickness = wall_thickness.into_real()?;
    crate::implicit::tpms::gyroid_solid(
        bounding_box(bounds)?.as_ref(),
        resolution,
        scale,
        iso_value,
        wall_thickness,
    )
}

/// Samples a Schwarz-P field-value band clipped to the source's axis-aligned box.
///
/// Uses `cos x + cos y + cos z` with coordinates scaled by `2π / scale`.
/// Period, field-value thickness, strict validation, bordered grid, empty results
/// and sampling qualifications follow [`gyroid_solid`]. The source mesh supplies
/// bounds rather than a Boolean clipping operand.
#[cfg(feature = "sdf")]
pub fn schwarz_p_solid(
    bounds: &TriangleMesh,
    resolution: usize,
    scale: impl IntoReal,
    iso_value: impl IntoReal,
    wall_thickness: impl IntoReal,
) -> Result<TriangleMesh, ValidationError> {
    let scale = scale.into_real()?;
    let iso_value = iso_value.into_real()?;
    let wall_thickness = wall_thickness.into_real()?;
    crate::implicit::tpms::schwarz_p_solid(
        bounding_box(bounds)?.as_ref(),
        resolution,
        scale,
        iso_value,
        wall_thickness,
    )
}

/// Samples a Schwarz-D field-value band clipped to the source's axis-aligned box.
///
/// Uses `sin x sin y sin z + sin x cos y cos z + cos x sin y cos z
/// + cos x cos y sin z` with coordinates scaled by `2π / scale`.
/// Period, field-value thickness, strict validation, bordered grid, empty results
/// and sampling qualifications follow [`gyroid_solid`].
#[cfg(feature = "sdf")]
pub fn schwarz_d_solid(
    bounds: &TriangleMesh,
    resolution: usize,
    scale: impl IntoReal,
    iso_value: impl IntoReal,
    wall_thickness: impl IntoReal,
) -> Result<TriangleMesh, ValidationError> {
    let scale = scale.into_real()?;
    let iso_value = iso_value.into_real()?;
    let wall_thickness = wall_thickness.into_real()?;
    crate::implicit::tpms::schwarz_d_solid(
        bounding_box(bounds)?.as_ref(),
        resolution,
        scale,
        iso_value,
        wall_thickness,
    )
}

/// Samples the gyroid level surface at `iso_value` within the source's bounding box.
///
/// Uses [`gyroid_solid`]'s trigonometric field and positive spatial period `scale`.
/// Strict Surface Nets samples `resolution` points per axis including box endpoints;
/// requires resolution >= 2 and a u32-representable cube. Missing bounds returns
/// empty after validation. The grid boundary is uncapped and no source-solid
/// intersection, exact minimal-surface or continuous-field topology claim is made.
#[cfg(feature = "sdf")]
pub fn gyroid(
    bounds: &TriangleMesh,
    resolution: usize,
    scale: impl IntoReal,
    iso_value: impl IntoReal,
) -> Result<TriangleMesh, ValidationError> {
    let scale = scale.into_real()?;
    let iso_value = iso_value.into_real()?;
    crate::implicit::tpms::gyroid(bounding_box(bounds)?.as_ref(), resolution, scale, iso_value)
}

/// Samples the Schwarz-P field `cos x + cos y + cos z = iso_value`.
///
/// Coordinates are scaled by `2π / scale`. Uses [`gyroid`]'s strict period/grid
/// validation and uncapped Surface Nets sampling over the source's bounding box.
#[cfg(feature = "sdf")]
pub fn schwarz_p(
    bounds: &TriangleMesh,
    resolution: usize,
    scale: impl IntoReal,
    iso_value: impl IntoReal,
) -> Result<TriangleMesh, ValidationError> {
    let scale = scale.into_real()?;
    let iso_value = iso_value.into_real()?;
    crate::implicit::tpms::schwarz_p(
        bounding_box(bounds)?.as_ref(),
        resolution,
        scale,
        iso_value,
    )
}

/// Samples the Schwarz-D four-term trigonometric level field at `iso_value`.
///
/// The field is given in [`schwarz_d_solid`]. Uses [`gyroid`]'s positive period,
/// strict grid validation and uncapped Surface Nets over the source's bounding box.
#[cfg(feature = "sdf")]
pub fn schwarz_d(
    bounds: &TriangleMesh,
    resolution: usize,
    scale: impl IntoReal,
    iso_value: impl IntoReal,
) -> Result<TriangleMesh, ValidationError> {
    let scale = scale.into_real()?;
    let iso_value = iso_value.into_real()?;
    crate::implicit::tpms::schwarz_d(
        bounding_box(bounds)?.as_ref(),
        resolution,
        scale,
        iso_value,
    )
}

/// Selects axis-aligned bounds of all position rows under [`GeometryContext::STRICT`].
///
/// Includes unused positions and validates triangle indices first. No positions
/// yields `None` only after that validation. See [`bounding_box_with_context`] for
/// the receipt-bearing form; no closure or continuous-source fidelity is inferred.
pub fn bounding_box(mesh: &TriangleMesh) -> Result<Option<Aabb>, ValidationError> {
    bounding_box_with_context(mesh, GeometryContext::STRICT).map(GeometryOutcome::into_value)
}

/// Returns bounds with the selected policy and aggregate certainty.
///
/// Hypermesh validates indices, then uses certified cached bounds or compares
/// every position row, including unused rows. Returns `None` when there are no
/// positions. Coordinates retain their exact values; an approximate selection
/// remains qualified by the receipt rather than a proved outward enclosure.
/// The bounds outcome does not carry the source mesh's construction history.
pub fn bounding_box_with_context(
    mesh: &TriangleMesh,
    context: GeometryContext,
) -> Result<GeometryOutcome<Option<Aabb>>, ValidationError> {
    let decisions = GeometryDecisions::new(context);
    let bounds = decisions.consume_mesh(mesh.exact_bounds(decisions.mesh_context())?);
    Ok(decisions.finish(bounds))
}

/// Translates the midpoint of strict axis-aligned bounds to the origin.
///
/// Uses every position row, not a volume centroid. Delegates to
/// [`center_with_context`] under strict policy and returns only the mesh.
pub fn center(mesh: &TriangleMesh) -> Result<TriangleMesh, ValidationError> {
    center_with_context(mesh, GeometryContext::STRICT).map(GeometryOutcome::into_value)
}

/// Centers the selected-policy bounds, retaining certainty through the translation.
///
/// Subtracts `(mins + maxs) / 2` on each axis after bounds/index validation.
/// No bounds returns a clone without translation. Existing construction history
/// and any approximate bounds decision qualify the resulting mesh; the separate
/// receipt records this operation's predicates.
pub fn center_with_context(
    mesh: &TriangleMesh,
    context: GeometryContext,
) -> Result<GeometryOutcome<TriangleMesh>, ValidationError> {
    let decisions = GeometryDecisions::new(context);
    let Some(bounds) = decisions.consume_geometry(bounding_box_with_context(mesh, context)?)
    else {
        return Ok(decisions.finish_mesh(mesh.clone()));
    };
    let two = Real::from(2_u8);
    let x = -((&bounds.mins.x + &bounds.maxs.x) / &two)?;
    let y = -((&bounds.mins.y + &bounds.maxs.y) / &two)?;
    let z = -((&bounds.mins.z + &bounds.maxs.z) / &two)?;
    let centered = try_transform_with_known_orientation(
        mesh,
        &Matrix4::affine_translation([x, y, z]),
        false,
        &decisions,
    )?;
    Ok(decisions.finish_mesh(centered))
}

/// Translates the strict minimum Z bound to zero, preserving X and Y.
/// Delegates to [`float_with_context`] under strict policy and returns only the mesh.
pub fn float(mesh: &TriangleMesh) -> Result<TriangleMesh, ValidationError> {
    float_with_context(mesh, GeometryContext::STRICT).map(GeometryOutcome::into_value)
}

/// Moves the selected-policy minimum Z bound to zero and retains certainty.
///
/// Bounds include unused positions and validate indices before any shortcut.
/// No bounds returns a clone. Otherwise translation by `(0, 0, -min_z)` preserves
/// construction history and records any approximate bounds decision in the mesh
/// and local receipt; no additional closure or embedding check is performed.
pub fn float_with_context(
    mesh: &TriangleMesh,
    context: GeometryContext,
) -> Result<GeometryOutcome<TriangleMesh>, ValidationError> {
    let decisions = GeometryDecisions::new(context);
    let Some(bounds) = decisions.consume_geometry(bounding_box_with_context(mesh, context)?)
    else {
        return Ok(decisions.finish_mesh(mesh.clone()));
    };
    let floated = try_transform_with_known_orientation(
        mesh,
        &Matrix4::affine_translation([Real::zero(), Real::zero(), -bounds.mins.z]),
        false,
        &decisions,
    )?;
    Ok(decisions.finish_mesh(floated))
}

/// Concatenates native buffers in input order, preserving typed failures.
///
/// Open surfaces and winding multiplicity are preserved. This is structural
/// composition, not a Boolean union or a topology validation. Native index and
/// capacity checks run before rebasing; only successful results are cached.
/// Unused positions and duplicate triangles are retained. An empty input list
/// yields canonical empty geometry; input construction qualifications combine
/// even for empty operands. Retained closed-PWN facts transfer only when every
/// nonempty source has a current fact, preserving its weakest certainty.
///
/// The thread-local cache keys ordered source buffers and construction evidence.
/// Its entry limit and native buffer checks are not total-work or heap-byte bounds.
pub fn merge(meshes: &[TriangleMesh]) -> Result<TriangleMesh, ValidationError> {
    if let Some(result) = retained_merge(meshes) {
        return Ok(result);
    }
    let result = TriangleMesh::try_concatenate(meshes)?;
    retain_merge(meshes, &result);
    Ok(result)
}

/// Return whether the source is canonical empty, validating every other source
/// as closed PWN geometry under the selected policy and consuming its receipt.
/// Position-only and triangle-only buffers are not accepted as empty. Callers
/// invoke this before zero/one-copy or disjoint-bounds shortcuts on a cache miss.
fn validate_distribution_source(
    mesh: &TriangleMesh,
    decisions: &GeometryDecisions,
) -> Result<bool, ValidationError> {
    let is_empty = mesh.positions.is_empty() && mesh.triangles.is_empty();
    if !is_empty {
        // Reuse the Boolean kernel's closed-PWN validation without requiring
        // bounds or materializing a polygon soup just to check the source.
        decisions.consume_mesh(mesh.validate_closed_pwn(decisions.mesh_context())?);
    }
    Ok(is_empty)
}

/// Check aggregate inline position/triangle bytes and reserve the copy carriers.
///
/// Also requires `count` to fit u64, making later index-to-scalar casts exact.
/// Does not allocate the copied geometry yet or bound scalar, Boolean, cache or
/// temporary storage. Arithmetic/reservation failures retain typed diagnostics.
fn distribution_buffer(
    mesh: &TriangleMesh,
    count: usize,
) -> Result<Vec<TriangleMesh>, ValidationError> {
    capacity::<Point3>(count.checked_mul(mesh.positions.len()))?;
    capacity::<Triangle>(count.checked_mul(mesh.triangles.len()))?;
    // Index conversion below is exact on every supported platform.
    u64::try_from(count).map_err(|_| ValidationError::CapacityOverflow)?;
    reserved(count)
}

/// Combine caller-validated copies, concatenating when their bounds are disjoint.
///
/// Successful bounds receipts and overlap classifications feed `decisions`.
/// Missing bounds, a bounds error, touching/overlapping boxes or an undecided
/// overlap test disables concatenation and falls back to left-to-right Boolean
/// union. Bounds are an optional shortcut; their failure alone is not returned.
/// Approximate classifications already consumed remain in aggregate certainty.
///
/// Concatenation preserves each copy's winding multiplicity and source faces;
/// the represented union need not have a normalized boundary. With zero copies
/// returns canonical empty geometry; a single copy can avoid Boolean work.
/// Callers must have validated the sources and supported transforms first.
fn union_copies(
    copies: Vec<TriangleMesh>,
    decisions: &GeometryDecisions,
) -> Result<TriangleMesh, ValidationError> {
    let bounds = copies
        .iter()
        .map(|mesh| {
            mesh.exact_bounds(decisions.mesh_context())
                .ok()
                .and_then(|outcome| decisions.consume_mesh(outcome))
        })
        .collect::<Option<Vec<_>>>();
    let mut pairwise_disjoint = bounds.is_some();
    if let Some(bounds) = bounds {
        for (index, left) in bounds.iter().enumerate() {
            for right in &bounds[index + 1..] {
                let disjoint = decisions.decide(
                    hyperlimit::ordered_aabb3s_intersect(
                        &left.mins,
                        &left.maxs,
                        &right.mins,
                        &right.maxs,
                        decisions.predicate_policy(),
                    ),
                    "distribution bounds overlap",
                );
                if !matches!(disjoint, Ok(false)) {
                    pairwise_disjoint = false;
                    break;
                }
            }
            if !pairwise_disjoint {
                break;
            }
        }
    }
    if pairwise_disjoint {
        return merge(&copies);
    }
    let mut copies = copies.into_iter();
    let Some(first) = copies.next() else {
        return Ok(empty());
    };
    let context = GeometryContext::new(decisions.predicate_policy());
    copies.try_fold(first, |left, right| {
        boolean_with_context(&left, &right, BooleanOp::Union, context)
            .map(|outcome| decisions.consume_geometry(outcome))
            .map_err(ValidationError::Mesh)
    })
}

/// Unions `count` copies along a direction at exact spacing under strict policy.
/// Invalid sources, zero direction and undecided predicates remain typed errors.
/// See [`distribute_linear_with_context`] for placement and cache semantics.
/// Exact [`IntoReal`] spacing conversion occurs before source validation; the
/// convenience result retains construction evidence without a separate receipt.
pub fn distribute_linear(
    mesh: &TriangleMesh,
    count: usize,
    direction: Vector3,
    spacing: impl IntoReal,
) -> Result<TriangleMesh, ValidationError> {
    let spacing = spacing.into_real()?;
    distribute_linear_with_context(mesh, count, direction, spacing, GeometryContext::STRICT)
        .map(GeometryOutcome::into_value)
}

/// Distributes and unions copies with the selected policy, preserving errors and certainty.
///
/// The source must be canonical empty or valid closed PWN input. Validation and
/// the nonzero-direction requirement also apply to zero-copy layouts. Spacing
/// may be zero or negative. Checked copy buffers are not a total-work budget.
///
/// Copy `i` is translated by `i * spacing * normalize(direction)`, starting at
/// the source placement for `i = 0`. After the policy-selected squared-norm check,
/// nonempty layouts use native checked normalization, whose scalar guards can
/// still fail independently of the selected predicate policy. Empty sources or
/// zero count return before normalization and copy-capacity checks.
///
/// Disjoint bounds permit concatenation with source multiplicity retained;
/// otherwise copies are unioned in order. Construction history and consumed
/// certainty survive both paths. Completed non-shortcut results are cached by
/// source buffers/evidence, layout and context; cache hits return the stored receipt.
pub fn distribute_linear_with_context(
    mesh: &TriangleMesh,
    count: usize,
    direction: Vector3,
    spacing: Real,
    context: GeometryContext,
) -> Result<GeometryOutcome<TriangleMesh>, ValidationError> {
    let decisions = GeometryDecisions::new(context);
    decisions.record_construction(mesh.construction_evidence());
    let parameters = DistributionParameters::Linear {
        count,
        direction: direction.clone(),
        spacing: spacing.clone(),
    };
    if let Some(result) = retained_distribution(mesh, &parameters, context) {
        return Ok(result);
    }
    let empty_source = validate_distribution_source(mesh, &decisions)?;
    match decisions.sign(&direction.dot(&direction), "distribution direction")? {
        RealSign::Positive => {},
        RealSign::Zero => {
            return Err(ValidationError::ZeroParameter {
                name: "distribution direction",
            });
        },
        RealSign::Negative => return Err(ValidationError::InvalidArguments),
    }
    if empty_source || count == 0 {
        return Ok(decisions.finish_mesh(empty()));
    }
    let mut copies = distribution_buffer(mesh, count)?;
    let step = direction.normalize_checked()? * spacing;
    for index in 0..count {
        let offset = step.clone() * Real::from(index as u64);
        copies.push(try_transform_with_known_orientation(
            mesh,
            &Matrix4::affine_translation(offset.0),
            false,
            &decisions,
        )?);
    }
    let result = decisions.finish_mesh(union_copies(copies, &decisions)?);
    retain_distribution(mesh, parameters, context, &result);
    Ok(result)
}

/// Unions copies in an XY grid under strict policy, preserving typed failures.
/// Exact spacing conversion precedes source validation. See
/// [`distribute_grid_with_context`] for placement and receipt-bearing results.
pub fn distribute_grid(
    mesh: &TriangleMesh,
    rows: usize,
    columns: usize,
    dx: impl IntoReal,
    dy: impl IntoReal,
) -> Result<TriangleMesh, ValidationError> {
    let dx = dx.into_real()?;
    let dy = dy.into_real()?;
    distribute_grid_with_context(mesh, rows, columns, dx, dy, GeometryContext::STRICT)
        .map(GeometryOutcome::into_value)
}

/// Distributes and unions a grid with the selected policy and aggregate certainty.
/// Source validation also applies when a row/column count is zero. Signed and
/// zero spacing are supported; count/byte/reservation failures are typed.
///
/// Visits rows then columns, translating by `(column * dx, row * dy, 0)` without
/// rotating the source. Canonical empty sources or a zero dimension return empty
/// before multiplying counts or allocating copies. Disjoint copies concatenate
/// with multiplicity preserved; overlapping bounds use ordered Boolean unions.
/// Source history and local certainty remain, with completed non-shortcut results
/// cached by source buffers/evidence, layout and context.
pub fn distribute_grid_with_context(
    mesh: &TriangleMesh,
    rows: usize,
    columns: usize,
    dx: Real,
    dy: Real,
    context: GeometryContext,
) -> Result<GeometryOutcome<TriangleMesh>, ValidationError> {
    let decisions = GeometryDecisions::new(context);
    decisions.record_construction(mesh.construction_evidence());
    let parameters = DistributionParameters::Grid {
        rows,
        columns,
        dx: dx.clone(),
        dy: dy.clone(),
    };
    if let Some(result) = retained_distribution(mesh, &parameters, context) {
        return Ok(result);
    }
    if validate_distribution_source(mesh, &decisions)? || rows == 0 || columns == 0 {
        return Ok(decisions.finish_mesh(empty()));
    }
    let count = rows
        .checked_mul(columns)
        .ok_or(ValidationError::CapacityOverflow)?;
    let mut copies = distribution_buffer(mesh, count)?;
    for row in 0..rows {
        for column in 0..columns {
            copies.push(try_transform_with_known_orientation(
                mesh,
                &Matrix4::affine_translation([
                    dx.clone() * Real::from(column as u64),
                    dy.clone() * Real::from(row as u64),
                    Real::zero(),
                ]),
                false,
                &decisions,
            )?);
        }
    }
    let result = decisions.finish_mesh(union_copies(copies, &decisions)?);
    retain_distribution(mesh, parameters, context, &result);
    Ok(result)
}

/// Unions copies along an XY arc under strict policy, preserving typed failures.
/// Exact scalar conversions run before source validation. See
/// [`distribute_arc_with_context`] for the rotation and angular sampling rules.
pub fn distribute_arc(
    mesh: &TriangleMesh,
    count: usize,
    radius: impl IntoReal,
    start_angle_degrees: impl IntoReal,
    end_angle_degrees: impl IntoReal,
) -> Result<TriangleMesh, ValidationError> {
    let radius = radius.into_real()?;
    let start_angle_degrees = start_angle_degrees.into_real()?;
    let end_angle_degrees = end_angle_degrees.into_real()?;
    distribute_arc_with_context(
        mesh,
        count,
        radius,
        start_angle_degrees,
        end_angle_degrees,
        GeometryContext::STRICT,
    )
    .map(GeometryOutcome::into_value)
}

/// Distributes and unions an arc with the selected policy and aggregate certainty.
/// The source is validated even with zero copies. Radius and sweep are directed;
/// one copy uses the angular midpoint, while multiple copies include both ends.
///
/// First translates the whole source by `(radius, 0, 0)`, then rotates each copy
/// about the global Z axis. Thus the source's orientation rotates too. Copy `i`
/// uses `start + (end - start) * i / (count - 1)` for count > 1. Angles are in
/// degrees and are not reduced to a shortest sweep; a full turn repeats endpoints.
/// Zero or negative radius is accepted. Empty sources/zero count return before
/// evaluating angular placement or allocating copies.
///
/// Uses the same disjoint-concatenation/ordered-union strategy and source/layout/
/// context cache as [`distribute_linear_with_context`], retaining construction
/// history and local certainty. Checked copy storage is not a total-work budget.
pub fn distribute_arc_with_context(
    mesh: &TriangleMesh,
    count: usize,
    radius: Real,
    start_angle_degrees: Real,
    end_angle_degrees: Real,
    context: GeometryContext,
) -> Result<GeometryOutcome<TriangleMesh>, ValidationError> {
    let decisions = GeometryDecisions::new(context);
    decisions.record_construction(mesh.construction_evidence());
    let parameters = DistributionParameters::Arc {
        count,
        radius: radius.clone(),
        start_angle_degrees: start_angle_degrees.clone(),
        end_angle_degrees: end_angle_degrees.clone(),
    };
    if let Some(result) = retained_distribution(mesh, &parameters, context) {
        return Ok(result);
    }
    if validate_distribution_source(mesh, &decisions)? || count == 0 {
        return Ok(decisions.finish_mesh(empty()));
    }
    let mut copies = distribution_buffer(mesh, count)?;
    let start = start_angle_degrees.to_radians();
    let sweep = end_angle_degrees.to_radians() - start.clone();
    let translated = try_transform_with_known_orientation(
        mesh,
        &Matrix4::affine_translation([radius, Real::zero(), Real::zero()]),
        false,
        &decisions,
    )?;
    for index in 0..count {
        let fraction = if count == 1 {
            (Real::one() / Real::from(2_u8)).expect("two is nonzero")
        } else {
            (Real::from(index as u64) / Real::from((count - 1) as u64))
                .expect("count minus one is nonzero")
        };
        let angle = start.clone() + sweep.clone() * fraction;
        copies.push(try_transform_with_known_orientation(
            &translated,
            &Matrix4::rotation_z(angle),
            false,
            &decisions,
        )?);
    }
    let result = decisions.finish_mesh(union_copies(copies, &decisions)?);
    retain_distribution(mesh, parameters, context, &result);
    Ok(result)
}

/// Exact point containment through the retained native triangle query path.
///
/// Canonical empty geometry returns `false`; every other input must be a valid
/// closed-PWN mesh. Malformed input fails before bounds or boundary shortcuts.
/// This is strict interior of the regularized nonzero-winding solid: internal
/// source faces follow the represented set, and the external set boundary is
/// excluded. This convenience entry point selects the strict predicate policy.
/// See [`TriangleMesh::contains_point`] for the native resource contract.
pub fn contains_point(
    mesh: &TriangleMesh,
    point: &Point3,
) -> hypermesh::HypermeshResult<bool> {
    contains_point_with_context(mesh, point, GeometryContext::STRICT)
        .map(GeometryOutcome::into_value)
}

/// Classifies a point with the selected policy and reports aggregate certainty.
///
/// Source validation and query decisions share the returned certainty receipt.
/// A cached approximate validation fact cannot certify a strict query.
/// Filled-set and canonical-empty semantics match [`contains_point`]. The returned
/// Boolean and local receipt do not carry the source's construction qualifications
/// or certify its fidelity to an earlier analytic model.
pub fn contains_point_with_context(
    mesh: &TriangleMesh,
    point: &Point3,
    context: GeometryContext,
) -> HypermeshResult<GeometryOutcome<bool>> {
    let decisions = GeometryDecisions::new(context);
    let inside = decisions.consume_mesh(mesh.contains_point(decisions.mesh_context(), point)?);
    Ok(decisions.finish(inside))
}

/// Reports isolated ray/triangle contacts in increasing ray parameter order.
///
/// A hit is `(point, t)` on `origin + t * direction` with nonnegative `t`;
/// direction is not normalized, so `t` need not be distance. Proper crossings and
/// boundary touches are included, while coplanar overlap is omitted. Consecutive
/// equal hit points are deduplicated under `context`, including shared-edge and
/// shared-vertex contacts. The receipt covers intersection, ordering and equality.
///
/// Native queries validate referenced indices as triangles are visited, without
/// requiring a closed solid or separately rejecting zero direction/degenerate
/// triangles. No triangles yields no hits without point/direction validation.
/// Source construction qualifications are not part of the query outcome, and
/// no total-work, heap-byte or cancellation bound is imposed here.
pub fn ray_intersections(
    mesh: &TriangleMesh,
    origin: &Point3,
    direction: &Vector3,
    context: crate::GeometryContext,
) -> hypermesh::HypermeshResult<crate::GeometryOutcome<Vec<(Point3, Real)>>> {
    let decisions = GeometryDecisions::new(context);
    let hits = decisions.consume_mesh(mesh.ray_intersections(
        decisions.mesh_context(),
        origin,
        direction,
    )?);
    Ok(decisions.finish(hits))
}

/// Reports isolated triangle contacts along consecutive polyline segments, strictly.
///
/// Uses [`polyline_intersections_with_context`]'s ordering and overlap rules
/// under strict policy, returning points without a separate predicate receipt.
pub fn polyline_intersections(
    mesh: &TriangleMesh,
    polyline: &[Point3],
) -> hypermesh::HypermeshResult<Vec<Point3>> {
    polyline_intersections_with_context(mesh, polyline, GeometryContext::STRICT)
        .map(GeometryOutcome::into_value)
}

/// Intersects a polyline with the selected policy and reports aggregate certainty.
///
/// Visits `polyline.windows(2)` in order, treating each segment as a ray and
/// retaining hits with parameter in `[0, 1]`. Applies [`ray_intersections`]'s
/// coplanar-omission and per-segment sorting rules, suppressing only consecutive
/// equal output points; revisiting a point later in the path can emit it again.
///
/// Fewer than two points returns no hits without inspecting mesh indices. No
/// closed-solid or polyline-simplicity validation is performed. The outcome keeps
/// local predicate certainty, without inherited source construction history.
pub fn polyline_intersections_with_context(
    mesh: &TriangleMesh,
    polyline: &[Point3],
    context: GeometryContext,
) -> HypermeshResult<GeometryOutcome<Vec<Point3>>> {
    let decisions = GeometryDecisions::new(context);
    let hits = decisions
        .consume_mesh(mesh.polyline_intersections(decisions.mesh_context(), polyline)?);
    Ok(decisions.finish(hits))
}

/// Angle in radians between two indexed triangles' oriented normals, under strict policy.
///
/// Triangles need not share an edge or occur in the mesh's triangle buffer; their
/// indices select position rows. This is the unsigned normal angle, not an
/// oriented interior/exterior solid angle. Every native failure becomes `None`,
/// discarding its diagnostic; [`dihedral_angle_with_context`] retains errors and
/// the local predicate receipt.
pub fn dihedral_angle(
    mesh: &TriangleMesh,
    first: hypermesh::Triangle,
    second: hypermesh::Triangle,
) -> Option<Real> {
    dihedral_angle_with_context(mesh, first, second, GeometryContext::STRICT)
        .ok()
        .map(GeometryOutcome::into_value)
}

/// Measures a dihedral angle with the selected policy, preserving errors and certainty.
///
/// Uses the supplied triangles' positions to form and normalize their cross-product
/// normals, then computes their angle in radians. Checks indices and policy-selected
/// nondegeneracy. A terminal zero leaves the normal undecided. Native
/// normalization and angle arithmetic retain scalar failures. Does
/// not validate adjacency, membership in the stored triangle buffer or mesh closure.
/// The receipt records consumed predicates, without source construction history.
pub fn dihedral_angle_with_context(
    mesh: &TriangleMesh,
    first: Triangle,
    second: Triangle,
    context: GeometryContext,
) -> HypermeshResult<GeometryOutcome<Real>> {
    let decisions = GeometryDecisions::new(context);
    let angle = decisions.consume_mesh(mesh.dihedral_angle(
        decisions.mesh_context(),
        first,
        second,
    )?);
    Ok(decisions.finish(angle))
}

/// Integrates oriented triangle mass properties through Hyperphysics using exact scalars.
///
/// Requires density that Hyperphysics can prove positive and nonzero accumulated
/// signed volume with a decidable sign. Reports volume, mass, center and inertia,
/// retaining the signed volume and whether inward orientation was flipped.
/// The caller must establish appropriate closed oriented geometry: this path
/// checks referenced indices and nonempty facets, but does not validate closure,
/// embedding or regularize winding multiplicity before integration.
///
/// The certificate carries the input mesh's construction evidence, including on
/// a cache hit. Density conversion retains its scalar diagnostic. Integration
/// failures retain their native cause in [`ValidationError::MassProperties`],
/// including the binary precision floor when the volume sign remains undecided.
pub fn exact_mass_properties(
    mesh: &TriangleMesh,
    density: impl IntoReal,
) -> Result<hyperphysics::MassPropertyReport3, ValidationError> {
    let density = density.into_real()?;
    hyperphysics::triangle_mesh_uniform_density_mass_properties(mesh, density)
        .map_err(ValidationError::MassProperties)
}

/// Projects triangle faces into their regularized union in the XY plane.
///
/// Zero-area projected faces are omitted. Invalid indices and undecided
/// orientation or region predicates remain typed errors. This projects faces,
/// not an inferred analytic source, and does not certify input manifoldness.
/// Uses strict policy; [`flatten_with_context`] retains the local predicate receipt.
#[cfg(feature = "curve")]
pub fn flatten(mesh: &TriangleMesh) -> Result<hypercurve::CurveRegion2, ValidationError> {
    flatten_with_context(mesh, GeometryContext::STRICT).map(GeometryOutcome::into_value)
}

/// Flattens faces with the selected policy, retaining errors and aggregate certainty.
///
/// Projects only referenced XY coordinates in triangle order. Each nonzero-area
/// triangle is oriented positively and admitted as material, then unioned with
/// previous faces; opposite source winding does not cancel projected material.
/// Unused positions have no effect, and no triangles yields an empty region.
///
/// Cache entries match source buffers/construction evidence and `context`, and
/// return the stored receipt. The resulting region and local receipt do not carry
/// the mesh's inherited construction qualifications or a source-fidelity claim.
#[cfg(feature = "curve")]
pub fn flatten_with_context(
    mesh: &TriangleMesh,
    context: GeometryContext,
) -> Result<GeometryOutcome<hypercurve::CurveRegion2>, ValidationError> {
    use hypercurve::{BooleanOp as CurveBooleanOp, Contour2, CurveRegion2};

    if let Some(region) = retained_flatten(mesh, context) {
        return Ok(region);
    }
    let decisions = GeometryDecisions::new(context);
    let mut output = CurveRegion2::empty();
    for triangle in mesh.triangles.iter() {
        let [a, b, c] = mesh.triangle_points(*triangle)?;
        let mut points = [
            [a.x.clone(), a.y.clone()],
            [b.x.clone(), b.y.clone()],
            [c.x.clone(), c.y.clone()],
        ];
        let limit = points
            .iter()
            .map(|[x, y]| hyperlimit::Point2::new(x.clone(), y.clone()))
            .collect::<Vec<_>>();
        match decisions.decide(
            hyperlimit::ring_area_sign(&limit, decisions.predicate_policy()),
            "projected face orientation",
        )? {
            hyperlimit::Sign::Negative => points.swap(1, 2),
            hyperlimit::Sign::Positive => {},
            hyperlimit::Sign::Zero => continue,
        }
        let contour = Contour2::from_real_ring(&points)?;
        let region = decisions
            .exact_curve(|| CurveRegion2::try_from_native_material_contours(vec![contour]))?;
        output = if output.is_empty() {
            region
        } else {
            decisions.exact_curve(|| output.boolean_region(&region, CurveBooleanOp::Union))?
        };
    }
    let output = decisions.finish(output);
    retain_flatten(mesh, context, &output);
    Ok(output)
}

/// Intersects oriented native geometry with the XY plane at exact Z.
///
/// Closed sections use nonzero winding; holes and duplicate or opposite
/// traversals retain their meaning. The one-sided sections and signed
/// coplanar faces are regularized separately, then united. Open sheets retain
/// section wires; isolated point contacts are omitted. Invalid indices and
/// undecided predicates are errors, including when the geometric result would
/// otherwise be empty. This operation does not certify manifoldness or
/// inherited construction provenance, nor impose a total-work or byte bound.
/// Converts Z exactly before applying strict policy; see [`slice_z_with_context`]
/// for the receipt-bearing form and [`SliceResult`] for tuple component meanings.
#[cfg(feature = "curve")]
pub fn slice_z(mesh: &TriangleMesh, z: impl IntoReal) -> Result<SliceResult, ValidationError> {
    let z = z.into_real()?;
    slice_z_with_context(mesh, z, GeometryContext::STRICT).map(GeometryOutcome::into_value)
}

/// Slices with the selected policy, propagating native failures and local certainty.
///
/// Fills closed chains from above and below separately with nonzero winding,
/// then unions them with the nonzero-winding coplanar triangles. Structurally
/// identical directed above/below chain records reuse one filled result. Remaining
/// native chains become XY strings; the path list is currently always empty.
///
/// Native source triangle/edge records are consumed to build these curves but
/// are not exposed by [`SliceResult`]. The outcome reports section and region
/// predicate certainty, without inherited mesh construction qualifications.
/// Successful results are cached by source buffers/evidence, height and context.
#[cfg(feature = "curve")]
pub fn slice_z_with_context(
    mesh: &TriangleMesh,
    z: Real,
    context: GeometryContext,
) -> Result<GeometryOutcome<SliceResult>, ValidationError> {
    use hypercurve::{
        BooleanOp as CurveBooleanOp, Contour2, CurveRegion2, CurveString2, FillRule,
    };

    if let Some(result) = retained_slice(mesh, &z, context) {
        return Ok(result);
    }
    let decisions = GeometryDecisions::new(context);
    let section = decisions.consume_mesh(mesh.slice_z(decisions.mesh_context(), &z)?);
    let chain_points = |chain: &hypermesh::SectionChain3| {
        let mut points = chain
            .segments
            .iter()
            .map(|&index| {
                let point = &section.segments[index].endpoints[0].position;
                [point.x.clone(), point.y.clone()]
            })
            .collect::<Vec<_>>();
        if let Some(&index) = chain.segments.last() {
            let point = &section.segments[index].endpoints[1].position;
            points.push([point.x.clone(), point.y.clone()]);
        }
        points
    };
    // Equal directed segment records refer to the same native points and
    // sources under this policy. Reuse their winding proof: union(A, A) = A.
    let identical_limits = section.above.len() == section.below.len()
        && section
            .above
            .iter()
            .zip(&section.below)
            .all(|(above, below)| {
                above.closed == below.closed && above.segments == below.segments
            });
    let mut region = CurveRegion2::empty();
    for chains in [&section.above, &section.below]
        .into_iter()
        .take(if identical_limits { 1 } else { 2 })
    {
        let contours = chains
            .iter()
            .map(|chain| {
                // A directed cycle may retrace one edge. Native contour
                // construction accepts that zero-area winding contribution;
                // a polygon-ring adapter incorrectly requires three vertices.
                Contour2::try_new(
                    CurveString2::from_real_point_iter(chain_points(chain))?.into_segments(),
                )
            })
            .collect::<Result<Vec<_>, _>>()?;
        let filled = decisions.exact_curve(|| {
            CurveRegion2::try_from_native_boundary_contours(&contours, FillRule::NonZero)
        })?;
        region =
            decisions.exact_curve(|| region.boolean_region(&filled, CurveBooleanOp::Union))?;
    }
    let coplanar = section
        .coplanar_triangles
        .iter()
        .map(|&index| {
            let points = mesh
                .triangle_points(mesh.triangles[index])?
                .map(|point| [point.x.clone(), point.y.clone()]);
            Ok::<_, ValidationError>(Contour2::from_real_ring(&points)?)
        })
        .collect::<Result<Vec<_>, _>>()?;
    let coplanar = decisions.exact_curve(|| {
        CurveRegion2::try_from_native_boundary_contours(&coplanar, FillRule::NonZero)
    })?;
    region =
        decisions.exact_curve(|| region.boolean_region(&coplanar, CurveBooleanOp::Union))?;
    let wires = section
        .wires
        .iter()
        .map(|chain| CurveString2::from_real_point_iter(chain_points(chain)))
        .collect::<Result<Vec<_>, _>>()?;
    let result = decisions.finish((region, wires, Vec::new()));
    retain_slice(mesh, z, context, &result);
    Ok(result)
}

/// Converts native geometry to a Bevy triangle mesh at the renderer boundary.
///
/// Builds separate render vertices for triangle corners, derives flat unit
/// normals, and projects positions/normals to finite `f32` buffers with `u32`
/// indices. Returns a triangle-list mesh with default render-asset usages and
/// only position/normal attributes. This is a lossy display representation;
/// no approximation-error bound, source provenance or certainty receipt is attached.
///
/// # Panics
///
/// Panics if native GPU export fails, including invalid indices, unavailable or
/// undecidable normals, scalar failures, excessive vertex counts or nonfinite
/// attribute projection. Use [`TriangleMesh::try_to_gpu_mesh_f32`] directly to
/// retain the typed export error before constructing a renderer mesh.
#[cfg(feature = "bevymesh")]
pub fn to_bevy_mesh(mesh: &TriangleMesh) -> bevy_mesh::Mesh {
    use bevy_asset::RenderAssetUsages;
    use bevy_mesh::{Indices, Mesh as BevyMesh, PrimitiveTopology};

    let gpu = mesh
        .try_to_gpu_mesh_f32()
        .expect("native GPU mesh approximation");
    let mut output =
        BevyMesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default());
    output.insert_attribute(BevyMesh::ATTRIBUTE_POSITION, gpu.positions);
    output.insert_attribute(BevyMesh::ATTRIBUTE_NORMAL, gpu.normals);
    output.insert_indices(Indices::U32(gpu.indices));
    output
}

/// Exact convex hull of all native mesh positions.
///
/// Uses strict policy and ignores triangle indices, so unused positions contribute
/// and malformed triangle rows are not checked. An empty position list returns
/// `HypermeshError::EmptyInput`. A nonempty point set proved to lack four
/// affinely independent points returns `HypermeshError::DegeneratePointSet`.
/// Unresolved predicates remain errors. See [`convex_hull_with_context`]
/// for local certainty.
pub fn convex_hull(mesh: &TriangleMesh) -> HypermeshResult<TriangleMesh> {
    convex_hull_with_context(mesh, GeometryContext::STRICT).map(GeometryOutcome::into_value)
}

/// Computes the convex hull with the selected policy and aggregate certainty.
///
/// The hull retains source positions on its outward triangulation, which
/// may include coplanar points beyond the extreme vertices. It uses the
/// selected policy for equality and incidence. It consumes positions only;
/// no source topology is validated. Retains source construction qualifications
/// separately from the local receipt, without certifying analytic-source fidelity.
pub fn convex_hull_with_context(
    mesh: &TriangleMesh,
    context: GeometryContext,
) -> HypermeshResult<GeometryOutcome<TriangleMesh>> {
    let decisions = GeometryDecisions::new(context);
    let hull = decisions.consume_mesh(mesh.convex_hull(decisions.mesh_context())?);
    Ok(decisions.finish_mesh(hull))
}

/// Regularized Minkowski sum of the represented bounded closed-PWN solids.
///
/// Concavity, holes and disconnected components retain their set meaning.
/// Unused positions do not contribute. Both operands are validated before empty
/// identities. For the former stored-vertex convexification, use [`minkowski_hull`].
/// Selects strict policy and the native default collection limits, retaining
/// mesh construction history without a separate operation receipt.
pub fn minkowski_sum(
    left: &TriangleMesh,
    right: &TriangleMesh,
) -> Result<TriangleMesh, ValidationError> {
    minkowski_sum_with_context(left, right, GeometryContext::STRICT)
        .map(GeometryOutcome::into_value)
}

/// Computes the represented-set sum with operation-local aggregate certainty.
///
/// See [`hypermesh::minkowski_sum`] for the domain and provenance distinction.
/// Uses [`hypermesh::MinkowskiOptions::default`], with no additional collection
/// limit or cancellation flag. Input qualifications remain attached to the output
/// mesh even for an empty result; they are separate from this operation's receipt.
pub fn minkowski_sum_with_context(
    left: &TriangleMesh,
    right: &TriangleMesh,
    context: GeometryContext,
) -> Result<GeometryOutcome<TriangleMesh>, ValidationError> {
    minkowski_sum_with_options(left, right, &hypermesh::MinkowskiOptions::default(), context)
}

/// Computes a represented-set sum with native collection limits and cancellation.
///
/// Counts and cooperative cancellation do not bound primitive work or heap bytes;
/// see [`hypermesh::MinkowskiOptions`]. Exhaustion never returns a partial mesh.
/// Native resource-limit and cancellation errors remain wrapped as
/// [`ValidationError::Mesh`]. Cancellation is checked before operand preparation
/// and before publication; validation, hull and Boolean calls are not internally
/// interruptible through these options. Both operands' qualifications survive.
pub fn minkowski_sum_with_options(
    left: &TriangleMesh,
    right: &TriangleMesh,
    options: &hypermesh::MinkowskiOptions<'_>,
    context: GeometryContext,
) -> Result<GeometryOutcome<TriangleMesh>, ValidationError> {
    let decisions = GeometryDecisions::new(context);
    let sum = decisions.consume_mesh(hypermesh::minkowski_sum_with_options(
        decisions.mesh_context(),
        left,
        right,
        options,
    )?);
    Ok(decisions.finish_mesh(sum))
}

/// Convex hull of pairwise stored-position sums, explicitly ignoring triangles.
///
/// This preserves the former vertex-hull interpretation of [`minkowski_sum`].
/// Unused positions participate; concavity and disconnected gaps are filled.
/// Use [`minkowski_sum`] for the sum of the represented solids.
/// Selects strict policy. An empty position set on either side yields canonical
/// empty geometry without validating triangle rows; a nonempty lower-dimensional
/// sum returns a degenerate-point-set error.
pub fn minkowski_hull(
    left: &TriangleMesh,
    right: &TriangleMesh,
) -> Result<TriangleMesh, ValidationError> {
    minkowski_hull_with_context(left, right, GeometryContext::STRICT)
        .map(GeometryOutcome::into_value)
}

/// Computes a stored-position Minkowski hull with aggregate certainty.
///
/// Forms the Cartesian product of stored positions, adds each pair exactly and
/// constructs its convex hull. Triangle indices and source closure are ignored.
/// Combines both meshes' construction qualifications, including for empty results;
/// the receipt covers only decisions consumed by this operation. Native count/
/// reservation failures remain typed, without a total-work or heap-byte budget.
pub fn minkowski_hull_with_context(
    left: &TriangleMesh,
    right: &TriangleMesh,
    context: GeometryContext,
) -> Result<GeometryOutcome<TriangleMesh>, ValidationError> {
    let decisions = GeometryDecisions::new(context);
    decisions.record_construction(
        left.construction_evidence()
            .combine(right.construction_evidence()),
    );
    let hull = decisions.consume_mesh(hypermesh::minkowski_hull(
        decisions.mesh_context(),
        &left.positions,
        &right.positions,
    )?);
    Ok(decisions.finish_mesh(hull))
}

/// Lofts corresponding simple planar point loops into closed PWN geometry.
///
/// Supply each loop without repeating its first vertex. Every section has the
/// same vertex count, and vertex `i` of one section corresponds to vertex `i`
/// of the next: no correspondence is inferred, sections have no holes, and a
/// different count returns [`ValidationError::MismatchedVertexCount`]. The
/// side surface between sections `k` and `k + 1` is the band of quadrilaterals
/// on vertices `i` and `i + 1`, each split along the diagonal from vertex `i`
/// of section `k` to vertex `i + 1` of section `k + 1`. It is not a bilinear or
/// ruled surface, and the result is validated as closed PWN geometry, not as
/// an embedded solid.
///
/// Fewer than two sections returns [`ValidationError::FieldLessThan`].
/// Consecutive pointwise equal sections are coalesced. Fewer than three
/// vertices, fewer than two distinct sections, equal adjacent vertices, or a
/// first-section normal perpendicular to the travel from the first vertex of
/// the first section to that of the last returns
/// [`ValidationError::InvalidArguments`]. Cap winding follows the complete
/// boundary; invalid or undecided section/mesh predicates return typed errors.
/// This convenience form uses strict policy; [`loft_with_context`] retains the
/// local predicate receipt.
pub fn loft(sections: &[Vec<Point3>]) -> Result<TriangleMesh, ValidationError> {
    loft_with_context(sections, GeometryContext::STRICT).map(GeometryOutcome::into_value)
}

/// Lofts sections with the selected policy for validation and cap triangulation.
///
/// Uses [`loft`]'s correspondence and fixed side-diagonal rules. Checks cyclically
/// adjacent points before comparing a section with the last retained section;
/// pointwise-equal sections coalesce under `context`. Every retained section is
/// independently projected and triangulated to validate its planar simple ring,
/// though only the first and last triangulations become caps.
///
/// The first boundary's oriented normal and first-to-last vertex-zero travel
/// determine winding. Count/inline-byte checks and fallible primary reservations
/// precede assembly; they are not total-work or memory bounds. Completed output
/// is checked as closed PWN input. All consumed equality, planarity, triangulation
/// and mesh-validation certainty is retained in the receipt and construction
/// evidence, including approximate decisions used to coalesce sections.
pub fn loft_with_context(
    sections: &[Vec<Point3>],
    context: GeometryContext,
) -> Result<GeometryOutcome<TriangleMesh>, ValidationError> {
    let decisions = GeometryDecisions::new(context);
    if sections.len() < 2 {
        return Err(ValidationError::FieldLessThan {
            name: "sections",
            min: 2,
        });
    }
    let vertex_count = sections[0].len();
    if vertex_count < 3 {
        return Err(ValidationError::InvalidArguments);
    }
    if let Some(section) = sections.iter().find(|section| section.len() != vertex_count) {
        return Err(ValidationError::MismatchedVertexCount {
            left: vertex_count,
            right: section.len(),
        });
    }

    let mut retained: Vec<&[Point3]> = reserved(sections.len())?;
    let mut caps = reserved(sections.len())?;
    for section in sections {
        for (left, right) in section.iter().zip(section.iter().cycle().skip(1)) {
            if decisions.points_equal(left, right)? {
                return Err(ValidationError::InvalidArguments);
            }
        }
        // Only equal corresponding points make a section redundant. Preserve
        // every consumed equality's certainty, including terminal decisions.
        if let Some(previous) = retained.last() {
            let mut equal = true;
            for (left, right) in previous.iter().zip(section) {
                if !decisions.points_equal(left, right)? {
                    equal = false;
                    break;
                }
            }
            if equal {
                continue;
            }
        }
        let mut points = reserved(vertex_count)?;
        points.extend(section.iter());
        caps.push(triangulate_planar_ring(&points, &decisions)?);
        retained.push(section);
    }
    if retained.len() < 2 {
        return Err(ValidationError::InvalidArguments);
    }
    let normal = &caps[0].1;
    let travel = &retained[retained.len() - 1][0] - &retained[0][0];
    let forward = match decisions.sign(&normal.dot(&travel), "loft orientation")? {
        RealSign::Positive => true,
        RealSign::Negative => false,
        RealSign::Zero => return Err(ValidationError::InvalidArguments),
    };

    let position_capacity = capacity::<Point3>(retained.len().checked_mul(vertex_count))?;
    let side_triangle_count = retained
        .len()
        .checked_sub(1)
        .and_then(|count| count.checked_mul(vertex_count))
        .and_then(|count| count.checked_mul(2))
        .ok_or(ValidationError::CapacityOverflow)?;
    let cap_triangle_count = vertex_count
        .checked_sub(2)
        .and_then(|count| count.checked_mul(2))
        .ok_or(ValidationError::CapacityOverflow)?;
    let triangle_capacity =
        capacity::<Triangle>(side_triangle_count.checked_add(cap_triangle_count))?;
    let mut positions = reserved(position_capacity)?;
    positions.extend(retained.iter().flat_map(|section| section.iter()).cloned());
    let mut triangles = reserved(triangle_capacity)?;
    for &triangle in caps[0].0.triangles.as_chunks::<3>().0 {
        let mut triangle = triangle;
        if forward {
            triangle.swap(1, 2);
        }
        triangles.push(Triangle::new(triangle[0], triangle[1], triangle[2]));
    }
    let top_base = (retained.len() - 1) * vertex_count;
    for &triangle in caps[caps.len() - 1].0.triangles.as_chunks::<3>().0 {
        let mut triangle = triangle;
        if !forward {
            triangle.swap(1, 2);
        }
        triangles.push(Triangle::new(
            top_base + triangle[0],
            top_base + triangle[1],
            top_base + triangle[2],
        ));
    }
    for section in 0..retained.len() - 1 {
        let bottom = section * vertex_count;
        let top = bottom + vertex_count;
        for index in 0..vertex_count {
            let next = (index + 1) % vertex_count;
            let mut first = [bottom + index, bottom + next, top + next];
            let mut second = [bottom + index, top + next, top + index];
            if !forward {
                first.swap(1, 2);
                second.swap(1, 2);
            }
            triangles.push(Triangle::new(first[0], first[1], first[2]));
            triangles.push(Triangle::new(second[0], second[1], second[2]));
        }
    }
    let mesh = TriangleMesh::from_construction(
        positions,
        triangles,
        hypermesh::ConstructionEvidence::DECLARED_COORDINATES,
    );
    decisions.consume_mesh(mesh.validate_closed_pwn(decisions.mesh_context())?);
    Ok(decisions.finish_mesh(mesh))
}

/// Fluent CSG grammar implemented directly for native Hypermesh geometry.
///
/// The native implementation delegates to this module's free functions, preserving
/// their input domains and errors. Convenience operations use strict policy and
/// return no separate local receipt; mesh construction qualifications persist.
/// Explicit-context Boolean methods return [`GeometryOutcome`]. For shared
/// deferred Boolean work across operations, use [`crate::SolidExpr`].
pub trait SolidExt: Sized {
    /// Regularized union under [`GeometryContext::STRICT`].
    /// See [`Self::try_union_with_context`] to select a predicate policy.
    fn try_union(&self, other: &Self) -> HypermeshResult<Self>;
    /// Regularized difference under [`GeometryContext::STRICT`].
    /// See [`Self::try_difference_with_context`] to select a predicate policy.
    fn try_difference(&self, other: &Self) -> HypermeshResult<Self>;
    /// Regularized intersection under [`GeometryContext::STRICT`].
    /// See [`Self::try_intersection_with_context`] to select a predicate policy.
    fn try_intersection(&self, other: &Self) -> HypermeshResult<Self>;
    /// Regularized symmetric difference under [`GeometryContext::STRICT`].
    /// See [`Self::try_xor_with_context`] to select a predicate policy.
    fn try_xor(&self, other: &Self) -> HypermeshResult<Self>;
    /// Regularized union with the selected policy and aggregate certainty.
    fn try_union_with_context(
        &self,
        other: &Self,
        context: GeometryContext,
    ) -> HypermeshResult<GeometryOutcome<Self>>;
    /// Regularized difference with the selected policy and aggregate certainty.
    fn try_difference_with_context(
        &self,
        other: &Self,
        context: GeometryContext,
    ) -> HypermeshResult<GeometryOutcome<Self>>;
    /// Regularized intersection with the selected policy and aggregate certainty.
    fn try_intersection_with_context(
        &self,
        other: &Self,
        context: GeometryContext,
    ) -> HypermeshResult<GeometryOutcome<Self>>;
    /// Regularized symmetric difference with the selected policy and aggregate certainty.
    fn try_xor_with_context(
        &self,
        other: &Self,
        context: GeometryContext,
    ) -> HypermeshResult<GeometryOutcome<Self>>;
    /// Apply a nonsingular homogeneous transform under strict policy; see [`transform`].
    fn transformed(&self, matrix: &Matrix4) -> Result<Self, ValidationError>;
    /// Translate by exactly converted components under strict policy.
    /// Conversion precedes [`transform`]'s index and homogeneous-transform checks.
    fn translated(
        &self,
        x: impl IntoReal,
        y: impl IntoReal,
        z: impl IntoReal,
    ) -> Result<Self, ValidationError>;
    /// Rotate by exact angles in degrees about X, then Y, then Z. Same as [`rotate`].
    fn rotated(
        &self,
        x: impl IntoReal,
        y: impl IntoReal,
        z: impl IntoReal,
    ) -> Result<Self, ValidationError>;
    /// Scale by exact per-axis factors. Same as [`scale`].
    fn scaled(
        &self,
        x: impl IntoReal,
        y: impl IntoReal,
        z: impl IntoReal,
    ) -> Result<Self, ValidationError>;
    /// Mirror across a plane. Same as [`mirror`].
    fn mirrored(&self, plane: &Plane) -> Result<Self, ValidationError>;
    /// Translate so the exact bounding-box center is at the origin. Same as [`center`].
    fn centered(&self) -> Result<Self, ValidationError>;
    /// Return strict bounds of every position row; see [`bounding_box`].
    /// Use `SolidExt::exact_bounds(&mesh)` to select this trait method over the
    /// native context-taking method of the same name.
    fn exact_bounds(&self) -> Result<Option<Aabb>, ValidationError>;
    /// Visit native triangles without constructing a csgrs mesh facade.
    ///
    /// The native implementation visits stored triangle order, passing cloned
    /// exact position triples with authored winding. It does not validate geometry
    /// or attach a receipt; no triangles means no calls.
    ///
    /// # Panics
    ///
    /// The native implementation indexes positions directly and panics on an
    /// out-of-range triangle index. Visitor panics propagate.
    fn visit_native_triangles<F>(&self, visitor: F)
    where
        F: FnMut([Point3; 3]);
}

impl SolidExt for TriangleMesh {
    /// Delegate strict union to [`boolean`], including canonical-empty validation rules.
    fn try_union(&self, other: &Self) -> HypermeshResult<Self> {
        boolean(self, other, BooleanOp::Union)
    }

    /// Delegate strict ordered difference to [`boolean`].
    fn try_difference(&self, other: &Self) -> HypermeshResult<Self> {
        boolean(self, other, BooleanOp::Difference)
    }

    /// Delegate strict intersection to [`boolean`].
    fn try_intersection(&self, other: &Self) -> HypermeshResult<Self> {
        boolean(self, other, BooleanOp::Intersection)
    }

    /// Delegate strict symmetric difference to [`boolean`].
    fn try_xor(&self, other: &Self) -> HypermeshResult<Self> {
        boolean(self, other, BooleanOp::SymmetricDifference)
    }

    /// Delegate union and receipt aggregation to [`boolean_with_context`].
    fn try_union_with_context(
        &self,
        other: &Self,
        context: GeometryContext,
    ) -> HypermeshResult<GeometryOutcome<Self>> {
        boolean_with_context(self, other, BooleanOp::Union, context)
    }

    /// Delegate ordered difference and receipt aggregation to [`boolean_with_context`].
    fn try_difference_with_context(
        &self,
        other: &Self,
        context: GeometryContext,
    ) -> HypermeshResult<GeometryOutcome<Self>> {
        boolean_with_context(self, other, BooleanOp::Difference, context)
    }

    /// Delegate intersection and receipt aggregation to [`boolean_with_context`].
    fn try_intersection_with_context(
        &self,
        other: &Self,
        context: GeometryContext,
    ) -> HypermeshResult<GeometryOutcome<Self>> {
        boolean_with_context(self, other, BooleanOp::Intersection, context)
    }

    /// Delegate symmetric difference and receipt aggregation to [`boolean_with_context`].
    fn try_xor_with_context(
        &self,
        other: &Self,
        context: GeometryContext,
    ) -> HypermeshResult<GeometryOutcome<Self>> {
        boolean_with_context(self, other, BooleanOp::SymmetricDifference, context)
    }

    /// Apply [`transform`]'s strict validation and orientation correction.
    fn transformed(&self, matrix: &Matrix4) -> Result<Self, ValidationError> {
        transform(self, matrix)
    }

    /// Convert X/Y/Z components in order and apply a strict affine translation.
    fn translated(
        &self,
        x: impl IntoReal,
        y: impl IntoReal,
        z: impl IntoReal,
    ) -> Result<Self, ValidationError> {
        transform(
            self,
            &Matrix4::affine_translation([x.into_real()?, y.into_real()?, z.into_real()?]),
        )
    }

    /// Apply [`rotate`]'s strict X-then-Y-then-Z Euler rotation.
    fn rotated(
        &self,
        x: impl IntoReal,
        y: impl IntoReal,
        z: impl IntoReal,
    ) -> Result<Self, ValidationError> {
        rotate(self, x, y, z)
    }

    /// Apply [`scale`]'s strict nonzero-factor and winding rules.
    fn scaled(
        &self,
        x: impl IntoReal,
        y: impl IntoReal,
        z: impl IntoReal,
    ) -> Result<Self, ValidationError> {
        scale(self, x, y, z)
    }

    /// Apply [`mirror`]'s strict plane reflection and winding reversal.
    fn mirrored(&self, plane: &Plane) -> Result<Self, ValidationError> {
        mirror(self, plane)
    }

    /// Apply [`center`]'s strict bounding-box-midpoint translation.
    fn centered(&self) -> Result<Self, ValidationError> {
        center(self)
    }

    /// Delegate to [`bounding_box`], validating indices and including unused positions.
    fn exact_bounds(&self) -> Result<Option<Aabb>, ValidationError> {
        bounding_box(self)
    }

    /// Clone each indexed position triple and invoke the visitor in triangle order.
    /// Direct indexing can panic for malformed input; this performs no validation.
    fn visit_native_triangles<F>(&self, mut visitor: F)
    where
        F: FnMut([Point3; 3]),
    {
        for triangle in self.triangles.iter() {
            let [a, b, c] = triangle.indices();
            visitor([
                self.positions[a].clone(),
                self.positions[b].clone(),
                self.positions[c].clone(),
            ]);
        }
    }
}

/// Converts native topology to the optional attributed boundary carrier.
///
/// Clones the mesh's shared storage and assigns cloned uniform metadata to every
/// triangle. Preserves native construction evidence; adds no authored corner
/// normals and performs no geometric validation. Metadata is a sidecar, not a
/// replacement for native triangle authority.
#[cfg(feature = "attributed")]
pub fn with_face_metadata<M>(mesh: &TriangleMesh, metadata: M) -> crate::AttributedMesh<M>
where
    M: Clone,
{
    crate::AttributedMesh::from_uniform(mesh.clone(), metadata)
}

/// Constructs a translation that maps the origin to `point`.
/// Retains its exact components without validation or coordinate projection.
pub fn translation_to(point: &Point3) -> Matrix4 {
    Matrix4::affine_translation([point.x.clone(), point.y.clone(), point.z.clone()])
}

/// Constructs an exact translation matrix from a vector.
/// Uses the vector components as offsets without geometric validation; the matrix
/// maps the origin to that vector's position and retains native scalar values.
pub fn translation(vector: Vector3) -> Matrix4 {
    Matrix4::affine_translation(vector.0)
}

#[cfg(test)]
mod tests {
    //! Primitive and modeling smoke witnesses over native triangle buffers.
    //! Edge checks and lossy volume signs are narrower than a general embedding proof.
    use super::*;

    /// Sum lossy signed tetrahedral contributions divided by six, skipping terms
    /// without finite projection. Used as an orientation diagnostic, not exact volume.
    fn signed_volume(mesh: &TriangleMesh) -> f64 {
        mesh.triangles
            .iter()
            .filter_map(|triangle| {
                let a = mesh.positions[triangle.v0].to_vector();
                let b = mesh.positions[triangle.v1].to_vector();
                let c = mesh.positions[triangle.v2].to_vector();
                a.dot(&b.cross(&c)).to_f64_lossy()
            })
            .sum::<f64>()
            / 6.0
    }

    /// Four angular samples retain exact sine/cosine pairs at the cardinal angles.
    #[test]
    fn sampled_circle_retains_exact_cardinal_angles() {
        assert_eq!(
            sampled_circle(4).unwrap(),
            vec![
                (Real::zero(), Real::one()),
                (Real::one(), Real::zero()),
                (Real::zero(), -Real::one()),
                (-Real::one(), Real::zero()),
            ]
        );
    }

    /// A two-unit cube has twelve native triangles and passes polygon-soup admission.
    #[test]
    fn constructors_return_native_hypermesh_geometry() {
        let mesh: TriangleMesh = cube(Real::from(2_u8)).expect("valid primitive fixture");
        assert_eq!(mesh.triangles.len(), 12);
        hypermesh::polygon_soup(&crate::MESH_CONTEXT, &[mesh.as_ref()])
            .expect("native cube must satisfy Hypermesh's input contract");
    }

    /// Maximal sample counts fail with typed capacity overflow for the tested families.
    #[test]
    fn primitive_sample_count_arithmetic_is_checked() {
        let mut results = vec![
            sphere(Real::one(), usize::MAX, 2),
            frustum(Real::one(), Real::one(), Real::one(), usize::MAX),
            arrow(Point3::origin(), Vector3::z(), usize::MAX, false),
        ];
        #[cfg(feature = "curve")]
        results.push(torus(Real::from(2_u8), Real::one(), usize::MAX, 3));
        for result in results.drain(..) {
            assert!(matches!(result, Err(ValidationError::CapacityOverflow)));
        }
    }

    /// Retained primitive/gear fixtures emit nonempty indexed and geometric edge
    /// closure, unique nondegenerate triangles and positive diagnostic volume.
    #[test]
    fn nominal_direct_solid_catalog_is_closed_and_consistently_indexed() {
        let one = Real::one();
        let two = Real::from(2_u8);
        let start = Point3::origin();
        let end = Point3::new(Real::zero(), Real::zero(), two.clone());
        let shapes = vec![
            cube(two.clone()).expect("valid primitive fixture"),
            cuboid(two.clone(), one.clone(), Real::from(3_u8))
                .expect("valid primitive fixture"),
            sphere(one.clone(), 12, 6).expect("valid primitive fixture"),
            cylinder(one.clone(), two.clone(), 12).expect("valid primitive fixture"),
            ellipsoid(two.clone(), one.clone(), one.clone(), 12, 6)
                .expect("valid primitive fixture"),
            frustum(one.clone(), two.clone(), two.clone(), 12)
                .expect("valid primitive fixture"),
            frustum(Real::zero(), one.clone(), two.clone(), 12)
                .expect("valid primitive fixture"),
            frustum_between(start.clone(), end.clone(), one.clone(), one.clone(), 12)
                .expect("valid primitive fixture"),
            octahedron(one.clone()).expect("valid primitive fixture"),
            icosahedron(one.clone()).expect("valid primitive fixture"),
            arrow(start, end.to_vector(), 12, false).expect("valid primitive fixture"),
        ];
        #[cfg(feature = "curve")]
        let shapes = {
            let mut shapes = shapes;
            shapes.extend([
                torus(two.clone(), one.clone(), 12, 8).expect("valid primitive fixture"),
                teardrop_cylinder(
                    two.clone(),
                    Real::from(3_u8),
                    one.clone(),
                    12,
                    crate::GeometryContext::STRICT,
                )
                .expect("teardrop extrusion")
                .into_value(),
                spur_gear_involute(
                    one.clone(),
                    16,
                    Real::from(20_u8),
                    Real::zero(),
                    Real::zero(),
                    3,
                    one.clone(),
                    crate::GeometryContext::STRICT,
                )
                .expect("involute gear extrusion")
                .into_value(),
                spur_gear_cycloid(
                    one.clone(),
                    16,
                    Real::one(),
                    Real::zero(),
                    3,
                    one.clone(),
                    crate::GeometryContext::STRICT,
                )
                .expect("cycloidal gear extrusion")
                .into_value(),
                helical_involute_gear(
                    one,
                    16,
                    Real::from(20_u8),
                    Real::zero(),
                    Real::zero(),
                    3,
                    Real::from(2_u8),
                    Real::from(15_u8),
                    3,
                    crate::GeometryContext::STRICT,
                )
                .expect("helical gear extrusion")
                .into_value(),
            ]);
            shapes
        };
        for (index, shape) in shapes.into_iter().enumerate() {
            assert!(!shape.triangles.is_empty(), "solid catalog entry {index}");
            assert!(
                shape.has_paired_indexed_edges().unwrap(),
                "closed indexed solid catalog entry {index}"
            );
            assert!(
                shape
                    .has_unique_nondegenerate_triangles(&crate::MESH_CONTEXT)
                    .expect("solid boundary predicate")
                    .into_value(),
                "solid catalog entry {index} contains duplicate or degenerate exact triangles"
            );
            assert!(
                shape
                    .has_paired_geometric_edges(&crate::MESH_CONTEXT)
                    .expect("solid boundary predicate")
                    .into_value(),
                "solid catalog entry {index} has invalid faces or unpaired geometric edges"
            );
            assert!(
                signed_volume(&shape) > 0.0,
                "outward solid catalog entry {index}"
            );
        }
    }

    /// Both arrow-tip placements and orientation-reversing cube transforms retain
    /// indexed edge pairing and positive diagnostic volume; collapsed scale fails.
    #[test]
    fn arrows_and_orientation_reversing_transforms_keep_outward_manifold_winding() {
        let defects = |mesh: &TriangleMesh| {
            let mut edges = std::collections::HashMap::<(usize, usize), (usize, isize)>::new();
            for triangle in mesh.triangles.iter() {
                for (a, b) in [
                    (triangle.v0, triangle.v1),
                    (triangle.v1, triangle.v2),
                    (triangle.v2, triangle.v0),
                ] {
                    let entry = edges.entry((a.min(b), a.max(b))).or_default();
                    entry.0 += 1;
                    entry.1 += if a < b { 1 } else { -1 };
                }
            }
            (
                edges.values().filter(|(count, _)| *count != 2).count(),
                edges
                    .values()
                    .filter(|(count, direction)| *count == 2 && *direction != 0)
                    .count(),
            )
        };
        let start = Point3::origin();
        let direction = Vector3::from_xyz(Real::zero(), Real::zero(), Real::from(5_u8));
        let ordinary = arrow(start.clone(), direction.clone(), 24, false)
            .expect("valid primitive fixture");
        assert!(
            ordinary.has_paired_indexed_edges().unwrap(),
            "ordinary defects: {:?}",
            defects(&ordinary)
        );
        assert!(signed_volume(&ordinary) > 0.0);
        let reflected_arrow =
            arrow(start, direction, 24, true).expect("valid primitive fixture");
        assert!(
            reflected_arrow.has_paired_indexed_edges().unwrap(),
            "mirrored defects: {:?}",
            defects(&reflected_arrow)
        );
        assert!(signed_volume(&reflected_arrow) > 0.0);

        let cube = cube(Real::from(2_u8)).expect("valid primitive fixture");
        assert!(scale(&cube, Real::zero(), Real::one(), Real::one()).is_err());
        assert!(matches!(
            scale(&cube, Real::zero(), Real::one(), Real::one()),
            Err(ValidationError::InvalidArguments)
        ));
        let reflected = scale(&cube, -Real::one(), Real::one(), Real::one()).unwrap();
        assert!(reflected.has_paired_indexed_edges().unwrap());
        assert!(signed_volume(&reflected) > 0.0);
        assert_eq!(
            reflected.triangles[0],
            Triangle::new(
                cube.triangles[0].v2,
                cube.triangles[0].v1,
                cube.triangles[0].v0,
            )
        );
        let plane = Plane::axis_aligned(0, Real::zero());
        let mirrored = mirror(&cube, &plane).unwrap();
        assert!(mirrored.has_paired_indexed_edges().unwrap());
        assert!(signed_volume(&mirrored) > 0.0);
    }

    /// Fluent cube union yields unique nondegenerate triangles, geometric edge
    /// closure and a result accepted again by native polygon-soup admission.
    #[test]
    fn fluent_boolean_returns_reusable_native_geometry() {
        let left = cube(Real::from(2_u8)).expect("valid primitive fixture");
        let right = cube(Real::from(2_u8))
            .expect("valid primitive fixture")
            .translated(Real::from(1_u8), Real::zero(), Real::zero())
            .expect("valid transform fixture");
        let result: TriangleMesh = left
            .try_union(&right)
            .expect("native cube union must be certified");
        assert!(!result.triangles.is_empty());
        assert!(
            result
                .has_unique_nondegenerate_triangles(&crate::MESH_CONTEXT)
                .unwrap()
                .into_value()
        );
        assert!(
            result
                .has_paired_geometric_edges(&crate::MESH_CONTEXT)
                .unwrap()
                .into_value()
        );
        hypermesh::polygon_soup(&crate::MESH_CONTEXT, &[result.as_ref()])
            .expect("native Boolean output must be reusable as Hypermesh input");
    }

    /// A planar golden-ratio quadrilateral admits a two-triangle native face.
    #[test]
    fn polyhedron_certifies_symbolically_planar_faces_before_normalization() {
        let phi = ((Real::one() + Real::from(5_u8).sqrt().expect("five is positive"))
            / Real::from(2_u8))
        .expect("two is nonzero");
        let points = [
            [Real::zero(), Real::zero(), Real::zero()],
            [Real::one(), Real::zero(), phi.clone()],
            [Real::one(), Real::one(), phi],
            [Real::zero(), Real::one(), Real::zero()],
        ];
        let face = [0, 1, 2, 3];

        let mesh = polyhedron(&points, &[&face])
            .expect("an exactly planar symbolic face must be accepted");

        assert_eq!(mesh.triangles.len(), 2);
    }

    /// Independently planar tilted caps produce valid triangle/edge checks, while
    /// a nonplanar upper section is rejected.
    #[test]
    fn loft_uses_each_cap_plane_and_rejects_nonplanar_sections() {
        let point = |x, y, z| Point3::new(Real::from(x), Real::from(y), Real::from(z));
        let bottom = vec![
            point(0, 0, 0),
            point(1, 0, 0),
            point(1, 1, 0),
            point(0, 1, 0),
        ];
        let tilted = vec![
            point(0, 0, 1),
            point(1, 0, 2),
            point(1, 1, 2),
            point(0, 1, 1),
        ];
        let tilted_loft = loft(&[bottom.clone(), tilted]).expect("independently planar caps");
        assert!(tilted_loft.has_paired_indexed_edges().unwrap());
        assert!(
            tilted_loft
                .has_unique_nondegenerate_triangles(&crate::MESH_CONTEXT)
                .unwrap()
                .into_value()
        );
        assert!(
            tilted_loft
                .has_paired_geometric_edges(&crate::MESH_CONTEXT)
                .unwrap()
                .into_value()
        );

        let nonplanar = vec![
            point(0, 0, 1),
            point(1, 0, 1),
            point(1, 1, 2),
            point(0, 1, 1),
        ];
        assert!(loft(&[bottom, nonplanar]).is_err());
    }
}
