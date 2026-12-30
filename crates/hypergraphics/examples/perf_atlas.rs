//! Performance atlas for Hypergraphics: the exact-to-`f64` render boundary,
//! camera projection and picking, exact backface orientation, and
//! triangulation and certified chord approximations for display.
//!
//! Covers vertex export (`to_render_vertices64`, `to_xyz_rgb_f64`), Hypermesh
//! import, point projection, the per-frame projection matrix after many exact
//! camera updates, a screen-resolution pick grid (`unproject_to_z0`),
//! triangle orientation against the eye (whole meshes and near-coplanar
//! eyes), earcut surface meshes, certified curve, path and region line
//! meshes, and grid construction.
//!
//! Axes: vertex, point, triangle, polygon-vertex, segment and hole count;
//! screen resolution (pixels per side); camera updates; flattening tolerance
//! (`2^-k`); distance of the eye to the triangle plane (`2^-k`); grid half
//! steps. Input kinds are coordinate representations (integer, binary64,
//! rational, irrational), polygon and curve shapes, and degenerate views.
//! The OpenGL backend needs a GPU context and is not timed.
//!
//! With `--resources`, results report `nodes` as their element count
//! (vertices, packed scalars, chords, projectable points, hits or front-facing triangles).
//! The frame sweep measures the source yaw, pitch and zoom expression graphs.
//! Exact mesh coordinates also contribute maximum expression depth and stored scalar payload width.
//!
//! Run through `scripts/perf-atlas/run.sh`, or directly:
//! `cargo run --release -p hypergraphics --all-features --example perf_atlas -- --out atlas.json [--quick] [--resources]`.
use std::{f64::consts::TAU, sync::Arc};

use hypercurve::{
    BezierFlatteningOptions, CubicBezier2, Curve2, CurveGeometry2, CurvePath2, CurveRegion2,
    CurveRegionLoopRole, FillRule, LineSeg2, Point2 as CurvePoint2, QuadraticBezier2,
};
use hypergraphics::camera::{project_point, unproject_to_z0};
use hypergraphics::{
    Certainty, CertifiedCurveLineMesh, Color3, ExactCamera, ExactMesh, ExactVertex, Point2, Point3,
    PredicatePolicy, Primitive, Projection64, Rational, Real, ScreenPoint, TriangleOrientation,
    TriangulationContext, Viewport, curve_line_mesh, curve_path_line_mesh, curve_region_line_mesh,
    grid_mesh, polygon_surface_mesh, triangle_mesh,
};
use hypermesh::{Triangle, TriangleMesh};
use perf_atlas::{Atlas, Checked, Outcome, Rng, Shape, Shaped, powers_of_two};

/// Heap accounting for `--resources` runs; only this atlas binary installs it.
#[global_allocator]
static ALLOCATOR: perf_atlas::CountingAllocator = perf_atlas::CountingAllocator;

/// Require a certified geometric decision wherever the display adapter consumes a predicate.
const STRICT: PredicatePolicy = PredicatePolicy::STRICT;

/// Labels for the four random XYZ generators used by export and projection.
const COORDINATE_KINDS: [&str; 4] = ["integer", "binary64", "rational", "irrational (+√2)"];

/// Embed a signed fixture integer exactly.
fn int(value: i64) -> Real {
    Real::from(value)
}

/// Build a rational fixture value from an integer numerator and a nonzero denominator.
fn frac(numerator: i64, denominator: u64) -> Real {
    Real::new(Rational::fraction(numerator, denominator).expect("nonzero denominator"))
}

/// Import the exact binary value of a finite display-space fixture coordinate.
fn dyadic(value: f64) -> Real {
    Real::try_from(value).expect("finite input")
}

/// Take the principal real square root of a nonnegative fixture integer.
fn sqrt(value: i64) -> Real {
    int(value).sqrt().expect("nonnegative radicand")
}

/// `2^-k` as an exact real.
fn pow2_neg(k: u32) -> Real {
    let mut out = Real::one();
    let mut left = k;
    while left > 0 {
        let step = left.min(62);
        out = (out / int(1 << step)).expect("nonzero power of two");
        left -= step;
    }
    out
}

/// A coordinate near `value` in one representation.
fn coordinate(kind: &str, value: f64, rng: &mut Rng) -> Real {
    match kind {
        "integer" => int(value.round() as i64),
        "binary64" => dyadic(value),
        "rational" => {
            let q = rng.range(1 << 10, 1 << 11);
            frac((value * q as f64).round() as i64, q as u64)
        }
        _ => int(value.round() as i64) + sqrt(2),
    }
}

/// Draw three independent coordinates near uniform samples in [−100, 100).
fn point(kind: &str, rng: &mut Rng) -> Point3 {
    let mut c = || {
        let value = rng.unit() * 200.0 - 100.0;
        coordinate(kind, value, rng)
    };
    let (x, y, z) = (c(), c(), c());
    Point3::new(x, y, z)
}

/// Return the fixed finite RGB triple shared by the mesh fixtures.
fn color() -> Color3 {
    Color3::new(0.2, 0.4, 0.8).expect("finite colour")
}

/// Generate exactly n independent vertices. Export also visits incomplete triangle tails.
fn vertices(kind: &str, n: usize, rng: &mut Rng) -> ExactMesh {
    ExactMesh::new(
        Primitive::Triangles,
        (0..n)
            .map(|_| ExactVertex::new(point(kind, rng), color()))
            .collect(),
    )
}

/// Use a 1920 by 1080 Y-down display with its origin at the top left.
fn viewport() -> Viewport {
    Viewport::new(0.0, 0.0, 1920.0, 1080.0).expect("finite viewport")
}

// ------------------------------------------------------------------ shapes

/// Sum per-coordinate graph sizes and take maximum depth and payload width.
/// Any walk truncated at 2^20 nodes suppresses the shape.
fn reals_shape<'a>(values: impl IntoIterator<Item = &'a Real>) -> Option<Shape> {
    perf_atlas::Shape::from_scalars(values, 1 << 20, perf_atlas::ScalarNodes::Sum)
}

/// Count exact vertices and measure their XYZ positions.
fn mesh_shape(mesh: &ExactMesh) -> Option<Shape> {
    Some(Shape {
        nodes: mesh.vertex_count() as u64,
        ..reals_shape(
            mesh.vertices()
                .iter()
                .flat_map(|v| [&v.position.x, &v.position.y, &v.position.z]),
        )?
    })
}

/// Measure the retained vertices only after successful mesh construction.
fn mesh_result_shape(result: &Checked<ExactMesh>) -> Option<Shape> {
    mesh_shape(result.as_ref().ok()?)
}

/// Count line segments and measure their exact mesh vertex coordinates.
fn line_mesh_shape(result: &Checked<CertifiedCurveLineMesh>) -> Option<Shape> {
    let mesh = result.as_ref().ok()?;
    Some(Shape {
        nodes: mesh.segment_count() as u64,
        ..mesh_shape(mesh.mesh())?
    })
}

/// Record the successful count, including zero. Failed passes have no element count.
fn count_shape(result: &Checked<usize>) -> Option<Shape> {
    Some(Shape {
        nodes: *result.as_ref().ok()? as u64,
        ..Shape::default()
    })
}

/// Keep the exported allocation live through resource measurement and count its elements.
fn exported<T>(result: hypergraphics::Result<Vec<T>>) -> Shaped<hypergraphics::Result<Vec<T>>> {
    Shaped::new(result, |result| {
        Some(Shape {
            nodes: result.as_ref().ok()?.len() as u64,
            ..Shape::default()
        })
    })
}

/// A lowered camera with the exact state it was lowered from.
struct Frame {
    /// Lowered display matrix or the camera validation error.
    projection: hypergraphics::Result<Projection64>,
    /// Shared source state for deferred expression measurements.
    camera: Arc<ExactCamera>,
}

impl Outcome for Frame {
    /// Report whether the validated finite matrix was produced.
    fn succeeded(&self) -> bool {
        self.projection.is_ok()
    }
    /// Preserve the lowering error in the atlas row.
    fn reason(&self) -> Option<String> {
        self.projection
            .as_ref()
            .err()
            .map(|error| format!("{error:?}"))
    }
    /// Measure the three changing exact parameters after a successful lowering.
    fn shape(&self) -> Option<Shape> {
        self.projection.as_ref().ok()?;
        let c = &self.camera;
        reals_shape([&c.yaw, &c.pitch, &c.zoom])
    }
}

// ----------------------------------------------------------------- meshes

/// A closed cube surface with `k` x `k` quads per face, as an exact
/// triangle mesh together with its exact edge length.
fn cube_mesh(kind: &str, k: usize) -> (ExactMesh, Real) {
    let k = k.max(1) as i64;
    let scale = sqrt(2);
    let at = |i: i64| -> Real {
        match kind {
            "rational" => frac(i, k as u64),
            "irrational (×√2)" => int(i) * scale.clone(),
            "binary64" => dyadic(i as f64 * 0.1),
            _ => int(i),
        }
    };
    let faces = [
        (2, 0, 1, 0),
        (2, k, 0, 1),
        (1, 0, 0, 2),
        (1, k, 2, 0),
        (0, 0, 2, 1),
        (0, k, 1, 2),
    ];
    let mut out = Vec::with_capacity((36 * k * k) as usize);
    for (axis, value, u, v) in faces {
        let p = |i: i64, j: i64| {
            let mut c = [0i64; 3];
            c[axis] = value;
            c[u] = i;
            c[v] = j;
            ExactVertex::new(Point3::new(at(c[0]), at(c[1]), at(c[2])), color())
        };
        for i in 0..k {
            for j in 0..k {
                out.extend([p(i, j), p(i + 1, j), p(i + 1, j + 1)]);
                out.extend([p(i, j), p(i + 1, j + 1), p(i, j + 1)]);
            }
        }
    }
    (ExactMesh::new(Primitive::Triangles, out), at(k))
}

/// `n` triangles in the planes z = 0 or x = 0: an eye on both planes is
/// exactly coplanar with every triangle.
fn coplanar_mesh(n: usize) -> ExactMesh {
    let mut out = Vec::with_capacity(3 * n);
    for i in 0..n as i64 {
        let p =
            |x: i64, y: i64, z: i64| ExactVertex::new(Point3::new(int(x), int(y), int(z)), color());
        if i % 2 == 0 {
            out.extend([p(i, 0, 0), p(i + 1, 0, 0), p(i, 1, 0)]);
        } else {
            out.extend([p(0, i, 0), p(0, i + 1, 0), p(0, i, 1)]);
        }
    }
    ExactMesh::new(Primitive::Triangles, out)
}

/// Place the eye three edge lengths above the cube base, or on both test planes.
fn orientation_input(kind: &str, triangles: usize) -> (ExactMesh, Point3) {
    let k = ((triangles as f64 / 12.0).sqrt().round() as usize).max(1);
    match kind {
        "eye in triangle planes" => (
            coplanar_mesh(triangles),
            Point3::new(Real::zero(), int(-5), Real::zero()),
        ),
        _ => {
            let (mesh, edge) = cube_mesh(kind, k);
            let middle = edge.clone() * frac(1, 2);
            (mesh, Point3::new(middle.clone(), middle, int(3) * edge))
        }
    }
}

/// Count triangles whose outward normal points toward the eye. With orient3(a,b,c,eye) those have negative sign.
fn orient_all(mesh: &ExactMesh, eye: &Point3) -> Checked<usize> {
    let mut facing = 0;
    for t in 0..mesh.triangle_count() {
        match mesh
            .triangle_orientation_against(t, eye, STRICT)
            .map_err(|e| format!("{e:?}"))?
        {
            TriangleOrientation::Negative(Certainty::Exact | Certainty::Filtered) => facing += 1,
            TriangleOrientation::Positive(Certainty::Exact | Certainty::Filtered)
            | TriangleOrientation::Coplanar(Certainty::Exact | Certainty::Filtered) => {}
            other => return Err(format!("{other:?}")),
        }
    }
    Ok(facing)
}

/// For a counter-clockwise XY triangle, an eye above its plane must certify a negative determinant.
fn check_eye_above(mesh: &ExactMesh, eye: &Point3) -> Checked<()> {
    match mesh.triangle_orientation_against(0, eye, STRICT) {
        Ok(TriangleOrientation::Negative(Certainty::Exact | Certainty::Filtered)) => Ok(()),
        other => Err(format!(
            "expected certified negative orientation, got {other:?}"
        )),
    }
}

// ------------------------------------------------------------ tessellation

/// Build integer fixtures with at least four vertices. Ring coordinates are rounded
/// onto a lattice. Square-hole inputs count all vertices and need a multiple of
/// four starting at eight. Hole starts index the clockwise inner rings.
fn polygon(kind: &str, n: usize, rng: &mut Rng) -> (Vec<Point2>, Vec<usize>) {
    let n = n.max(4);
    // At fixed radius, lattice rounding can reverse the shortest turns as n grows.
    let frame = if kind == "convex" {
        (1i64 << 20).max((n as i64).pow(2) / 4)
    } else {
        1i64 << 20
    };
    let c = frame / 2;
    let p = |x: i64, y: i64| Point2::new(int(x), int(y));
    match kind {
        "convex" | "star" | "rounded ring with reflex vertices" => {
            let points = (0..n)
                .map(|i| {
                    let theta = TAU * i as f64 / n as f64;
                    let r = if kind == "star" {
                        rng.range(frame / 8, frame / 2) as f64
                    } else {
                        (frame / 2) as f64
                    };
                    p(
                        c + (r * theta.cos()).round() as i64,
                        c + (r * theta.sin()).round() as i64,
                    )
                })
                .collect();
            (points, Vec::new())
        }
        "comb" => {
            let teeth = n - 2;
            let w = (frame / teeth as i64).max(1);
            let mut out: Vec<Point2> = (0..teeth as i64)
                .map(|i| p(i * w, if i % 2 == 0 { 0 } else { frame / 4 }))
                .collect();
            out.push(p((teeth as i64 - 1) * w, frame / 2));
            out.push(p(0, frame / 2));
            (out, Vec::new())
        }
        _ => {
            // A square with (n - 4) / 4 clockwise square holes on a grid.
            assert!(n >= 8 && n.is_multiple_of(4));
            let holes = (n - 4) / 4;
            let g = (holes as f64).sqrt().ceil() as i64;
            let cell = frame / g;
            let mut out = vec![p(0, 0), p(frame, 0), p(frame, frame), p(0, frame)];
            let mut starts = Vec::with_capacity(holes);
            for j in 0..holes as i64 {
                let (x0, y0) = ((j % g) * cell, (j / g) * cell);
                let (a, b) = (cell / 4, cell * 3 / 4);
                starts.push(out.len());
                out.extend([
                    p(x0 + a, y0 + a),
                    p(x0 + a, y0 + b),
                    p(x0 + b, y0 + b),
                    p(x0 + b, y0 + a),
                ]);
            }
            (out, starts)
        }
    }
}

/// Build an exact polynomial span. The cusp cubic has zero velocity at parameter 1/2.
fn curve(kind: &str) -> Curve2 {
    let q = |x: i64, y: i64| CurvePoint2::from_values(x, y);
    Curve2::try_from(match kind {
        "quadratic" => {
            CurveGeometry2::QuadraticBezier(QuadraticBezier2::new(q(0, 0), q(50, 100), q(100, 0)))
        }
        "cubic (rational controls)" => CurveGeometry2::CubicBezier(CubicBezier2::new(
            q(0, 0),
            CurvePoint2::new(frac(100, 3), frac(200, 7)),
            CurvePoint2::new(frac(200, 3), frac(-100, 9)),
            q(100, 0),
        )),
        "cubic with cusp" => CurveGeometry2::CubicBezier(CubicBezier2::new(
            q(0, 0),
            q(100, 100),
            q(0, 100),
            q(100, 0),
        )),
        _ => CurveGeometry2::CubicBezier(CubicBezier2::new(
            q(0, 0),
            q(0, 100),
            q(100, 100),
            q(100, 0),
        )),
    })
    .unwrap()
}

/// Join distinct exact endpoints in traversal order.
fn line(start: CurvePoint2, end: CurvePoint2) -> Curve2 {
    Curve2::try_from(CurveGeometry2::Line(
        LineSeg2::try_new(start, end).expect("nondegenerate segment"),
    ))
    .unwrap()
}

/// A connected path of `n` pieces along x.
fn path(kind: &str, n: usize) -> CurvePath2 {
    let q = |x: i64, y: i64| CurvePoint2::from_values(x, y);
    let pieces = (0..n as i64)
        .map(|i| {
            let x = 10 * i;
            let cubic = || {
                Curve2::try_from(CurveGeometry2::CubicBezier(CubicBezier2::new(
                    q(x, 0),
                    q(x + 3, 6),
                    q(x + 7, -6),
                    q(x + 10, 0),
                )))
                .unwrap()
            };
            match kind {
                "lines" => line(q(x, 0), q(x + 10, 0)),
                "cubic chain" => cubic(),
                _ if i % 2 == 0 => line(q(x, 0), q(x + 10, 0)),
                _ => cubic(),
            }
        })
        .collect();
    CurvePath2::try_new(pieces).expect("connected path")
}

/// A material outline with one cubic side and `holes` square holes.
fn region(holes: usize) -> CurveRegion2 {
    let g = (holes as f64).sqrt().ceil().max(1.0) as i64;
    let s = 3 * g;
    let q = |x: i64, y: i64| CurvePoint2::from_values(x, y);
    let outer = CurvePath2::try_new(vec![
        line(q(0, 0), q(s, 0)),
        Curve2::try_from(CurveGeometry2::CubicBezier(CubicBezier2::new(
            q(s, 0),
            q(s + 2, g),
            q(s + 2, 2 * g),
            q(s, s),
        )))
        .unwrap(),
        line(q(s, s), q(0, s)),
        line(q(0, s), q(0, 0)),
    ])
    .expect("closed outline");
    let mut paths = vec![outer];
    for j in 0..holes as i64 {
        let (x, y) = (3 * (j % g) + 1, 3 * (j / g) + 1);
        paths.push(
            CurvePath2::try_new(vec![
                line(q(x, y), q(x, y + 1)),
                line(q(x, y + 1), q(x + 1, y + 1)),
                line(q(x + 1, y + 1), q(x + 1, y)),
                line(q(x + 1, y), q(x, y)),
            ])
            .expect("closed hole"),
        );
    }
    let mut roles = vec![CurveRegionLoopRole::Material];
    roles.extend(std::iter::repeat_n(CurveRegionLoopRole::Hole, holes));
    let rules = vec![FillRule::NonZero; holes + 1];
    CurveRegion2::try_from_boundary_paths_with_loop_semantics(&paths, &roles, &rules)
        .expect("valid region")
}

/// Request chord error at most 2^-k with a subdivision depth limit of 64.
fn flattening(k: u32) -> BezierFlatteningOptions {
    BezierFlatteningOptions::try_new(pow2_neg(k), 64).expect("positive tolerance")
}

/// An exact camera after `n` orbit and zoom updates of one kind.
fn camera_after(kind: &str, n: usize) -> ExactCamera {
    let mut camera = ExactCamera::default();
    let (yaw, pitch, zoom) = match kind {
        "dyadic orbit, zoom 2" => (dyadic(0.0625), dyadic(-0.015625), int(2)),
        "rational orbit, zoom 3/2" => (frac(1, 10), frac(-1, 30), frac(3, 2)),
        _ => (
            (Real::pi() / int(180)).expect("nonzero"),
            (Real::pi() / int(-720)).expect("nonzero"),
            sqrt(2),
        ),
    };
    for i in 0..n {
        // Alternate the pitch and zoom directions so the camera stays in its
        // valid domain while its exact state keeps accumulating.
        let (pitch, factor) = if i % 2 == 0 {
            (pitch.clone(), zoom.clone())
        } else {
            (
                -pitch.clone(),
                (Real::one() / zoom.clone()).expect("nonzero"),
            )
        };
        camera.orbit(yaw.clone(), pitch);
        camera
            .zoom_by(factor, STRICT)
            .expect("positive zoom factor");
    }
    camera
}

/// Set the view angle relative to the XY ground plane, with zero pitch looking along −Z.
fn pick_camera(kind: &str) -> ExactCamera {
    let mut camera = ExactCamera::default();
    match kind {
        "top-down" => camera.pitch = Real::zero(),
        "grazing (1° above ground)" => {
            camera.pitch = (int(-89) * Real::pi() / int(180)).expect("nonzero")
        }
        _ => {}
    }
    camera
}

/// Register CPU display operations and emit the selected timing or resource sweeps.
fn main() {
    let mut atlas = Atlas::from_args("hypergraphics");

    let triangle_counts: Vec<f64> = (0..=6)
        .map(|e| {
            let k = 1usize << e;
            12.0 * (k * k) as f64
        })
        .collect();
    export_sweeps(&mut atlas, &triangle_counts);
    camera_sweeps(&mut atlas);
    orientation_sweeps(&mut atlas, &triangle_counts);
    tessellation_sweeps(&mut atlas);
    atlas.finish();
}

/// Export finite display coordinates and expand indexed triangle inputs into scene vertices.
fn export_sweeps(atlas: &mut Atlas, triangle_counts: &[f64]) {
    atlas.operation(
        "export",
        "render vertex export",
        "vertex count",
        "Lower an exact mesh's vertices to f64 render vertices (the explicit lossy display boundary).",
    );
    for kind in COORDINATE_KINDS {
        atlas.sweep(
            kind,
            &powers_of_two(0, 16),
            |n, rng| vertices(kind, n as usize, rng),
            |mesh| exported(mesh.to_render_vertices64()),
        );
    }

    atlas.operation(
        "export",
        "interleaved xyz/rgb export",
        "vertex count",
        "Lower an exact mesh to one interleaved f64 xyz/rgb buffer.",
    );
    for kind in ["rational", "irrational (+√2)"] {
        atlas.sweep(
            kind,
            &powers_of_two(0, 16),
            |n, rng| vertices(kind, n as usize, rng),
            |mesh| exported(mesh.to_xyz_rgb_f64()),
        );
    }

    atlas.operation(
        "export",
        "Hypermesh scene import",
        "triangle count",
        "Convert an indexed exact Hypermesh mesh into an exact scene mesh (three vertices per triangle).",
    );
    for kind in ["integer", "rational"] {
        atlas.sweep(
            kind,
            triangle_counts,
            |m, _| {
                let k = ((m / 12.0).sqrt().round() as usize).max(1);
                let (soup, _) = cube_mesh(kind, k);
                let positions: Vec<Point3> =
                    soup.vertices().iter().map(|v| v.position.clone()).collect();
                let triangles = (0..positions.len() / 3)
                    .map(|t| Triangle::new(3 * t, 3 * t + 1, 3 * t + 2))
                    .collect();
                TriangleMesh::new(positions, triangles)
            },
            |mesh| {
                Shaped::new(
                    triangle_mesh(mesh, color()).map_err(|e| format!("{e:?}")),
                    mesh_result_shape,
                )
            },
        );
    }
}

/// Measure camera lowering, projectable point counts and forward-ray ground hits.
fn camera_sweeps(atlas: &mut Atlas) {
    atlas.operation(
        "camera",
        "project points",
        "point count",
        "Lower the default orbit camera to an f64 projection and project n exact world points to the screen.",
    );
    for kind in COORDINATE_KINDS {
        atlas.sweep(
            kind,
            &powers_of_two(0, 14),
            |n, rng| {
                (0..n as usize)
                    .map(|_| point(kind, rng))
                    .collect::<Vec<_>>()
            },
            |points| {
                Shaped::new(
                    (|| {
                        let viewport = viewport();
                        let projection = ExactCamera::default()
                            .projection64(viewport, STRICT)
                            .map_err(|e| format!("{e:?}"))?;
                        let mut projectable = 0usize;
                        for p in points {
                            if project_point(&projection, viewport, p)
                                .map_err(|e| format!("{e:?}"))?
                                .is_some()
                            {
                                projectable += 1;
                            }
                        }
                        Ok(projectable)
                    })(),
                    count_shape,
                )
            },
        );
    }

    atlas.operation(
        "camera",
        "projection after camera updates",
        "camera updates",
        "Lower an exact camera to its f64 projection after n exact orbit and zoom updates: the per-frame cost of an interactive session's accumulated exact state.",
    );
    for kind in [
        "dyadic orbit, zoom 2",
        "rational orbit, zoom 3/2",
        "irrational orbit (π/180), zoom √2",
    ] {
        atlas.sweep(
            kind,
            &powers_of_two(0, 12),
            |n, _| Arc::new(camera_after(kind, n as usize)),
            |camera| Frame {
                projection: camera.projection64(viewport(), STRICT),
                camera: camera.clone(),
            },
        );
    }

    atlas.operation(
        "camera",
        "pick grid (unproject to z = 0)",
        "resolution (pixels per side)",
        "Unproject every pixel centre of an r x r screen grid onto the ground plane, as a picking or ray-cast pass does.",
    );
    for kind in ["default orbit", "top-down", "grazing (1° above ground)"] {
        atlas.sweep(
            kind,
            &powers_of_two(1, 11),
            |r, _| {
                let viewport = Viewport::new(0.0, 0.0, r, r).expect("finite viewport");
                let projection = pick_camera(kind)
                    .projection64(viewport, STRICT)
                    .expect("valid camera");
                (projection, viewport, r as usize)
            },
            |(projection, viewport, r)| {
                let pass = || -> Checked<usize> {
                    let mut hits = 0usize;
                    for y in 0..*r {
                        for x in 0..*r {
                            let screen = ScreenPoint::new(x as f64 + 0.5, y as f64 + 0.5)
                                .map_err(|e| format!("{e:?}"))?;
                            if unproject_to_z0(projection, *viewport, screen)
                                .map_err(|e| format!("{e:?}"))?
                                .is_some()
                            {
                                hits += 1;
                            }
                        }
                    }
                    Ok(hits)
                };
                Shaped::new(pass(), count_shape)
            },
        );
    }
}

/// Measure cold triangle orientations across counts and shrinking positive plane distances.
fn orientation_sweeps(atlas: &mut Atlas, triangle_counts: &[f64]) {
    atlas.operation(
        "visibility",
        "backface orientation",
        "triangle count",
        "Classify every triangle of a fresh mesh against the eye with the exact orientation predicate (the mesh's orientation cache starts empty).",
    );
    for kind in [
        "integer",
        "rational",
        "irrational (×√2)",
        "eye in triangle planes",
    ] {
        atlas.sweep(
            kind,
            triangle_counts,
            |m, _| orientation_input(kind, m as usize),
            |(mesh, eye)| Shaped::new(orient_all(mesh, eye), count_shape),
        );
    }

    let ks: Vec<f64> = (0..=256).step_by(16).map(f64::from).collect();
    atlas.operation(
        "visibility",
        "orientation near coplanar eye",
        "eye distance to plane (2^-k)",
        "Orient one large triangle against an eye 2^-k above its plane, in an integer, rational or irrational (√2-offset) frame.",
    );
    for kind in ["integer", "rational", "irrational (+√2)"] {
        atlas.sweep(
            kind,
            &ks,
            |k, _| {
                let offset = match kind {
                    "rational" => frac(1, 3),
                    "irrational (+√2)" => sqrt(2),
                    _ => Real::zero(),
                };
                let p = |x: i64, y: i64| {
                    ExactVertex::new(Point3::new(int(x), int(y), offset.clone()), color())
                };
                let mesh = ExactMesh::new(
                    Primitive::Triangles,
                    vec![p(0, 0), p(1 << 20, 0), p(0, 1 << 20)],
                );
                let eye = Point3::new(int(3), int(5), offset.clone() + pow2_neg(k as u32));
                (mesh, eye)
            },
            |(mesh, eye)| check_eye_above(mesh, eye),
        );
    }
}

/// Measure polygon triangulation, certified curve displays and packed grid exports.
fn tessellation_sweeps(atlas: &mut Atlas) {
    let context = TriangulationContext::new(STRICT);
    atlas.operation(
        "tessellation",
        "polygon surface mesh",
        "polygon vertex count",
        "Triangulate an exact integer polygon (earcut via Hypertri) into a surface mesh at z = 0.",
    );
    for kind in [
        "convex",
        "star",
        "comb",
        "square with holes",
        "rounded ring with reflex vertices",
    ] {
        let mut counts = powers_of_two(2, 12);
        if kind == "square with holes" {
            for vertices in &mut counts {
                *vertices += 4.0;
            }
        }
        if kind == "rounded ring with reflex vertices" {
            counts = vec![4096.0];
        }
        atlas.sweep(
            kind,
            &counts,
            |n, rng| polygon(kind, n as usize, rng),
            |(points, holes)| {
                Shaped::new(
                    polygon_surface_mesh(&context, points, holes, Real::zero(), color()),
                    |result| mesh_shape(&result.as_ref().ok()?.value),
                )
            },
        );
    }

    atlas.operation(
        "tessellation",
        "curve line mesh by tolerance",
        "flattening tolerance (2^-k)",
        "Certified flattening of one 100-unit curve into an exact line mesh within 2^-k, with retained chord-error evidence.",
    );
    for kind in [
        "cubic",
        "cubic (rational controls)",
        "quadratic",
        "cubic with cusp",
    ] {
        atlas.sweep(
            kind,
            &(0..=32).step_by(2).map(f64::from).collect::<Vec<_>>(),
            |k, _| (curve(kind), flattening(k as u32)),
            |(c, options)| {
                Shaped::new(
                    curve_line_mesh(c, options, STRICT, Real::zero(), color())
                        .map_err(|e| format!("{e:?}")),
                    line_mesh_shape,
                )
            },
        );
    }

    atlas.operation(
        "tessellation",
        "curve path line mesh",
        "segment count",
        "Certified flattening of a connected path of n pieces within 2^-8 into one line mesh.",
    );
    for kind in ["lines", "cubic chain", "mixed"] {
        atlas.sweep(
            kind,
            &powers_of_two(0, 10),
            |n, _| (path(kind, n as usize), flattening(8)),
            |(p, options)| {
                Shaped::new(
                    curve_path_line_mesh(p, options, STRICT, Real::zero(), color())
                        .map_err(|e| format!("{e:?}")),
                    line_mesh_shape,
                )
            },
        );
    }

    atlas.operation(
        "tessellation",
        "curve region line mesh",
        "hole count",
        "Materialize a region's boundary loops and material/hole roles, then flatten every loop within 2^-6 into one role-coloured line mesh.",
    );
    atlas.sweep(
        "square holes",
        &powers_of_two(0, 8),
        |n, _| region(n as usize),
        |r| {
            Shaped::new(
                curve_region_line_mesh(
                    r,
                    &flattening(6),
                    STRICT,
                    Real::zero(),
                    Color3::GREEN,
                    Color3::RED,
                ),
                |result| {
                    let region = result.as_ref().ok()?;
                    Some(Shape {
                        nodes: region.segment_count() as u64,
                        ..mesh_shape(region.mesh())?
                    })
                },
            )
        },
    );

    atlas.operation(
        "tessellation",
        "grid mesh and export",
        "grid half steps",
        "Build an exact square grid of 2h+1 lines per axis and lower it to an interleaved f64 buffer.",
    );
    for kind in [
        "integer step",
        "rational step (1/3)",
        "irrational step (√2)",
    ] {
        atlas.sweep(
            kind,
            &powers_of_two(0, 12),
            |h, _| {
                let step = match kind {
                    "rational step (1/3)" => frac(1, 3),
                    "irrational step (√2)" => sqrt(2),
                    _ => int(5),
                };
                (h as u32, step)
            },
            |(h, step)| {
                exported(
                    grid_mesh(*h, step.clone(), color()).and_then(|mesh| mesh.to_xyz_rgb_f64()),
                )
            },
        );
    }
}

/// Independent geometric expectations for the inputs advertised by the atlas.
#[cfg(test)]
mod tests {
    use super::*;

    /// Only the upper face points toward an eye above the interior of its square.
    #[test]
    fn cube_has_one_front_face_at_every_coordinate_scale() {
        for kind in ["integer", "binary64", "rational", "irrational (×√2)"] {
            for k in [1, 4] {
                let (mesh, eye) = orientation_input(kind, 12 * k * k);
                assert_eq!(orient_all(&mesh, &eye).unwrap(), 2 * k * k, "{kind}, k={k}");
            }
        }
    }

    /// The reported total includes both the material ring and each four-vertex hole.
    #[test]
    fn polygon_magnitude_includes_outer_ring() {
        for n in [8, 20, 4100] {
            let (points, starts) = polygon("square with holes", n, &mut Rng::new(1));
            assert_eq!(points.len(), n);
            assert_eq!(starts, (4..n).step_by(4).collect::<Vec<_>>());
        }
    }

    /// At normal incidence, equal steps along world X and Y project to equal lengths.
    #[test]
    fn top_down_view_preserves_equal_ground_steps() {
        let view = viewport();
        let matrix = pick_camera("top-down").projection64(view, STRICT).unwrap();
        let project = |x, y| {
            project_point(&matrix, view, &Point3::new(int(x), int(y), int(0)))
                .unwrap()
                .unwrap()
        };
        let origin = project(0, 0);
        let dx = project(1, 0).x() - origin.x();
        let dy = origin.y() - project(0, 1).y();
        assert!(dx > 1.0 && (dx - dy).abs() < 1e-10);
    }

    /// The near-plane success criterion excludes reversed and coplanar queries at the smallest tested gap.
    #[test]
    fn above_plane_requires_the_certified_side() {
        let mesh = coplanar_mesh(1);
        for (height, expected) in [
            (pow2_neg(256), true),
            (-pow2_neg(256), false),
            (int(0), false),
        ] {
            let result = check_eye_above(&mesh, &Point3::new(int(0), int(0), height));
            assert_eq!(result.is_ok(), expected);
            assert_eq!(result.reason().is_some(), !expected);
        }
    }

    /// Integer turns expose concavities introduced when the finest ring is rounded to the grid.
    #[test]
    fn convex_series_has_strict_left_turns_at_full_resolution() {
        let (ring, _) = polygon("convex", 4096, &mut Rng::new(1));
        assert!(ring_turns(&ring).all(|turn| turn > 0));
        let (original, _) = polygon("rounded ring with reflex vertices", 4096, &mut Rng::new(1));
        assert!(ring_turns(&original).any(|turn| turn < 0));
        assert!(ring_turns(&original).any(|turn| turn == 0));
    }

    /// Compute signed twice-areas from the exact small integer coordinates of the atlas rings.
    fn ring_turns(ring: &[Point2]) -> impl Iterator<Item = i64> + '_ {
        let xy = |index: usize| {
            let p = &ring[index % ring.len()];
            let integer =
                |value: &Real| i64::try_from(value.exact_rational_ref().unwrap().clone()).unwrap();
            (integer(&p.x), integer(&p.y))
        };
        (0..ring.len()).map(move |i| {
            let (a, b, c) = (xy(i), xy(i + 1), xy(i + 2));
            (b.0 - a.0) * (c.1 - b.1) - (b.1 - a.1) * (c.0 - b.0)
        })
    }

    /// A one-degree camera sees the ground below the horizon and misses it above.
    #[test]
    fn grazing_view_straddles_the_horizon() {
        let view = viewport();
        let projection = pick_camera("grazing (1° above ground)")
            .projection64(view, STRICT)
            .unwrap();
        for (y, hits) in [(0.5, false), (540.0, true), (1079.5, true)] {
            let screen = ScreenPoint::new(960.0, y).unwrap();
            assert_eq!(
                unproject_to_z0(&projection, view, screen)
                    .unwrap()
                    .is_some(),
                hits
            );
        }
    }

    /// A grid exports two independent line families and six packed scalars per vertex.
    #[test]
    fn grid_shape_counts_the_retained_output_elements() {
        let mesh = grid_mesh(2, int(5), color()).unwrap();
        let vertices = exported(mesh.to_render_vertices64());
        let buffer = exported(mesh.to_xyz_rgb_f64());
        assert_eq!(vertices.shape().unwrap().nodes, 20);
        assert_eq!(buffer.shape().unwrap().nodes, 120);
        assert_eq!(
            &buffer.value.unwrap()[..3],
            vertices.value.unwrap()[0].position()
        );
        let failed = exported::<f64>(Err(hypergraphics::Error::RequiresTriangles));
        assert!(failed.shape().is_none());
        assert!(failed.reason().is_some());
    }
}
