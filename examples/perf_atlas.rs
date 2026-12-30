//! Performance and resource atlas for csgrs: the CAD/CAM workflows built on
//! the native Hyper geometry crates.
//!
//! Covered, in workflow order:
//! - sketching: profile primitives (gears), 2D Booleans of independently
//!   sized regions, plates with growing hole counts, offsetting (round,
//!   miter, inward and outward) and triangulation;
//! - solid construction: extrude, twisted extrude, revolve, sweep along a
//!   helix, loft, and mesh primitives (sphere, cylinder, torus, spur gear);
//! - solid Booleans: an independently sized operand grid, and drilled plates
//!   evaluated eagerly or as one lazy `SolidExpr` program (linear or balanced);
//! - manufacturing queries: slicing (single slices and layer stacks into
//!   filled regions), XY flattening, exact mass properties, rounding by
//!   Minkowski sum, sampled SDF, gyroid infill and metaball solids, Hershey
//!   engraving text, and grid patterning;
//! - interchange: STL (binary and ASCII), OBJ, PLY, AMF, glTF and DXF export
//!   with output sizes, STL/OBJ/glTF import, and SVG/Gerber 2D round trips;
//! - scalar backends: the `adapter` facade over raw `Real`, `f32`, `f64` and
//!   `i128` scalars;
//! - grammar caches: the same primitive with the default cache and with
//!   caching disabled.
//!
//! Axes are segment, tooth, hole, layer, slice, sample or triangle counts as
//! labelled. Every operation except the cache probe runs with grammar caches
//! disabled on the calling thread. Geometry inputs may still share scalar
//! graphs and native caches. The cache group uses the default grammar policy
//! except for its explicitly disabled series. With `--resources`, meshes report `Shape { nodes:
//! triangles, depth: deepest coordinate expression, bits: largest stored
//! coordinate rational }`; regions report boundary fragments; lazy CSG
//! programs report their expression depth; exports report output bytes as
//! nodes. A truncated coordinate walk yields no mesh shape. Region depth counts
//! retained loops; stack depth counts slices. Resource residue measures net
//! surviving allocations across the call and drop, including active caches.
//!
//! Strict mesh and region operations concern their represented geometry.
//! Circles, involutes and spheres here have sampled straight edges or planar
//! faces. Helix and loft fixtures import finite binary64 coordinates. Export
//! and import exercise each format's coordinate representation and validation;
//! elapsed time or a successful parse alone supplies no source-fidelity bound.
//!
//! Run through `scripts/perf-atlas/run.sh`, or directly:
//! `cargo run --release -p csgrs --all-features --example perf_atlas -- --out atlas.json [--quick] [--resources]`.
use std::collections::HashMap;
use std::f64::consts::TAU;

use csgrs::adapter::{
    AdapterResult, F32, F64, I128, IndexedMeshBuffers, RawReal, ScalarAdapter, ScalarMesh,
};
use csgrs::curve::{self, hershey};
use csgrs::io::{amf, dxf, gerber, gltf, obj, ply, stl, svg};
use csgrs::solid::cache::{self, CachePolicy};
use csgrs::solid::{self, SolidExt};
use csgrs::{
    GeometryCertainty, GeometryContext, GeometryOutcome, Real, SolidExpr, TriangleMesh,
};
use hypercurve::{BooleanOp as RegionOp, CurveRegion2, OffsetCornerStyle2};
use hyperlattice::Point3;
use hypermesh::BooleanOp;
use perf_atlas::{Atlas, Shape, Shaped, powers_of_two};

/// Heap accounting for `--resources` runs; only this atlas binary installs it.
#[global_allocator]
static ALLOCATOR: perf_atlas::CountingAllocator = perf_atlas::CountingAllocator;

/// Require certified local decisions for the receipt-bearing grammar workloads.
const STRICT: GeometryContext = GeometryContext::STRICT;

/// Embed a signed fixture integer exactly.
fn r(value: i64) -> Real {
    Real::from(value)
}

/// Embed a finite binary64 fixture coordinate as its exact binary value.
fn f(value: f64) -> Real {
    Real::try_from(value).expect("finite coordinate")
}

/// Form an exact fixture quotient; the denominator must be nonzero.
fn ratio(numerator: i64, denominator: i64) -> Real {
    (r(numerator) / r(denominator)).expect("nonzero denominator")
}

/// Use the exact binary values of three finite host coordinates.
fn p3(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(f(x), f(y), f(z))
}

/// Build an input once per magnitude, then hand out copies of it.
fn memo<V: Clone>(cache: &mut HashMap<u64, V>, key: f64, build: impl FnOnce() -> V) -> V {
    cache.entry(key.to_bits()).or_insert_with(build).clone()
}

/// Translate one unit along X to provide a fresh region while preserving the loop layout.
fn fresh_region(region: &CurveRegion2) -> CurveRegion2 {
    curve::translated(region, 1, 0, csgrs::GeometryContext::STRICT)
        .and_then(csgrs::GeometryOutcome::require_certified)
        .expect("finite translation")
}

/// Take independent maxima over explicit XYZ coordinate graphs, with 4,096 nodes per walk.
fn coordinate_shape<'a>(points: impl IntoIterator<Item = &'a Point3>) -> Option<Shape> {
    Shape::from_scalars(
        points.into_iter().flat_map(|p| [&p.x, &p.y, &p.z]),
        1 << 12,
        perf_atlas::ScalarNodes::Maximum,
    )
}

/// Count output triangles and report maximum coordinate depth and stored rational width.
fn mesh_shape(mesh: &TriangleMesh) -> Option<Shape> {
    Some(Shape {
        nodes: mesh.triangles.len() as u64,
        ..coordinate_shape(mesh.positions.iter())?
    })
}

/// Attach a resource reader to the mesh while preserving the operation result.
fn shaped_mesh<E>(result: Result<TriangleMesh, E>) -> Shaped<Result<TriangleMesh, E>>
where
    E: std::fmt::Debug,
{
    Shaped::new(result, |result| result.as_ref().ok().and_then(mesh_shape))
}

/// Count retained boundary fragments and loops; this reader does not walk scalar graphs.
fn region_shape(region: &CurveRegion2) -> Shape {
    Shape {
        nodes: region.boundary_loops().iter().map(|l| l.len() as u64).sum(),
        depth: region.len() as u64,
        bits: 0,
    }
}

/// Keep failed region operations visible and defer counting the loops of a completed result.
fn shaped_region<E>(result: Result<CurveRegion2, E>) -> Shaped<Result<CurveRegion2, E>>
where
    E: std::fmt::Debug,
{
    Shaped::new(result, |result| result.as_ref().ok().map(region_shape))
}

/// Keep the encoded output alive through the heap measurement and count its bytes after the call.
fn shaped_bytes<B: AsRef<[u8]>, E>(result: Result<B, E>) -> Shaped<Result<B, E>> {
    Shaped::new(result, |result| {
        result.as_ref().ok().map(|bytes| Shape {
            nodes: bytes.as_ref().len() as u64,
            depth: 0,
            bits: 0,
        })
    })
}

/// Sphere sizes by longitude count; `solid::sphere(r, s, s / 2)`.
fn sphere(segments: usize) -> TriangleMesh {
    solid::sphere(r(1), segments, segments / 2).expect("valid sphere")
}

/// Longitude or polygon-side counts from 8 through 256, inclusive.
fn segments() -> Vec<f64> {
    powers_of_two(3, 8)
}

/// Return the uncut square and disjoint polygonal hole tools on a ten-unit pitch.
fn plate_region(holes: usize, segments: usize) -> (CurveRegion2, Vec<CurveRegion2>) {
    let side = (holes as f64).sqrt().ceil().max(1.0) as usize;
    let pitch = 10.0;
    let width = pitch * side as f64;
    let plate = curve::rectangle(f(width), f(width), GeometryContext::STRICT)
        .and_then(csgrs::GeometryOutcome::require_certified)
        .expect("valid plate");
    let holes = (0..holes)
        .map(|i| {
            let x = pitch * ((i % side) as f64 + 0.5);
            let y = pitch * ((i / side) as f64 + 0.5);
            let circle = curve::circle(f(3.0), segments, GeometryContext::STRICT)
                .and_then(csgrs::GeometryOutcome::require_certified)
                .expect("valid hole");
            curve::translated(&circle, f(x), f(y), csgrs::GeometryContext::STRICT)
                .and_then(csgrs::GeometryOutcome::require_certified)
                .expect("valid hole")
        })
        .collect();
    (plate, holes)
}

/// Accept a completed operation only when its local receipt is certified.
/// The returned mesh retains its separate construction qualifications.
fn certified_value<T, E: std::fmt::Debug>(
    result: Result<GeometryOutcome<T>, E>,
) -> Result<T, String> {
    let outcome = result.map_err(|error| format!("{error:?}"))?;
    match outcome.certainty {
        GeometryCertainty::Certified => Ok(outcome.value),
        GeometryCertainty::Approximate512Consumed => {
            Err("strict workload consumed approximate predicates".into())
        },
    }
}

/// Register profile, planar Boolean, offset and triangulation workloads.
fn sketching(atlas: &mut Atlas) {
    atlas.operation(
        "sketch",
        "involute gear profile",
        "teeth",
        "An involute spur-gear outline (module 1, 20 degree pressure angle, four segments per flank) assembled as one filled region.",
    );
    atlas.sweep(
        "spur gear",
        &[4.0, 6.0, 8.0, 12.0, 16.0, 24.0, 32.0, 48.0, 64.0],
        |teeth, _| teeth as usize,
        |&teeth| {
            shaped_region(certified_value(curve::involute_gear(
                r(1),
                teeth,
                r(20),
                ratio(1, 4),
                r(0),
                4,
                STRICT,
            )))
        },
    );

    let sizes = segments();
    atlas.operation(
        "sketch",
        "region union grid",
        "segments in A",
        "Exact union of two overlapping sampled circle polygons whose segment counts vary independently.",
    );
    atlas.grid(
        "circle ∪ circle",
        ("segments in A", &sizes),
        ("segments in B", &sizes),
        |a, b, _| {
            let left = curve::circle(r(1), a as usize, GeometryContext::STRICT)
                .and_then(csgrs::GeometryOutcome::require_certified)
                .expect("valid circle");
            let right = curve::translated(
                &curve::circle(f(0.8), b as usize, GeometryContext::STRICT)
                    .and_then(csgrs::GeometryOutcome::require_certified)
                    .expect("valid circle"),
                f(0.7),
                f(0.3),
                csgrs::GeometryContext::STRICT,
            )
            .and_then(csgrs::GeometryOutcome::require_certified)
            .expect("valid translation");
            (left, right)
        },
        |(a, b)| shaped_region(a.boolean_region(b, RegionOp::Union)),
    );

    let holes = powers_of_two(0, 7);
    atlas.operation(
        "sketch",
        "plate with holes",
        "holes",
        "A rectangular plate minus k 16-sided holes: one difference per hole, or the holes unioned first and subtracted once.",
    );
    atlas.sweep(
        "one difference per hole",
        &holes,
        |k, _| plate_region(k as usize, 16),
        |(plate, holes)| {
            let mut acc = Ok(plate.clone());
            for hole in holes {
                acc = acc.and_then(|body| body.boolean_region(hole, RegionOp::Difference));
            }
            shaped_region(acc)
        },
    );
    atlas.sweep(
        "union holes, then subtract",
        &holes,
        |k, _| plate_region(k as usize, 16),
        |(plate, holes)| {
            let mut tools = Ok(holes[0].clone());
            for hole in &holes[1..] {
                tools = tools.and_then(|acc| acc.boolean_region(hole, RegionOp::Union));
            }
            shaped_region(
                tools.and_then(|tools| plate.boolean_region(&tools, RegionOp::Difference)),
            )
        },
    );

    atlas.operation(
        "sketch",
        "offset",
        "star points",
        "Exact offset of an n-pointed star (2n vertices, alternating convex and reflex corners) by round, miter and inward round corners.",
    );
    let points = [3.0, 4.0, 5.0, 6.0, 8.0, 12.0, 16.0, 24.0, 32.0];
    for (kind, distance, style) in [
        ("outward round", ratio(1, 10), OffsetCornerStyle2::Round),
        (
            "outward miter",
            ratio(1, 10),
            OffsetCornerStyle2::Miter { limit: r(4) },
        ),
        ("inward round", ratio(-1, 20), OffsetCornerStyle2::Round),
    ] {
        atlas.sweep(
            kind,
            &points,
            |n, _| {
                curve::star(n as usize, r(2), r(1), GeometryContext::STRICT)
                    .and_then(csgrs::GeometryOutcome::require_certified)
                    .expect("valid star")
            },
            |star| shaped_region(star.offset(distance.clone(), &style)),
        );
    }
    atlas.operation(
        "sketch",
        "offset gear",
        "teeth",
        "Round offset of an involute gear outline outward by a tenth of a module: a tool-radius compensation pass.",
    );
    atlas.sweep(
        "outward round",
        &[4.0, 5.0, 6.0, 8.0, 12.0, 16.0],
        |teeth, _| {
            certified_value(curve::involute_gear(
                r(1),
                teeth as usize,
                r(20),
                ratio(1, 4),
                r(0),
                4,
                STRICT,
            ))
            .expect("valid gear")
        },
        |gear| shaped_region(gear.offset(ratio(1, 10), &OffsetCornerStyle2::Round)),
    );

    atlas.operation(
        "sketch",
        "triangulate",
        "holes",
        "Exact triangulation of a plate region with k 16-sided holes.",
    );
    let mut plates = HashMap::new();
    atlas.sweep(
        "plate with holes",
        &holes,
        |k, _| {
            fresh_region(&memo(&mut plates, k, || {
                let (plate, holes) = plate_region(k as usize, 16);
                let tools = holes
                    .iter()
                    .skip(1)
                    .try_fold(holes[0].clone(), |acc, hole| {
                        acc.boolean_region(hole, RegionOp::Union)
                    })
                    .expect("disjoint holes");
                plate
                    .boolean_region(&tools, RegionOp::Difference)
                    .expect("plate minus holes")
            }))
        },
        |region| shaped_mesh(certified_value(curve::try_triangulate(region, STRICT))),
    );
}

/// Measure polygon-to-mesh construction, sampled sweeps, lofts and primitives.
fn construction(atlas: &mut Atlas) {
    atlas.operation(
        "construct",
        "extrude",
        "profile segments, teeth or holes",
        "Linear extrusion of a regular polygon (segments), an involute gear (teeth) and a plate with holes (hole count).",
    );
    atlas.sweep(
        "regular polygon",
        &powers_of_two(3, 10),
        |n, _| {
            curve::regular_ngon(n as usize, r(1), GeometryContext::STRICT)
                .and_then(csgrs::GeometryOutcome::require_certified)
                .expect("valid polygon")
        },
        |region| shaped_mesh(certified_value(curve::try_extrude(region, r(2), STRICT))),
    );
    atlas.sweep(
        "involute gear",
        &[4.0, 6.0, 8.0, 12.0, 16.0, 32.0],
        |teeth, _| {
            certified_value(curve::involute_gear(
                r(1),
                teeth as usize,
                r(20),
                ratio(1, 4),
                r(0),
                4,
                STRICT,
            ))
            .expect("valid gear")
        },
        |region| shaped_mesh(certified_value(curve::try_extrude(region, r(5), STRICT))),
    );
    let mut plates = HashMap::new();
    atlas.sweep(
        "plate with holes",
        &powers_of_two(0, 7),
        |k, _| {
            fresh_region(&memo(&mut plates, k, || {
                let (plate, holes) = plate_region(k as usize, 16);
                holes
                    .iter()
                    .try_fold(plate, |acc, hole| {
                        acc.boolean_region(hole, RegionOp::Difference)
                    })
                    .expect("plate minus holes")
            }))
        },
        |region| shaped_mesh(certified_value(curve::try_extrude(region, r(3), STRICT))),
    );

    atlas.operation(
        "construct",
        "extrude twisted",
        "slices",
        "Twisted, tapered extrusion (90 degrees, end scale 1/2) of a square into growing slice counts.",
    );
    let square = curve::square(r(2), GeometryContext::STRICT)
        .and_then(csgrs::GeometryOutcome::require_certified)
        .expect("valid square");
    atlas.sweep(
        "square",
        &powers_of_two(1, 9),
        |n, _| n as usize,
        |&slices| {
            shaped_mesh(certified_value(curve::extrude_twisted(
                &square,
                r(4),
                r(90),
                [ratio(1, 2), ratio(1, 2)],
                slices,
                STRICT,
            )))
        },
    );

    atlas.operation(
        "construct",
        "revolve",
        "revolution segments",
        "Revolve a 16-sided circle profile offset from the axis: a full turn (torus) and a quarter turn (capped).",
    );
    let profile = curve::translated(
        &curve::circle(ratio(1, 2), 16, GeometryContext::STRICT)
            .and_then(csgrs::GeometryOutcome::require_certified)
            .expect("valid circle"),
        r(2),
        r(0),
        csgrs::GeometryContext::STRICT,
    )
    .and_then(csgrs::GeometryOutcome::require_certified)
    .expect("valid profile");
    for (kind, degrees) in [("360 degrees", 360), ("90 degrees", 90)] {
        atlas.sweep(
            kind,
            &powers_of_two(3, 10),
            |n, _| n as usize,
            |&segments| {
                shaped_mesh(certified_value(curve::revolve(
                    &profile,
                    r(degrees),
                    segments,
                    STRICT,
                )))
            },
        );
    }

    atlas.operation(
        "construct",
        "sweep",
        "path points",
        "Sweep a 12-sided circle along a helix with growing point counts (a coil or thread).",
    );
    let wire = curve::circle(ratio(1, 10), 12, GeometryContext::STRICT)
        .and_then(csgrs::GeometryOutcome::require_certified)
        .expect("valid circle");
    atlas.sweep(
        "helix",
        &[2.0, 3.0, 4.0, 6.0, 8.0, 12.0, 16.0, 24.0, 32.0, 64.0],
        |n, _| {
            (0..n as usize)
                .map(|i| {
                    let t = i as f64 * 0.15;
                    p3(t.cos(), t.sin(), i as f64 * 0.04)
                })
                .collect::<Vec<_>>()
        },
        |path| shaped_mesh(certified_value(curve::try_sweep(&wire, path, STRICT))),
    );

    atlas.operation(
        "construct",
        "loft",
        "sections",
        "Loft through k 32-point rings whose radius varies with height.",
    );
    atlas.sweep(
        "rings",
        &powers_of_two(1, 9),
        |k, _| {
            (0..k as usize)
                .map(|level| {
                    let radius = 1.0 + 0.3 * (level as f64 * 0.7).sin();
                    (0..32)
                        .map(|j| {
                            let theta = TAU * j as f64 / 32.0;
                            p3(radius * theta.cos(), radius * theta.sin(), level as f64)
                        })
                        .collect::<Vec<_>>()
                })
                .collect::<Vec<_>>()
        },
        |sections| shaped_mesh(solid::loft(sections)),
    );

    atlas.operation(
        "construct",
        "primitives",
        "segments",
        "Mesh primitives by segment count: sphere (segments x segments/2), cylinder, and torus (segments x segments/2).",
    );
    /// Fallible mesh generator indexed by the sampled longitude or side count.
    type Primitive = fn(usize) -> Result<TriangleMesh, csgrs::errors::ValidationError>;
    let primitives: [(&str, Primitive); 3] = [
        ("sphere", |s| solid::sphere(r(1), s, s / 2)),
        ("cylinder", |s| solid::cylinder(r(1), r(2), s)),
        ("torus", |s| solid::torus(r(2), ratio(1, 2), s, s / 2)),
    ];
    for (kind, build) in primitives {
        atlas.sweep(
            kind,
            &powers_of_two(3, 9),
            |s, _| s as usize,
            move |&s| shaped_mesh(build(s)),
        );
    }
    atlas.operation(
        "construct",
        "spur gear solid",
        "teeth",
        "Extruded involute spur gear solid (module 1, four segments per flank, thickness 5).",
    );
    atlas.sweep(
        "spur gear",
        &[4.0, 6.0, 8.0, 12.0, 16.0, 24.0, 32.0, 48.0, 64.0],
        |teeth, _| teeth as usize,
        |&teeth| {
            shaped_mesh(certified_value(solid::spur_gear_involute(
                r(1),
                teeth,
                r(20),
                ratio(1, 4),
                r(0),
                4,
                r(5),
                STRICT,
            )))
        },
    );
}

/// A 2-unit plate and `holes` tools on a grid: 16-sided through-cylinders
/// (exact trigonometric coordinates) or square through-pockets (integers).
fn drilled_plate(holes: usize, round: bool) -> (TriangleMesh, Vec<TriangleMesh>) {
    let side = (holes as f64).sqrt().ceil().max(1.0) as usize;
    let pitch = 4;
    let width = (pitch * side) as i64;
    let plate = solid::cuboid(r(width), r(width), r(2)).expect("valid plate");
    let tools = (0..holes)
        .map(|i| {
            let x = pitch as f64 * ((i % side) as f64 + 0.5);
            let y = pitch as f64 * ((i / side) as f64 + 0.5);
            let tool = if round {
                solid::cylinder(r(1), r(4), 16)
            } else {
                solid::cuboid(r(2), r(2), r(4))
            };
            tool.and_then(|c| {
                c.translated(
                    f(x - if round { 0.0 } else { 1.0 }),
                    f(y - if round { 0.0 } else { 1.0 }),
                    r(-1),
                )
            })
            .expect("valid tool")
        })
        .collect();
    (plate, tools)
}

/// Build either a chain of differences or a single difference against a balanced tool union.
/// Count the actual construction levels, including mesh leaves; an empty tool list yields the plate.
fn drilled_expression(
    plate: TriangleMesh,
    tools: Vec<TriangleMesh>,
    balanced: bool,
) -> (SolidExpr, u64) {
    let plate = SolidExpr::from(plate);
    let tools = tools.into_iter().map(SolidExpr::from);
    if !balanced {
        return tools.fold((plate, 1), |(body, depth), tool| {
            (body.difference(&tool), depth + 1)
        });
    }
    let mut level: Vec<_> = tools.collect();
    let mut depth = 1;
    while level.len() > 1 {
        level = level
            .chunks(2)
            .map(|pair| match pair {
                [a, b] => a.union(b),
                [a] => a.clone(),
                _ => unreachable!("nonempty chunks of two"),
            })
            .collect();
        depth += 1;
    }
    match level.pop() {
        Some(tool) => (plate.difference(&tool), depth + 1),
        None => (plate, 1),
    }
}

/// Factor each positive power-of-two count into the closest pair of integer grid dimensions.
fn pattern_dimensions(instances: usize) -> (usize, usize) {
    assert!(instances.is_power_of_two(), "grid sweep uses powers of two");
    let rows = 1 << (instances.ilog2() / 2);
    (rows, instances / rows)
}

/// Compare mesh Booleans, eager and lazy through-pockets, and disjoint grid instances.
fn solid_booleans(atlas: &mut Atlas) {
    let sizes = vec![4.0, 6.0, 8.0, 12.0, 16.0, 24.0];
    atlas.operation(
        "solid boolean",
        "union grid",
        "sphere segments",
        "Exact union of a tessellated sphere (segments x segments/2) and a crossing polygonal cylinder whose segment counts vary independently.",
    );
    atlas.grid(
        "sphere ∪ cylinder",
        ("sphere segments", &sizes),
        ("cylinder segments", &sizes),
        |a, b, _| {
            let cylinder = solid::cylinder(ratio(1, 2), r(3), b as usize)
                .and_then(|c| c.translated(f(0.3), f(0.2), f(-1.5)))
                .expect("valid cylinder");
            (sphere(a as usize), cylinder)
        },
        |(a, b)| shaped_mesh(solid::boolean(a, b, BooleanOp::Union)),
    );
    atlas.operation(
        "solid boolean",
        "by operation",
        "sphere segments",
        "Each Boolean between a sphere and a crossing cylinder of equal segment counts.",
    );
    for (kind, op) in [
        ("union", BooleanOp::Union),
        ("intersection", BooleanOp::Intersection),
        ("difference", BooleanOp::Difference),
        ("symmetric difference", BooleanOp::SymmetricDifference),
    ] {
        atlas.sweep(
            kind,
            &sizes,
            |s, _| {
                let cylinder = solid::cylinder(ratio(1, 2), r(3), s as usize)
                    .and_then(|c| c.translated(f(0.3), f(0.2), f(-1.5)))
                    .expect("valid cylinder");
                (sphere(s as usize), cylinder)
            },
            move |(a, b)| shaped_mesh(solid::boolean(a, b, op)),
        );
    }

    let holes = powers_of_two(0, 6);
    atlas.operation(
        "solid boolean",
        "drilled plate",
        "holes",
        "A plate minus k square through-pockets: eager differences (one arrangement per pocket), or one lazy SolidExpr program as a linear chain or a balanced union of tools; and eager differences of 16-sided cylinders with exact trigonometric coordinates. Shape depth is the CSG depth.",
    );
    for (kind, round) in [
        ("eager differences", false),
        ("eager, 16-sided cylinders", true),
    ] {
        atlas.sweep(
            kind,
            &holes,
            |k, _| drilled_plate(k as usize, round),
            |(plate, tools)| {
                let mut acc = Ok(plate.clone());
                for tool in tools {
                    acc = acc.and_then(|body| body.try_difference(tool));
                }
                let depth = tools.len() as u64 + 1;
                Shaped::new((acc, depth), |(acc, depth)| {
                    let mesh = acc.as_ref().ok()?;
                    Some(Shape {
                        depth: *depth,
                        ..mesh_shape(mesh)?
                    })
                })
            },
        );
    }
    for (kind, balanced) in [
        ("SolidExpr linear chain", false),
        ("SolidExpr balanced", true),
    ] {
        atlas.sweep(
            kind,
            &holes,
            |k, _| {
                let (plate, tools) = drilled_plate(k as usize, false);
                drilled_expression(plate, tools, balanced)
            },
            |(expression, depth)| {
                let mesh = certified_value(expression.evaluate_with_context(STRICT));
                Shaped::new((mesh, *depth), |(mesh, depth)| {
                    let mesh = mesh.as_ref().ok()?;
                    Some(Shape {
                        depth: *depth,
                        ..mesh_shape(mesh)?
                    })
                })
            },
        );
    }

    atlas.operation(
        "solid boolean",
        "grid pattern",
        "instances",
        "Pattern a 16-segment cylinder on a rectangular grid (disjoint copies merged into one mesh).",
    );
    let pin = solid::cylinder(ratio(1, 2), r(2), 16).expect("valid cylinder");
    atlas.sweep(
        "cylinder",
        &powers_of_two(0, 10),
        |n, _| pattern_dimensions(n as usize),
        |&(rows, columns)| {
            shaped_mesh(solid::distribute_grid(&pin, rows, columns, r(2), r(2)))
        },
    );
}

/// Slice a sampled closed sphere at an interior height. The fixture must yield
/// one filled loop and no open strings or paths under the strict context.
fn sphere_section(mesh: &TriangleMesh, height: Real) -> Result<CurveRegion2, String> {
    let (region, strings, paths) =
        certified_value(solid::slice_z_with_context(mesh, height, STRICT))?;
    if region.len() == 1 && strings.is_empty() && paths.is_empty() {
        Ok(region)
    } else {
        Err(format!(
            "expected one closed section; got {} loops, {} strings and {} paths",
            region.len(),
            strings.len(),
            paths.len()
        ))
    }
}

/// Check the known strict-interior probe against the generated polyhedron.
fn interior_probe(mesh: &TriangleMesh) -> Result<(), String> {
    let inside = certified_value(solid::contains_point_with_context(
        mesh,
        &p3(0.1, 0.2, 0.3),
        STRICT,
    ))?;
    if inside {
        Ok(())
    } else {
        Err("known interior probe classified outside".into())
    }
}

/// Register sectioning, mass, projection, implicit-surface and engraving workloads.
fn manufacturing(atlas: &mut Atlas) {
    let sizes = vec![4.0, 6.0, 8.0, 12.0, 16.0, 24.0, 32.0, 64.0];
    atlas.operation(
        "manufacture",
        "slice to region",
        "sphere segments",
        "One horizontal slice of a sphere assembled into a filled region (the slicer's per-layer work).",
    );
    atlas.sweep(
        "sphere",
        &sizes,
        |s, _| sphere(s as usize),
        |mesh| shaped_region(sphere_section(mesh, ratio(1, 7))),
    );
    atlas.operation(
        "manufacture",
        "slice stack",
        "layers",
        "Slice a 16-segment sphere into evenly spaced layers of filled regions, as an additive or waterline slicer does; nodes are total boundary fragments.",
    );
    let body = sphere(16);
    atlas.sweep(
        "sphere",
        &powers_of_two(0, 8),
        |n, _| n as usize,
        |&layers| {
            let regions: Result<Vec<CurveRegion2>, _> = (0..layers)
                .map(|i| {
                    let z = ratio(2 * i as i64 + 1 - layers as i64, layers as i64);
                    sphere_section(&body, z)
                })
                .collect();
            Shaped::new(regions, |regions| {
                regions.as_ref().ok().map(|regions| Shape {
                    nodes: regions.iter().map(|r| region_shape(r).nodes).sum(),
                    depth: regions.len() as u64,
                    bits: 0,
                })
            })
        },
    );
    atlas.operation(
        "manufacture",
        "flatten",
        "sphere segments",
        "Project every face of a sphere into its regularized XY union (a silhouette for nesting or fixturing).",
    );
    atlas.sweep(
        "sphere",
        &sizes,
        |s, _| sphere(s as usize),
        |mesh| shaped_region(solid::flatten(mesh)),
    );
    atlas.operation(
        "manufacture",
        "mass properties",
        "sphere segments",
        "Exact volume, centre of mass and inertia of the tessellated sphere at unit density; shape bits are the stored volume's.",
    );
    atlas.sweep(
        "sphere",
        &sizes,
        |s, _| sphere(s as usize),
        |mesh| {
            Shaped::new(solid::exact_mass_properties(mesh, 1), |report| {
                Shape::from_scalars(
                    [&report.as_ref().ok()?.volume],
                    1 << 12,
                    perf_atlas::ScalarNodes::Maximum,
                )
            })
        },
    );
    atlas.operation(
        "manufacture",
        "rounded box",
        "ball segments",
        "Round a cube's edges by Minkowski sum with a ball of growing segment count.",
    );
    let block = solid::cube(r(2)).expect("valid cube");
    atlas.sweep(
        "cube ⊕ sphere",
        &[4.0, 6.0, 8.0, 12.0, 16.0],
        |s, _| solid::sphere(ratio(1, 4), s as usize, s as usize / 2).expect("valid ball"),
        |ball| shaped_mesh(solid::minkowski_sum(&block, ball)),
    );
    atlas.operation(
        "manufacture",
        "convex hull",
        "sphere segments",
        "Exact convex hull of a sphere's vertices.",
    );
    atlas.sweep(
        "sphere",
        &sizes,
        |s, _| sphere(s as usize),
        |mesh| shaped_mesh(solid::convex_hull(mesh)),
    );
    atlas.operation(
        "manufacture",
        "contains point",
        "sphere segments",
        "Strict point-in-solid test against a tessellated sphere. Success requires the interior probe to be inside.",
    );
    atlas.sweep("sphere", &sizes, |s, _| sphere(s as usize), interior_probe);

    let resolution = powers_of_two(3, 6);
    atlas.operation(
        "implicit",
        "sdf sphere",
        "samples per axis",
        "Sample the polynomial x² + y² + z² − 1 on an n³ grid and mesh its zero level with Surface Nets.",
    );
    atlas.sweep(
        "sphere field",
        &resolution,
        |n, _| n as usize,
        |&n| {
            shaped_mesh(solid::sdf(
                |p| &(&(&p.x * &p.x) + &(&p.y * &p.y)) + &(&(&p.z * &p.z) - &r(1)),
                (n, n, n),
                p3(-1.5, -1.5, -1.5),
                p3(1.5, 1.5, 1.5),
                0,
            ))
        },
    );
    atlas.operation(
        "implicit",
        "gyroid infill",
        "interior samples per axis",
        "Sample a gyroid wall inside cube bounds with n interior samples per axis. Tetrahedral extraction uses a bordered (n + 2)³ grid.",
    );
    let bounds = solid::cube(r(4)).expect("valid cube");
    atlas.sweep(
        "cube",
        &resolution,
        |n, _| n as usize,
        |&n| shaped_mesh(solid::gyroid_solid(&bounds, n, 1, 0, ratio(3, 10))),
    );
    atlas.operation(
        "implicit",
        "metaballs",
        "interior samples per axis",
        "Inverse-square metaballs (iso 1, padding 1/2) evaluated on a bordered (n + 2)³ grid and meshed with Surface Nets: rings of two and four balls whose centres are on a 1/8 grid, and two balls whose centres are binary64 cosines (long dyadics).",
    );
    for (kind, count, snapped) in [
        ("2 balls, 1/8-grid centres", 2usize, true),
        ("4 balls, 1/8-grid centres", 4, true),
        ("2 balls, binary64 centres", 2, false),
    ] {
        let balls: Vec<solid::MetaBall> = (0..count)
            .map(|i| {
                let theta = TAU * i as f64 / count as f64;
                let (x, y) = (theta.cos(), theta.sin());
                let centre = if snapped {
                    let snap = |v: f64| ratio((v * 8.0).round() as i64, 8);
                    Point3::new(snap(x), snap(y), r(0))
                } else {
                    p3(x, y, 0.0)
                };
                solid::MetaBall::new(centre, ratio(1, 2))
            })
            .collect();
        atlas.sweep(
            kind,
            &[3.0, 4.0, 6.0, 8.0, 12.0, 16.0, 24.0],
            |n, _| n as usize,
            |&n| shaped_mesh(solid::metaballs(&balls, (n, n, n), 1, ratio(1, 2))),
        );
    }

    atlas.operation(
        "manufacture",
        "hershey engraving",
        "characters",
        "Single-stroke Hershey text (Futura light) for engraving tool paths; nodes are strokes.",
    );
    let text = "The quick brown fox jumps over the lazy dog 0123456789 ";
    atlas.sweep(
        "futural",
        &powers_of_two(0, 10),
        |n, _| text.chars().cycle().take(n as usize).collect::<String>(),
        |line| {
            Shaped::new(
                curve::hershey_strings(
                    line,
                    &hershey::fonts::FUTURAL,
                    1,
                    GeometryContext::STRICT,
                )
                .and_then(csgrs::GeometryOutcome::require_certified),
                |strings| {
                    strings.as_ref().ok().map(|strings| Shape {
                        nodes: strings.len() as u64,
                        depth: 0,
                        bits: 0,
                    })
                },
            )
        },
    );
}

/// Measure serialization byte lengths and parsing of previously exported mesh and planar fixtures.
fn interchange(atlas: &mut Atlas) {
    let sizes = segments();
    atlas.operation(
        "export",
        "mesh export",
        "sphere segments",
        "Serialize a sphere (segments x segments/2) to each mesh format; shape nodes are output bytes.",
    );
    /// Return the complete encoded mesh, reusing the UTF-8 allocation for text formats.
    type Export = fn(&TriangleMesh) -> Result<Vec<u8>, csgrs::io::IoError>;
    let exports: [(&str, Export); 7] = [
        ("STL binary", |m| stl::to_stl_binary(m, "part")),
        ("STL ASCII", |m| {
            stl::to_stl_ascii(m, "part").map(String::into_bytes)
        }),
        ("OBJ", |m| obj::to_obj(m, "part").map(String::into_bytes)),
        ("PLY", |m| ply::to_ply(m, "part").map(String::into_bytes)),
        ("AMF", |m| {
            amf::to_amf(m, "part", "millimeter").map(String::into_bytes)
        }),
        ("glTF", |m| gltf::to_gltf(m, "part").map(String::into_bytes)),
        ("DXF", dxf::to_dxf),
    ];
    for (kind, export) in exports {
        atlas.sweep(
            kind,
            &sizes,
            |s, _| sphere(s as usize),
            move |mesh| shaped_bytes(export(mesh)),
        );
    }
    atlas.operation(
        "export",
        "export of irrational coordinates",
        "sphere segments",
        "Binary STL and OBJ export of a sphere rotated by 30 degrees, whose exact coordinates must be approximated.",
    );
    for (kind, export) in [exports[0], exports[2]] {
        atlas.sweep(
            kind,
            &sizes,
            |s, _| sphere(s as usize).rotated(0, 0, 30).expect("valid rotation"),
            move |mesh| shaped_bytes(export(mesh)),
        );
    }

    atlas.operation(
        "import",
        "mesh import",
        "sphere segments",
        "Parse the encoded coordinates and faces of an exported sphere into a native mesh. Each format applies its own validation and coordinate precision.",
    );
    atlas.sweep(
        "STL binary",
        &sizes,
        |s, _| stl::to_stl_binary(&sphere(s as usize), "part").expect("STL export"),
        |bytes| shaped_mesh(stl::from_stl(bytes)),
    );
    atlas.sweep(
        "OBJ",
        &sizes,
        |s, _| obj::to_obj(&sphere(s as usize), "part").expect("OBJ export"),
        |text| shaped_mesh(obj::from_obj(text.as_bytes())),
    );
    atlas.sweep(
        "glTF",
        &sizes,
        |s, _| gltf::to_gltf(&sphere(s as usize), "part").expect("glTF export"),
        |text| shaped_mesh(gltf::from_gltf(text.as_bytes()).map(|import| import.mesh)),
    );

    let sides = powers_of_two(3, 12);
    let polygon = |sides: f64| {
        curve::regular_ngon(sides as usize, r(10), GeometryContext::STRICT)
            .and_then(csgrs::GeometryOutcome::require_certified)
            .expect("valid polygon")
    };
    atlas.operation(
        "export",
        "2D export",
        "polygon sides",
        "Serialize a regular polygon (exact trigonometric vertices) to SVG and Gerber; shape nodes are output bytes.",
    );
    atlas.sweep(
        "SVG",
        &sides,
        |t, _| polygon(t),
        |region| shaped_bytes(svg::export_svg(region, &[], &[])),
    );
    atlas.sweep(
        "Gerber",
        &sides,
        |t, _| polygon(t),
        |region| shaped_bytes(gerber::export_gerber(region)),
    );
    atlas.operation(
        "import",
        "2D import",
        "polygon sides",
        "Parse an exported regular polygon from SVG and Gerber back into a filled region.",
    );
    atlas.sweep(
        "SVG",
        &sides,
        |t, _| svg::export_svg(&polygon(t), &[], &[]).expect("SVG export"),
        |text| shaped_region(svg::import_svg(text).map(|(region, _, _)| region)),
    );
    atlas.sweep(
        "Gerber",
        &sides,
        |t, _| gerber::export_gerber(&polygon(t)).expect("Gerber export"),
        |bytes| shaped_region(gerber::import_gerber(bytes).map(|(region, _, _)| region)),
    );
}

/// Build equal-radius sampled sphere operands with a diagonal translation in adapter units.
fn adapter_union<A: ScalarAdapter>(
    segments: usize,
    radius: A::Scalar,
    offset: A::Scalar,
) -> (ScalarMesh<A>, ScalarMesh<A>)
where
    A::Scalar: Clone,
{
    let a =
        ScalarMesh::<A>::sphere(radius.clone(), segments, segments / 2).expect("valid sphere");
    let b = ScalarMesh::<A>::sphere(radius, segments, segments / 2)
        .and_then(|b| b.translate(offset.clone(), offset.clone(), offset))
        .expect("valid sphere");
    (a, b)
}

/// Time native mesh union through an adapter with preconstructed exact operands.
fn adapter_union_sweep<A: ScalarAdapter>(
    atlas: &mut Atlas,
    kind: &str,
    radius: A::Scalar,
    offset: A::Scalar,
) where
    A::Scalar: Clone,
{
    atlas.sweep(
        kind,
        &[4.0, 6.0, 8.0, 12.0, 16.0],
        |s, _| adapter_union::<A>(s as usize, radius.clone(), offset.clone()),
        |(a, b)| shaped_mesh(a.union(b).map(ScalarMesh::into_native)),
    );
}

/// Keep converted vertex rows and oriented index triples alive during the resource observation.
fn adapter_buffers<A: ScalarAdapter>(
    mesh: &ScalarMesh<A>,
) -> Shaped<AdapterResult<IndexedMeshBuffers<A::Scalar>>> {
    Shaped::new(mesh.vertices_and_indices(), |result| {
        result.as_ref().ok().map(|(_, triangles)| Shape {
            nodes: triangles.len() as u64,
            ..Shape::default()
        })
    })
}

/// Materialize both indexed buffers; retain conversion failures for nonrepresentable coordinates.
fn adapter_buffers_sweep<A: ScalarAdapter>(atlas: &mut Atlas, kind: &str, radius: A::Scalar)
where
    A::Scalar: Clone,
{
    atlas.sweep(
        kind,
        &segments(),
        |s, _| {
            ScalarMesh::<A>::sphere(radius.clone(), s as usize, s as usize / 2)
                .expect("valid sphere")
        },
        adapter_buffers,
    );
}

/// Compare exact native operations and terminal conversions for the four host scalar interfaces.
fn adapters(atlas: &mut Atlas) {
    atlas.operation(
        "adapter",
        "adapter union",
        "sphere segments",
        "Union through the primitive-scalar facade over raw Real, f64, f32 and i128 scalars: operands are built from the backend's scalars and stay exact inside.",
    );
    adapter_union_sweep::<RawReal>(atlas, "raw Real", r(1), ratio(1, 3));
    adapter_union_sweep::<F64>(atlas, "f64", 1.0, 1.0 / 3.0);
    adapter_union_sweep::<F32>(atlas, "f32", 1.0, 1.0 / 3.0);
    adapter_union_sweep::<I128>(atlas, "i128", 4, 1);
    atlas.operation(
        "adapter",
        "adapter buffers",
        "sphere segments",
        "Convert an exact sphere (segments x segments/2, trigonometric coordinates) to owned vertex and triangle-index buffers. Shape nodes count index triples. Float adapters project coordinates; i128 refuses coordinates without a represented integer value.",
    );
    adapter_buffers_sweep::<RawReal>(atlas, "raw Real", r(1));
    adapter_buffers_sweep::<F64>(atlas, "f64", 1.0);
    adapter_buffers_sweep::<F32>(atlas, "f32", 1.0);
    adapter_buffers_sweep::<I128>(atlas, "i128", 4);
}

/// Copy the sphere's coordinate and index buffers for an independent slice-cache input.
fn fresh_sphere(segments: usize) -> TriangleMesh {
    let mesh = sphere(segments);
    TriangleMesh::from_construction(
        mesh.positions.to_vec(),
        mesh.triangles.to_vec(),
        mesh.construction_evidence(),
    )
}

/// Compare grammar caching policies and slice fresh buffer identities under the default limits.
fn caches(atlas: &mut Atlas) {
    atlas.operation(
        "cache",
        "sphere primitive cache",
        "sphere segments",
        "The same sphere primitive with grammar caching disabled (real work) and with the default policy (repeat calls can reuse the primitive; residue counts net surviving heap bytes).",
    );
    cache::with_policy(CachePolicy::DISABLED, || {
        atlas.sweep(
            "cache disabled",
            &segments(),
            |s, _| s as usize,
            |&s| shaped_mesh(solid::sphere(r(1), s, s / 2)),
        );
    });
    atlas.sweep(
        "default cache",
        &segments(),
        |s, _| s as usize,
        |&s| shaped_mesh(solid::sphere(r(1), s, s / 2)),
    );
    atlas.operation(
        "cache",
        "slice cache retention",
        "sphere segments",
        "Slice a fresh sphere under the default policy: new mesh buffers cause cache misses; up to eight slice entries are retained and residue reports net surviving heap bytes.",
    );
    atlas.sweep(
        "default cache",
        &segments(),
        |s, _| fresh_sphere(s as usize),
        |mesh| shaped_region(sphere_section(mesh, ratio(1, 7))),
    );
}

/// Register ordinary sweeps inside a disabled grammar-cache scope, restore defaults and write the report.
fn main() {
    let mut atlas = Atlas::from_args("csgrs");
    cache::with_policy(CachePolicy::DISABLED, || {
        sketching(&mut atlas);
        construction(&mut atlas);
        solid_booleans(&mut atlas);
        manufacturing(&mut atlas);
        interchange(&mut atlas);
        adapters(&mut atlas);
    });
    // The cache probe runs under the default policy, which then persists
    // across calls (a per-call scope would evict entries on leaving it).
    caches(&mut atlas);
    atlas.finish();
}

/// Acceptance witnesses for the CAD geometry and magnitudes reported by this example.
#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Arc;

    /// Every point on the production grid sweep contains its advertised number of pins.
    #[test]
    fn grid_dimensions_match_every_instance_count() {
        for magnitude in powers_of_two(0, 10) {
            let count = magnitude as usize;
            let (rows, columns) = pattern_dimensions(count);
            assert_eq!(rows * columns, count);
        }
    }

    /// A fresh slice-cache key must retain the sampled sphere's construction evidence.
    #[test]
    fn fresh_slice_source_keeps_geometry_and_evidence() {
        let original = sphere(8);
        let copy = fresh_sphere(8);
        assert_eq!(copy, original);
        assert!(!Arc::ptr_eq(&copy.positions, &original.positions));
        assert!(!Arc::ptr_eq(&copy.triangles, &original.triangles));
        assert_eq!(copy.construction_evidence(), original.construction_evidence());
    }
    /// Eight disjoint 16-sided cylinders contribute exactly eight copies of every triangle.
    #[test]
    fn eight_instance_grid_materializes_its_reported_triangle_count() {
        let pin = solid::cylinder(ratio(1, 2), r(2), 16).unwrap();
        let (rows, columns) = pattern_dimensions(8);
        let mesh = solid::distribute_grid(&pin, rows, columns, r(2), r(2)).unwrap();
        assert_eq!(pin.triangles.len(), 64);
        assert_eq!(mesh_shape(&mesh).unwrap().nodes, 512);
        assert_eq!(mesh.construction_evidence(), pin.construction_evidence());
    }

    /// The interior query and the single filled section both reject successful but wrong geometry.
    #[test]
    fn sphere_queries_check_their_geometric_answers() {
        let body = sphere(4);
        interior_probe(&body).unwrap();
        assert!(interior_probe(&body.translated(5, 0, 0).unwrap()).is_err());
        let equator = sphere_section(&body, r(0)).unwrap();
        assert_eq!(equator.filled_area().unwrap(), Some(r(2)));
        assert!(sphere_section(&body, r(2)).is_err());
    }

    /// A strict-series result must reject a qualified receipt even when geometry is available.
    #[test]
    fn strict_series_requires_certified_local_decisions() {
        for (certainty, accepted) in [
            (GeometryCertainty::Certified, true),
            (GeometryCertainty::Approximate512Consumed, false),
        ] {
            assert_eq!(
                certified_value(Ok::<_, ()>(GeometryOutcome {
                    value: 7,
                    certainty
                }))
                .is_ok(),
                accepted
            );
        }
        assert!(
            certified_value::<(), _>(Err("undecided"))
                .unwrap_err()
                .contains("undecided")
        );
    }

    /// Walk the actual Boolean tree to check chain and balanced depths, including an unpaired tool.
    #[test]
    fn drill_depth_matches_the_built_expression() {
        use csgrs::SolidExprChild::{Left, Right};
        for count in [0, 1, 2, 3, 5, 8] {
            for balanced in [false, true] {
                let (plate, tools) = drilled_plate(count, false);
                let (expr, depth) = drilled_expression(plate, tools, balanced);
                let mut paths = vec![Vec::new()];
                let mut observed = 0;
                while let Some(path) = paths.pop() {
                    if expr.node_at(&path).is_some() {
                        observed = observed.max(1 + path.len() as u64);
                        for child in [Left, Right] {
                            let mut next = path.clone();
                            next.push(child);
                            paths.push(next);
                        }
                    }
                }
                assert_eq!(depth, observed);
            }
        }
    }
    /// The resource callback owns the actual STL through measurement, including its header and faces.
    #[test]
    fn export_shape_preserves_the_serialized_result() {
        use perf_atlas::Outcome;
        let mesh = sphere(4);
        let export = shaped_bytes(stl::to_stl_binary(&mesh, "part"));
        let bytes = export.value.as_ref().unwrap();
        let n = mesh.triangles.len();
        assert_eq!(bytes.len(), 84 + 50 * n);
        assert_eq!(export.shape().unwrap().nodes, bytes.len() as u64);
        assert_eq!(stl::from_stl(bytes).unwrap().triangles.len(), n);
        let failed = shaped_bytes(Err::<Vec<u8>, _>("write failed"));
        assert!(!failed.succeeded());
        assert_eq!(failed.shape(), None);
    }
    /// Resource output retains both buffer contents; refused integer projection has no output shape.
    #[test]
    fn adapter_shape_preserves_vertices_and_oriented_indices() {
        use perf_atlas::Outcome;
        let source = sphere(8);
        let observed = adapter_buffers(&ScalarMesh::<RawReal>::from_native(source.clone()));
        assert_eq!(observed.shape().unwrap().nodes, 48);
        let (vertices, triangles) = observed.value.unwrap();
        assert_eq!(vertices.len(), 26);
        assert_eq!(triangles.len(), 48);
        for (xyz, point) in vertices.iter().zip(source.positions.iter()) {
            assert_eq!([&xyz[0], &xyz[1], &xyz[2]], [&point.x, &point.y, &point.z]);
        }
        for (indices, face) in triangles.iter().zip(source.triangles.iter()) {
            assert_eq!(indices.map(|i| i as usize), face.indices());
        }
        let refused = adapter_buffers(&ScalarMesh::<I128>::from_native(source));
        assert!(!refused.succeeded());
        assert_eq!(refused.shape(), None);
    }
}
