//! Near-coincident rotations and the viral planter (families 5 and 6).
//!
//! Downstream CAD workloads migrated into acceptance gates: each test
//! restates one workload family from the pinned SynapsCAD (`a63c4c95fa`)
//! and exactcore-hyper-comparison (`1e3b1f7a81`) sources through the current
//! `csgrs` and `hypercurve` public APIs. Those snapshots use older APIs, so
//! the semantics are adapted, not the code. Each case states its expected
//! outcome (success, empty or a typed error) and checks it against an
//! independently derived exact oracle where one is feasible. A binary64
//! tolerance or a sampled-profile bound is a smoke check, labelled as such,
//! never an exactness certificate.
#![cfg(feature = "curve")]

/// Shared exact scalar, native validity, topology and signed-volume assertions.
#[allow(dead_code)]
#[path = "support/downstream_workloads.rs"]
mod support;

use csgrs::solid::SolidExt;
use csgrs::{GeometryCertainty, GeometryContext, Real, TriangleMesh, solid};
use hyperlattice::{Point3, Vector3};
use hyperlimit::Sign;
use hyperreal::Rational;
use std::cmp::Ordering;
use support::*;

// ---------------------------------------------------------------------------
// Family 5: near-coincident rotations across equivalent exact syntax.
//
// SynapsCAD: `cylinder(h = 40, r = 8, $fn = 8)` against a copy rotated by
// 0.0001 degree about each signed axis, written as Euler angles, `1e-4`,
// `1/10000` and axis-angle forms, under every Boolean and both centering
// modes, expecting one nonempty part. The sine and cosine of 1/10000 degree
// are rational turns of order 3,600,000, far beyond the cyclotomic zero
// proof, so exact zeros among their coordinates need `sin^2 + cos^2 = 1`.

/// Rotates through an exact axis-angle matrix, converting fixture degrees to radians.
///
/// Integer axes are imported exactly; matrix construction and transformation must
/// succeed. A zero/undecidable axis or failed transform panics.
fn axis_angle(mesh: &TriangleMesh, axis: [i64; 3], degrees: &Real) -> TriangleMesh {
    let matrix = hyperlattice::Matrix4::rotation_axis_angle(
        &hyperlattice::Vector3::from_xyz(r(axis[0]), r(axis[1]), r(axis[2])),
        degrees.to_radians(),
    )
    .expect("nonzero axis");
    solid::transform(mesh, &matrix).expect("rotation")
}

/// Applies the production Euler rotation using exact degree inputs; failure panics.
fn euler(mesh: &TriangleMesh, degrees: [Real; 3]) -> TriangleMesh {
    let [x, y, z] = degrees;
    solid::rotate(mesh, x, y, z).expect("rotation")
}

/// Compares equal-length position buffers in order by strict X, Y then Z equality.
///
/// Stops at the first mismatch; unresolved comparisons panic. Ignores triangle
/// indices, winding and construction evidence, so it is not mesh/set equality.
fn same_positions(left: &TriangleMesh, right: &TriangleMesh) -> bool {
    left.positions.len() == right.positions.len()
        && left
            .positions
            .iter()
            .zip(right.positions.iter())
            .all(|(a, b)| {
                strictly_equal(&a.x, &b.x)
                    && strictly_equal(&a.y, &b.y)
                    && strictly_equal(&a.z, &b.z)
            })
}

/// Checks exact angle parsing and coordinate equivalence of rotation forms.
///
/// Five spellings must parse to the same rational. An octagonal prism rotated
/// about coordinate axes must have the same ordered positions through Euler and
/// axis-angle paths; positive axis scaling is immaterial and axis negation flips
/// the angle. Triangle rows and provenance are not compared here.
#[test]
fn equivalent_rotation_syntax_gives_identical_exact_geometry() {
    let spellings = ["0.0001", "1e-4", "1/10000", "1E-4", "0.00010"].map(literal);
    for spelling in &spellings[1..] {
        assert_eq!(spelling.exact_rational(), spellings[0].exact_rational());
    }
    let angle = spellings[0].clone();
    let zero = || r(0);
    let cylinder = solid::cylinder(r(8), r(40), 8).expect("cylinder");
    let about_y = euler(&cylinder, [zero(), angle.clone(), zero()]);
    // `rotate(a, v)` with any positive multiple of a coordinate axis is the
    // Euler rotation about it; a negated axis negates the angle.
    for axis in [[0, 1, 0], [0, 7, 0]] {
        assert!(same_positions(&axis_angle(&cylinder, axis, &angle), &about_y));
    }
    let negative = euler(&cylinder, [zero(), -angle.clone(), zero()]);
    assert!(same_positions(
        &axis_angle(&cylinder, [0, -1, 0], &angle),
        &negative
    ));
    assert!(!same_positions(&negative, &about_y));
    for axis in 0..3 {
        let mut degrees = [zero(), zero(), zero()];
        degrees[axis] = angle.clone();
        let mut unit = [0, 0, 0];
        unit[axis] = 1;
        assert!(same_positions(
            &axis_angle(&cylinder, unit, &angle),
            &euler(&cylinder, degrees)
        ));
    }
}

/// Six times the volume of `[0, 2]^3` intersected with its rotation by an
/// angle of sine `s > 0` and cosine `c` about a coordinate axis through the
/// origin: a prism of height 2 over the quadrilateral
/// `(0, 0), (2c, 2s), ((2 - 2s)/c, 2), (0, 2)`, of area `2c + 2(1 - s)^2/c`.
/// A negative angle gives the mirror image, of the same area.
/// The fixture uses `0 < angle < pi/2` with `s² + c² = 1` and positive cosine;
/// this quadrilateral formula is not an unrestricted rotation-angle oracle.
fn rotated_cube_overlap_six_volume(sine: &Real, cosine: &Real) -> Real {
    let one_minus = r(1) - sine.clone();
    let area = r(2) * cosine.clone()
        + (r(2) * one_minus.clone() * one_minus / cosine.clone()).expect("nonzero cosine");
    r(12) * area
}

/// Requires certified cube Booleans at ±0.0001 degrees about all three axes.
///
/// Difference/intersection/union use an independent quadrilateral overlap-volume
/// formula and require native closed-PWN validation to succeed. Exact rotated
/// volume and an XY coordinate round trip at 12.345 degrees supply further
/// checks. Volume plus topology does not alone certify general set equality.
#[test]
fn near_coincident_rotated_cube_booleans_complete_exactly() {
    let cube = solid::cube(r(2)).expect("cube");
    let angle = literal("1e-4");
    let radians = angle.to_radians();
    let (sine, cosine) = (radians.clone().sin(), radians.cos());
    let overlap = rotated_cube_overlap_six_volume(&sine, &cosine);
    for axis in 0..3 {
        for sign in [1, -1] {
            let mut degrees = [r(0), r(0), r(0)];
            degrees[axis] = r(sign) * angle.clone();
            let rotated = euler(&cube, degrees);
            // A rotation keeps the volume exactly: its determinant is
            // sin^2 + cos^2.
            assert_strictly_equal(&six_volume(&rotated), &r(48), "rotated volume");
            for (operation, expected) in [
                (hypermesh::BooleanOp::Difference, r(48) - overlap.clone()),
                (hypermesh::BooleanOp::Intersection, overlap.clone()),
                (hypermesh::BooleanOp::Union, r(96) - overlap.clone()),
            ] {
                let label = format!("axis {axis}, sign {sign}, {operation:?}");
                let outcome = solid::boolean_with_context(
                    &cube,
                    &rotated,
                    operation,
                    GeometryContext::STRICT,
                )
                .unwrap_or_else(|error| panic!("{label}: {error:?}"));
                assert_eq!(outcome.certainty, GeometryCertainty::Certified, "{label}");
                let mesh = outcome.into_value();
                assert!(
                    mesh.validate_closed_pwn(&STRICT_MESH).is_ok(),
                    "{label}: not closed PWN"
                );
                assert_strictly_equal(&six_volume(&mesh), &expected, &label);
            }
        }
    }
    // Rotating by 12.345 degrees and back returns the cube exactly.
    let angle = literal("12.345");
    let there = euler(&cube, [r(0), r(0), angle.clone()]);
    let back = euler(&there, [r(0), r(0), -angle]);
    for (a, b) in back.positions.iter().zip(cube.positions.iter()) {
        assert_strictly_equal(&a.x, &b.x, "round trip x");
        assert_strictly_equal(&a.y, &b.y, "round trip y");
    }
    let union = cube.try_union(&back).expect("strict union");
    assert_eq!(six_volume(&union).exact_rational(), Some(Rational::new(48)));
}

/// Yields a point and an unnormalized outward normal per convex fixture triangle.
/// Requires valid indices, nondegenerate faces and outward winding.
fn convex_planes(mesh: &TriangleMesh) -> impl Iterator<Item = (Vector3, Vector3)> {
    mesh.triangles.iter().map(|triangle| {
        let [a, b, c] = triangle
            .indices()
            .map(|index| mesh.positions[index].to_vector());
        let normal = (&b - &a).cross(&(&c - &a));
        (a, normal)
    })
}

/// Whether `point` lies strictly inside the closed convex mesh `mesh`: every
/// face plane, oriented outward by the face's winding, is negative there.
/// Each sign is decided exactly from the operand's own vertices, so the
/// answer does not depend on the Boolean kernel.
/// Assumes valid indices, nonempty nondegenerate outward triangles and a closed
/// convex boundary. Does not validate these assumptions; an empty triangle list
/// passes vacuously. Boundary points fail the strict negative half-space test.
fn strictly_inside_convex(mesh: &TriangleMesh, point: &hyperlattice::Vector3) -> bool {
    convex_planes(mesh)
        .all(|(a, normal)| strict_sign(&normal.dot(&(point - &a))) == Sign::Negative)
}

/// Checks a strict interior witness for every expected material component.
///
/// Both inputs must be full-dimensional, outward convex polyhedra with only
/// hull or interior vertices. A union contains both vertex means. These
/// intersection fixtures contain the left mean and are convex.
///
/// The open difference is the union of the left interior clipped to each
/// open exterior half-space of the right. Each nonempty clip is convex and
/// has a left vertex strictly outside that plane. Moving that vertex toward
/// the left mean gives a strict witness in the same clip. Thus every component
/// is tested even if it contributes no output triangles. This does not prove
/// the full boundary or exclude extra material. Undecided queries panic.
fn covers_convex_components(
    result: &TriangleMesh,
    left: &TriangleMesh,
    right: &TriangleMesh,
    operation: hypermesh::BooleanOp,
) -> bool {
    let contains = |point: &Point3| {
        let answer =
            solid::contains_point_with_context(result, point, GeometryContext::STRICT)
                .expect("strict component query");
        assert_eq!(answer.certainty, GeometryCertainty::Certified);
        answer.value
    };
    let center = Point3::centroid(&left.positions).expect("left vertex mean");
    assert!(strictly_inside_convex(left, &center.to_vector()));
    match operation {
        hypermesh::BooleanOp::Union => {
            let other = Point3::centroid(&right.positions).expect("right vertex mean");
            assert!(strictly_inside_convex(right, &other.to_vector()));
            contains(&center) && contains(&other)
        },
        hypermesh::BooleanOp::Intersection => {
            assert!(strictly_inside_convex(right, &center.to_vector()));
            contains(&center)
        },
        hypermesh::BooleanOp::Difference => {
            for (a, normal) in convex_planes(right) {
                let side = |p: &Point3| normal.dot(&(p.to_vector() - &a));
                let Some(vertex) = left
                    .positions
                    .iter()
                    .find(|p| strict_sign(&side(p)) == Sign::Positive)
                else {
                    continue;
                };
                let c = side(&center);
                let probe = if strict_sign(&c) == Sign::Positive {
                    center.clone()
                } else {
                    // Halfway to the plane along this segment leaves exactly
                    // half the original positive signed plane value.
                    let d = side(vertex);
                    let t = (&d / (r(2) * (&d - c))).expect("positive plane separation");
                    vertex.lerp(&center, &t)
                };
                assert_eq!(strict_sign(&side(&probe)), Sign::Positive);
                if !contains(&probe) {
                    return false;
                }
            }
            true
        },
        other => panic!("{other:?} is not exercised here"),
    }
}

/// Deleting a 2^-80 slab leaves a perfectly closed unit cube with correct
/// local boundary probes and positive volume. The cutter still requires a
/// second component between its right face and x = 4.
#[test]
fn missing_difference_sliver_fails_component_coverage() {
    let left = solid::cuboid(r(4), r(1), r(1)).unwrap();
    let thin = q(1, 1 << 40) * q(1, 1 << 40);
    let cutter = solid::cuboid(r(3) - thin, r(3), r(3))
        .unwrap()
        .translated(r(1), r(-1), r(-1))
        .unwrap();
    let truncated = solid::cube(r(1)).unwrap();
    let op = hypermesh::BooleanOp::Difference;
    assert_certified_paired_edges(&truncated, "truncated");
    assert_boundary_matches_convex_operands(&truncated, &left, &cutter, op, "truncated");
    let volume = six_volume(&truncated);
    assert_eq!(strict_sign(&volume), Sign::Positive);
    assert_eq!(strict_order(&volume, &six_volume(&left)), Ordering::Less);
    assert!(!covers_convex_components(&truncated, &left, &cutter, op));
    let complete = strict_boolean(&left, &cutter, op);
    assert_eq!(euler_characteristic_and_components(&complete), (4, 2));
    assert!(covers_convex_components(&complete, &left, &cutter, op));
}

/// Combines two exact convex-interior predicates by the selected Boolean truth table.
///
/// Both operand queries run before dispatch. Supports union, intersection and
/// left difference only; other operations panic. Boundary-free queries and the
/// convex/outward/closed operand assumptions belong to the caller.
fn convex_membership(
    operation: hypermesh::BooleanOp,
    left: &TriangleMesh,
    right: &TriangleMesh,
    point: &hyperlattice::Vector3,
) -> bool {
    let (left, right) = (
        strictly_inside_convex(left, point),
        strictly_inside_convex(right, point),
    );
    match operation {
        hypermesh::BooleanOp::Union => left || right,
        hypermesh::BooleanOp::Intersection => left && right,
        hypermesh::BooleanOp::Difference => left && !right,
        other => panic!("{other:?} is not exercised here"),
    }
}

/// Checks exact operand membership at two probes per returned triangle.
///
/// Probes are the centroid plus/minus `2^-60` times the unnormalized cross-product
/// normal, so this multiplier is not a fixed Euclidean distance. Behind must be
/// inside the Boolean set and in front outside, using the operands' own convex
/// half-spaces independently of the arrangement. Assumes valid outward convex
/// operands and nondegenerate result triangles. The fixture chooses a small
/// multiplier but does not prove a minimum separation from other boundaries.
/// These finite probes cannot certify every point on a face or detect an entire
/// missing component; empty results pass this helper vacuously.
fn assert_boundary_matches_convex_operands(
    result: &TriangleMesh,
    left: &TriangleMesh,
    right: &TriangleMesh,
    operation: hypermesh::BooleanOp,
    label: &str,
) {
    let offset = q(1, 1 << 60);
    let third = q(1, 3);
    for triangle in result.triangles.iter() {
        let [a, b, c] = triangle
            .indices()
            .map(|index| result.positions[index].to_vector());
        let centroid = hyperlattice::Vector3(
            [0, 1, 2].map(|axis| (&a.0[axis] + &b.0[axis] + &c.0[axis]) * third.clone()),
        );
        let normal = (&b - &a).cross(&(&c - &a));
        let step =
            |sign: i64| {
                hyperlattice::Vector3([0, 1, 2].map(|axis| {
                    &centroid.0[axis] + &normal.0[axis] * (offset.clone() * r(sign))
                }))
            };
        assert!(
            convex_membership(operation, left, right, &step(-1)),
            "{label}: the set does not lie behind a boundary triangle"
        );
        assert!(
            !convex_membership(operation, left, right, &step(1)),
            "{label}: the set lies in front of a boundary triangle"
        );
    }
}

/// Requires a certified, nonempty Boolean of two convex polygonal cylinder operands.
///
/// Runs native face/edge checks and exact finite probes on both sides of each
/// result triangle. Operand-derived interior witnesses also test components
/// independently of the triangles that were returned.
fn assert_exact_cylinder_boolean(
    left: &TriangleMesh,
    right: &TriangleMesh,
    operation: hypermesh::BooleanOp,
    label: &str,
) -> TriangleMesh {
    let outcome = solid::boolean_with_context(left, right, operation, GeometryContext::STRICT)
        .unwrap_or_else(|error| panic!("{label}: {error:?}"));
    assert_eq!(outcome.certainty, GeometryCertainty::Certified, "{label}");
    let mesh = outcome.into_value();
    assert!(!mesh.triangles.is_empty(), "{label}: empty");
    assert_certified_paired_edges(&mesh, label);
    assert_boundary_matches_convex_operands(&mesh, left, right, operation, label);
    assert!(
        covers_convex_components(&mesh, left, right, operation),
        "{label}: missing material"
    );
    mesh
}

/// Constructs eight coordinate-axis rotation fixtures with required strict-success gates.
/// Includes ±0.0001 degrees on each axis and +0.000001/+0.01 about Y.
/// The helper only constructs operands; consuming tests establish Boolean outcomes.
fn decided_cylinder_rotations(cylinder: &TriangleMesh) -> Vec<(&'static str, TriangleMesh)> {
    let angle = literal("0.0001");
    let zero = || r(0);
    vec![
        ("+x", euler(cylinder, [angle.clone(), zero(), zero()])),
        ("-x", euler(cylinder, [-angle.clone(), zero(), zero()])),
        ("+y", euler(cylinder, [zero(), angle.clone(), zero()])),
        ("-y", euler(cylinder, [zero(), -angle.clone(), zero()])),
        ("+z", euler(cylinder, [zero(), zero(), angle.clone()])),
        ("-z", euler(cylinder, [zero(), zero(), -angle])),
        (
            "0.000001 about y",
            euler(cylinder, [zero(), literal("0.000001"), zero()]),
        ),
        (
            "0.01 about y",
            euler(cylinder, [zero(), literal("0.01"), zero()]),
        ),
    ]
}

/// A nonzero rotation below one octagon sector cuts off eight separate
/// corner prisms. Delete one entire lobe from the actual +Z result while
/// leaving the position buffer intact. The seven surviving closed shells
/// still pass the triangle probes but cannot cover all operand witnesses.
fn check_deleted_cylinder_lobe(
    result: &TriangleMesh,
    left: &TriangleMesh,
    right: &TriangleMesh,
) {
    let (euler, labels) = indexed_triangle_components(result);
    assert_eq!(euler, 16);
    let triangles = result
        .triangles
        .iter()
        .zip(&labels)
        .filter_map(|(&triangle, &label)| (label != labels[0]).then_some(triangle))
        .collect();
    let missing = TriangleMesh::new(result.positions.to_vec(), triangles);
    assert_eq!(euler_characteristic_and_components(&missing), (14, 7));
    assert_certified_paired_edges(&missing, "seven lobes");
    let op = hypermesh::BooleanOp::Difference;
    assert_boundary_matches_convex_operands(&missing, left, right, op, "seven lobes");
    assert!(!covers_convex_components(&missing, left, right, op));
}

/// Checks two octagonal-prism differences and the retained four-sided reproduction.
///
/// Positive-Y/Z rotations require positive sliver volume below the source volume,
/// local certification, native face/edge checks and exact boundary probes.
/// For the four-sided difference, APPROXIMATE_512 must also return Certified with
/// the same ordered coordinates and triangle indices as STRICT.
#[test]
fn near_coincident_rotated_cylinder_booleans_complete_exactly() {
    // These regressions exercise points on face edges and the shared plane of
    // coplanar cap triangles. Historical construction-incidence work is recorded
    // in crates/hypermesh/FUTURE_WORK.md; this test does not assert dispatch paths.
    // Differences about y and z run here; the ignored matrix broadens coverage.
    let cylinder = solid::cylinder(r(8), r(40), 8).expect("cylinder");
    for (label, rotated) in decided_cylinder_rotations(&cylinder)
        .iter()
        .filter(|(label, _)| matches!(*label, "+y" | "+z"))
    {
        let sliver = assert_exact_cylinder_boolean(
            &cylinder,
            rotated,
            hypermesh::BooleanOp::Difference,
            label,
        );
        if *label == "+z" {
            check_deleted_cylinder_lobe(&sliver, &cylinder, rotated);
        }
        let volume = six_volume(&sliver);
        assert_eq!(strict_sign(&volume), Sign::Positive, "{label}");
        assert_eq!(
            strict_order(&volume, &six_volume(&cylinder)),
            Ordering::Less,
            "{label}"
        );
    }
    // The smallest recorded reproduction, a rotated 4-gon prism, decides too,
    // and the approximate policy reaches the same rows without consuming its
    // terminal.
    let prism = solid::cylinder(r(8), r(40), 4).expect("prism");
    let rotated = euler(&prism, [r(0), literal("0.0001"), r(0)]);
    let strict = assert_exact_cylinder_boolean(
        &prism,
        &rotated,
        hypermesh::BooleanOp::Difference,
        "4-gon",
    );
    let approximate = solid::boolean_with_context(
        &prism,
        &rotated,
        hypermesh::BooleanOp::Difference,
        GeometryContext::APPROXIMATE_512,
    )
    .expect("approximate difference");
    assert_eq!(approximate.certainty, GeometryCertainty::Certified);
    assert!(same_positions(&approximate.value, &strict));
    assert_eq!(approximate.value.triangles, strict.triangles);
}

/// Constructs skew-axis `(1,1,1)` and compound Euler `(a,-a,a)` fixtures at a=0.0001°.
/// Historical failures involved high-degree trigonometric zero relations (see
/// `crates/hypermesh/FUTURE_WORK.md`). This helper constructs operands only;
/// consuming success gates do not assert which predicate stage proves incidences.
fn skew_cylinder_rotations(cylinder: &TriangleMesh) -> Vec<(&'static str, TriangleMesh)> {
    let angle = literal("0.0001");
    vec![
        ("axis (1, 1, 1)", axis_angle(cylinder, [1, 1, 1], &angle)),
        (
            "compound",
            euler(cylinder, [angle.clone(), -angle.clone(), angle]),
        ),
    ]
}

/// Requires two skew/compound octagonal-prism differences to complete under STRICT.
///
/// Checks local certification, face/edge validity, boundary probes and a positive
/// signed volume below the source volume. It does not assert predicate-stage
/// dispatch counts or a current runtime bound.
#[test]
fn skew_near_coincident_cylinder_rotations_complete_exactly() {
    // Before the extended stage both differences ended `PredicateUndecided`
    // at "Real sign classification" (crates/hypermesh/FUTURE_WORK.md).
    let cylinder = solid::cylinder(r(8), r(40), 8).expect("cylinder");
    for (label, rotated) in skew_cylinder_rotations(&cylinder) {
        let sliver = assert_exact_cylinder_boolean(
            &cylinder,
            &rotated,
            hypermesh::BooleanOp::Difference,
            label,
        );
        let volume = six_volume(&sliver);
        assert_eq!(strict_sign(&volume), Sign::Positive, "{label}");
        assert_eq!(
            strict_order(&volume, &six_volume(&cylinder)),
            Ordering::Less,
            "{label}"
        );
    }
}

/// Retains the ignored eighteen-operation rotation matrix with full fixture resolution.
///
/// Covers eight coordinate-axis differences, four skew/compound unions or
/// intersections, and six positive-Y Booleans across centered/uncentered prisms.
/// Every output uses the same boundary and component checks. The ignore reason's
/// timing is historical guidance, not a fresh performance measurement.
#[test]
#[ignore = "full rotation matrix; run with --release -- --ignored (under a minute)"]
fn near_coincident_rotated_cylinder_boolean_matrix_completes_exactly() {
    let cylinder = solid::cylinder(r(8), r(40), 8).expect("cylinder");
    for (label, rotated) in decided_cylinder_rotations(&cylinder) {
        assert_exact_cylinder_boolean(
            &cylinder,
            &rotated,
            hypermesh::BooleanOp::Difference,
            label,
        );
    }
    for (label, rotated) in skew_cylinder_rotations(&cylinder) {
        for operation in [
            hypermesh::BooleanOp::Union,
            hypermesh::BooleanOp::Intersection,
        ] {
            assert_exact_cylinder_boolean(
                &cylinder,
                &rotated,
                operation,
                &format!("{label} {operation:?}"),
            );
        }
    }
    let centered = solid::center(&cylinder).expect("center");
    for base in [&cylinder, &centered] {
        let rotated = euler(base, [r(0), literal("0.0001"), r(0)]);
        for operation in [
            hypermesh::BooleanOp::Union,
            hypermesh::BooleanOp::Intersection,
            hypermesh::BooleanOp::Difference,
        ] {
            assert_exact_cylinder_boolean(
                base,
                &rotated,
                operation,
                &format!("{operation:?}"),
            );
        }
    }
}

// ---------------------------------------------------------------------------
// Family 6: SynapsCAD `Basics/viral_planter.scad`.
//
// A dodecahedron of circumradius 55 authored as an OpenSCAD polyhedron, with
// s = 55/sqrt(3), phi = (1 + sqrt 5)/2 and vertices (+-s, +-s, +-s),
// (0, +-s/phi, +-s phi) and their cyclic permutations, is cut to the slab
// -14 <= z <= 20 and joined to a hexagonal rim; the cavity (its upper half,
// scaled by 49/55 and lowered by 11), the rim interior, four drains and a
// chamfer cone are subtracted; a hexagonal drip tray is placed beside it.
// Every child must contribute exactly what its own geometry implies, and no
// child may be omitted. OpenSCAD lists polyhedron faces clockwise from
// outside, so the authored surface is inside out; nonzero winding still
// makes it material.

/// Builds the authored radius-55 dodecahedron and returns its positive axis extent.
///
/// Exact golden-ratio coordinates and twelve clockwise-outside pentagons preserve
/// the source's inward orientation. The extent is `55*phi/sqrt(3)`; signed volume
/// and native validity are checked separately by consumers. Construction panics
/// on failure; the helper does not reverse faces to change the authored winding.
fn planter_dodecahedron() -> (TriangleMesh, Real) {
    let phi = ((r(1) + sqrt(5)) / r(2)).expect("division");
    let s = (r(55) / sqrt(3)).expect("division");
    let (c, p, ip) = (
        s.clone(),
        s.clone() * phi.clone(),
        (s / phi).expect("division"),
    );
    let z = r(0);
    let n = |value: &Real| -value.clone();
    let points = [
        [c.clone(), c.clone(), c.clone()],
        [c.clone(), c.clone(), n(&c)],
        [c.clone(), n(&c), c.clone()],
        [c.clone(), n(&c), n(&c)],
        [n(&c), c.clone(), c.clone()],
        [n(&c), c.clone(), n(&c)],
        [n(&c), n(&c), c.clone()],
        [n(&c), n(&c), n(&c)],
        [z.clone(), ip.clone(), p.clone()],
        [z.clone(), ip.clone(), n(&p)],
        [z.clone(), n(&ip), p.clone()],
        [z.clone(), n(&ip), n(&p)],
        [ip.clone(), p.clone(), z.clone()],
        [ip.clone(), n(&p), z.clone()],
        [n(&ip), p.clone(), z.clone()],
        [n(&ip), n(&p), z.clone()],
        [p.clone(), z.clone(), ip.clone()],
        [p.clone(), z.clone(), n(&ip)],
        [n(&p), z.clone(), ip.clone()],
        [n(&p), z, n(&ip)],
    ];
    let faces: [&[usize]; 12] = [
        &[0, 8, 4, 14, 12],
        &[0, 16, 2, 10, 8],
        &[0, 12, 1, 17, 16],
        &[1, 12, 14, 5, 9],
        &[1, 9, 11, 3, 17],
        &[2, 16, 17, 3, 13],
        &[2, 13, 15, 6, 10],
        &[4, 8, 10, 6, 18],
        &[4, 18, 19, 5, 14],
        &[7, 11, 9, 5, 19],
        &[7, 19, 18, 6, 15],
        &[7, 15, 13, 3, 11],
    ];
    (solid::polyhedron(&points, &faces).expect("polyhedron"), p)
}

/// Builds an exact axis-aligned box from integer minimum/maximum corners.
/// Fixture differences must fit i64 and dimensions must satisfy cuboid admission;
/// constructor or translation failures panic.
fn planter_box(min: [i64; 3], max: [i64; 3]) -> TriangleMesh {
    solid::cuboid(r(max[0] - min[0]), r(max[1] - min[1]), r(max[2] - min[2]))
        .expect("cuboid")
        .translated(r(min[0]), r(min[1]), r(min[2]))
        .expect("translation")
}

/// Executes a strict fixture Boolean and requires a locally Certified receipt.
///
/// Panics with the operation on failure and returns the mesh for later checks.
/// This assertion does not erase inherited source qualifications or establish
/// fidelity to an analytic primitive.
fn strict_boolean(
    left: &TriangleMesh,
    right: &TriangleMesh,
    operation: hypermesh::BooleanOp,
) -> TriangleMesh {
    let outcome = solid::boolean_with_context(left, right, operation, GeometryContext::STRICT)
        .unwrap_or_else(|error| panic!("{operation:?}: {error:?}"));
    assert_eq!(
        outcome.certainty,
        GeometryCertainty::Certified,
        "{operation:?}"
    );
    outcome.into_value()
}

/// OpenSCAD's `cylinder(r1, r2, h, $fn = n)`, whose sample k lies at angle
/// 360 k / n degrees from +x. A csgrs frustum starts its samples at -y, so
/// it is turned a quarter turn about z, exactly; for n divisible by four the
/// two sample sets coincide, but the planter's hexagons differ by 30 degrees.
/// Returns the polygonal frustum/cone, retaining its construction qualifications;
/// this phase correction does not recover an analytic cylindrical surface.
fn scad_cylinder(bottom: Real, top: Real, height: Real, segments: usize) -> TriangleMesh {
    let frustum = solid::frustum(bottom, top, height, segments).expect("frustum");
    solid::rotate(&frustum, r(0), r(0), r(90)).expect("quarter turn")
}

/// `cylinder(r = tray_r, h = 6, $fn = 6)` minus its interior from z = 2,
/// placed at (154, 0, 14), with tray_r = 55 * 0.65 + 1 + 2 = 155/4.
/// The cavity radius is 147/4; its seven-unit height extends beyond the outer top.
/// Strict subtraction must be locally certified, and construction failures panic.
fn planter_tray() -> TriangleMesh {
    let outer = scad_cylinder(q(155, 4), q(155, 4), r(6), 6);
    let inner = scad_cylinder(q(147, 4), q(147, 4), r(7), 6)
        .translated(r(0), r(0), r(2))
        .expect("translation");
    strict_boolean(&outer, &inner, hypermesh::BooleanOp::Difference)
        .translated(r(154), r(0), r(14))
        .expect("translation")
}

/// `rotate([180, 0, 0]) cylinder(h = 5, r1 = 0, r2 = 66, $fn = 12)` lowered
/// to z = -14.1: a cone from its apex at z = -14.1 down to z = -19.1.
/// This twelve-sided source child lies below the planter slab floor at -14;
/// consumers separately check that subtraction preserves the triangle rows.
fn planter_chamfer() -> TriangleMesh {
    solid::rotate(&scad_cylinder(r(0), r(66), r(5), 12), r(180), r(0), r(0))
        .expect("rotation")
        .translated(r(0), r(0), q(-141, 10))
        .expect("translation")
}

/// Checks the inward-authored body, regularized slab, inactive chamfer and separate tray.
///
/// Body signed six-volume is compared by a certified `10^-30` enclosure; slab
/// orientation and bounds are checked independently. The below-floor chamfer
/// preserves triangle rows and has no intersection triangles. Tray bounds and
/// signed volume are exact, with native face/edge and index-topology checks.
#[test]
fn planter_body_and_tray_admit_with_exact_measures() {
    let (body, p) = planter_dodecahedron();
    assert_certified_paired_edges(&body, "dodecahedron");
    // Inside out as authored: the signed volume is the negated dodecahedron
    // volume (15 + 7 sqrt 5)/4 a^3 with edge a = 2 s / phi.
    let phi = ((r(1) + sqrt(5)) / r(2)).expect("division");
    let edge = (r(2) * (r(55) / sqrt(3)).expect("division") / phi).expect("division");
    let volume = ((r(15) + r(7) * sqrt(5)) / r(4)).expect("division")
        * edge.clone()
        * edge.clone()
        * edge;
    assert_certified_within(&six_volume(&body), &(r(-6) * volume), "dodecahedron volume");
    let minus_p = -p.clone();
    assert_bounds(
        &body,
        [[&minus_p, &minus_p, &minus_p], [&p, &p, &p]],
        "dodecahedron",
    );

    // The slab is outward oriented; its extreme vertices (+-p, 0, s/phi) and
    // (+-s/phi, +-p, 0) lie inside it.
    let slab = strict_boolean(
        &body,
        &planter_box([-100, -100, -14], [100, 100, 20]),
        hypermesh::BooleanOp::Intersection,
    );
    assert_certified_paired_edges(&slab, "slab");
    assert_eq!(strict_sign(&six_volume(&slab)), Sign::Positive);
    assert_bounds(
        &slab,
        [[&minus_p, &minus_p, &r(-14)], [&p, &p, &r(20)]],
        "slab",
    );
    // The chamfer cone ends below the slab's floor, so it removes nothing.
    let chamfer = planter_chamfer();
    let untouched = strict_boolean(&slab, &chamfer, hypermesh::BooleanOp::Difference);
    assert!(same_triangle_rows(&slab, &untouched));
    let touching = strict_boolean(&slab, &chamfer, hypermesh::BooleanOp::Intersection);
    assert!(touching.triangles.is_empty(), "the chamfer meets the slab");

    // The tray: hexagon areas (3 sqrt 3 / 2) R^2, so six times its volume is
    // 9 sqrt 3 ((155/4)^2 * 6 - (147/4)^2 * 4) = 259713 sqrt 3 / 8.
    let tray = planter_tray();
    assert_certified_paired_edges(&tray, "tray");
    assert_eq!(euler_characteristic_and_components(&tray), (2, 1));
    assert_strictly_equal(&six_volume(&tray), &(q(259_713, 8) * sqrt(3)), "tray volume");
    // Vertices at 0, 60, ... 300 degrees: x reaches the circumradius and y
    // the apothem.
    let apothem = q(155, 8) * sqrt(3);
    assert_bounds(
        &tray,
        [
            [&q(461, 4), &(-apothem.clone()), &r(14)],
            [&q(771, 4), &apothem, &r(20)],
        ],
        "tray",
    );
}

/// Retains the full ignored planter construction with every source child present.
///
/// Builds the slab, rim, cavity, rim interior, four 48-sided drains, disjoint
/// chamfer and separate tray. Each drain's removed signed six-volume matches its
/// polygonal plug within a certified `10^-30` enclosure. Selected memberships,
/// two unobstructed cavity-exit segments, final planter and tray floor witnesses,
/// exact bounds, native face/edge validity
/// and index components constrain the result. Scene volume is also enclosed;
/// these witnesses are not an exhaustive independent set oracle. The ignore
/// reason's runtime estimate is historical, not measured by documentation checks.
#[test]
#[ignore = "full-resolution planter; run with --release -- --ignored (about three minutes)"]
fn viral_planter_keeps_every_child() {
    let (body, p) = planter_dodecahedron();
    let slab = strict_boolean(
        &body,
        &planter_box([-100, -100, -14], [100, 100, 20]),
        hypermesh::BooleanOp::Intersection,
    );
    let rim = scad_cylinder(r(50), r(50), r(4), 6)
        .translated(r(0), r(0), r(16))
        .expect("translation");
    let outer = strict_boolean(&slab, &rim, hypermesh::BooleanOp::Union);
    let upper = strict_boolean(
        &body,
        &planter_box([-100, -100, 0], [100, 100, 120]),
        hypermesh::BooleanOp::Intersection,
    );
    let scale = q(49, 55);
    let cavity = solid::scale(&upper, scale.clone(), scale.clone(), scale)
        .expect("scale")
        .translated(r(0), r(0), r(-11))
        .expect("translation");
    let hollow = strict_boolean(&outer, &cavity, hypermesh::BooleanOp::Difference);
    let rim_interior = scad_cylinder(r(44), r(44), r(6), 6)
        .translated(r(0), r(0), r(15))
        .expect("translation");
    let mut planter = strict_boolean(&hollow, &rim_interior, hypermesh::BooleanOp::Difference);

    // Each drain, at radius 15 and 45 + 90 k degrees, passes through the
    // whole 3-unit floor into the cavity, so it removes exactly the floor
    // plug: 3 times the area 24 * 9 * sin(pi/24) of a 48-gon of radius 3.
    let plug = r(6 * 3 * 216) * (Real::pi() * q(1, 24)).sin();
    let offset = (r(15) * sqrt(2) / r(2)).expect("division");
    for (x, y) in [(1, 1), (-1, 1), (-1, -1), (1, -1)] {
        let drain = scad_cylinder(r(3), r(3), r(13), 48)
            .translated(r(x) * offset.clone(), r(y) * offset.clone(), r(-15))
            .expect("translation");
        let before = six_volume(&planter);
        planter = strict_boolean(&planter, &drain, hypermesh::BooleanOp::Difference);
        assert_certified_within(&(before - six_volume(&planter)), &plug, "drain plug");
        let axis =
            hyperlattice::Point3::new(r(x) * offset.clone(), r(y) * offset.clone(), q(-25, 2));
        assert_eq!(
            solid::contains_point(&planter, &axis),
            Ok(false),
            "drain ({x}, {y})"
        );
    }
    // The chamfer cone lies below the floor and removes nothing.
    let chamfer = planter_chamfer();
    let chamfered = strict_boolean(&planter, &chamfer, hypermesh::BooleanOp::Difference);
    assert!(same_triangle_rows(&planter, &chamfered));
    assert_certified_paired_edges(&chamfered, "planter");
    assert_eq!(euler_characteristic_and_components(&chamfered).1, 1);
    let minus_p = -p.clone();
    assert_bounds(
        &chamfered,
        [[&minus_p, &minus_p, &r(-14)], [&p, &p, &r(20)]],
        "planter",
    );

    // Membership from the source's half-spaces. The floor and wall are body
    // material; (25, 43, 18) lies outside the body, under the rim's corner at
    // (25, 25 sqrt 3); (40, 0, 31/2) is body material outside the cavity that
    // only the rim interior removes; the centre is cavity.
    let point = |x: Real, y: Real, z: Real| hyperlattice::Point3::new(x, y, z);
    for (probe, inside) in [
        (point(r(0), r(0), q(-25, 2)), true),
        (point(r(48), r(0), r(0)), true),
        (point(r(25), r(43), r(18)), true),
        (point(r(40), r(0), q(31, 2)), false),
        (point(r(0), r(0), r(0)), false),
        (point(r(0), r(0), q(-29, 2)), false),
    ] {
        assert_eq!(
            solid::contains_point(&chamfered, &probe),
            Ok(inside),
            "{probe:?}"
        );
    }
    // The cavity breaks through the two lower faces with normals
    // (0, +-phi, -1): at its floor z = -11 it reaches |y| = 49 p / 55 = 45.78
    // on the y axis, where those faces bound the body at |y| = 44.59. The
    // segment from inside the cavity to outside the body at z = -10.5 never
    // crosses the planter's surface, so the cavity opens to the outside there.
    for sign in [1, -1] {
        let segment = [
            point(r(0), r(40 * sign), q(-21, 2)),
            point(r(0), r(50 * sign), q(-21, 2)),
        ];
        assert_eq!(solid::contains_point(&chamfered, &segment[0]), Ok(false));
        assert_eq!(
            solid::polyline_intersections(&chamfered, &segment),
            Ok(Vec::new())
        );
    }

    // The tray stays a separate part: the scene has two components and the
    // volume of both.
    let tray = planter_tray();
    let scene = strict_boolean(&chamfered, &tray, hypermesh::BooleanOp::Union);
    assert_certified_paired_edges(&scene, "scene");
    assert_eq!(euler_characteristic_and_components(&scene).1, 2);
    // The common axis of the planter misses all four drains. The tray axis
    // crosses the floor from z = 14 to 16, then its open cavity.
    for (probe, inside) in [
        (point(r(0), r(0), q(-25, 2)), true),
        (point(r(154), r(0), r(15)), true),
        (point(r(154), r(0), r(17)), false),
    ] {
        assert_eq!(solid::contains_point(&scene, &probe), Ok(inside), "{probe:?}");
    }
    assert_certified_within(
        &six_volume(&scene),
        &(six_volume(&chamfered) + q(259_713, 8) * sqrt(3)),
        "scene volume",
    );
}
