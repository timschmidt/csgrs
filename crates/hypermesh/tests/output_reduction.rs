//! Exact boundary reduction on box, prism and tetrahedron fixtures.
//!
//! Check removable planar vertices and straight crease subdivisions alongside
//! retained contacts. Successive Booleans exercise retained support planes,
//! expression depth and deterministic oriented triangle rows. Each fixture
//! checks the invariants available for its own geometry.

use std::collections::BTreeSet;

use hypermesh::{
    BooleanExpression, BooleanMeshBatch, BooleanMeshResult, BooleanOp, BooleanProgram,
    MeshCertainty, MeshContext, Point3, PredicatePolicy, Real, Triangle, TriangleMesh,
    boolean_mesh_closure_evidence,
};
use hyperreal::Rational;

/// Require certified mesh decisions throughout these reduction fixtures.
const STRICT: MeshContext = MeshContext::new(PredicatePolicy::STRICT);

/// Build a rational coordinate from integers with a nonzero denominator.
fn q(numerator: i64, denominator: i64) -> Real {
    (Real::from(numerator) / Real::from(denominator)).unwrap()
}

/// Embed an integer as an exact real coordinate.
fn r(value: i64) -> Real {
    Real::from(value)
}

/// Two outward triangles per face, indexed in the cyclic corner order of each z layer.
const BOX_TRIANGLES: [[usize; 3]; 12] = [
    [4, 5, 6],
    [4, 6, 7],
    [0, 3, 2],
    [0, 2, 1],
    [1, 2, 6],
    [1, 6, 5],
    [0, 4, 7],
    [0, 7, 3],
    [3, 7, 6],
    [3, 6, 2],
    [0, 1, 5],
    [0, 5, 4],
];

/// Enumerate the lower ring then the upper ring, starting each at minimum x and y.
fn box_corners(min: &[Real; 3], max: &[Real; 3]) -> Vec<Point3> {
    (0..8)
        .map(|corner: usize| {
            let x = if matches!(corner % 4, 1 | 2) {
                &max[0]
            } else {
                &min[0]
            };
            let y = if matches!(corner % 4, 2 | 3) {
                &max[1]
            } else {
                &min[1]
            };
            let z = if corner >= 4 { &max[2] } else { &min[2] };
            Point3::new(x.clone(), y.clone(), z.clone())
        })
        .collect()
}

/// Build a mesh from the supplied exact positions and oriented triangle indices.
fn mesh(positions: Vec<Point3>, triangles: &[[usize; 3]]) -> TriangleMesh {
    TriangleMesh::new(
        positions,
        triangles
            .iter()
            .map(|&[a, b, c]| Triangle::new(a, b, c))
            .collect(),
    )
}

/// Triangulate the six faces of a box with ordered exact coordinate limits.
fn exact_box(min: [Real; 3], max: [Real; 3]) -> TriangleMesh {
    mesh(box_corners(&min, &max), &BOX_TRIANGLES)
}

/// Construct an axis-aligned fixture from integer lower and upper corners.
fn integer_box(min: [i64; 3], max: [i64; 3]) -> TriangleMesh {
    exact_box(min.map(r), max.map(r))
}

/// Evaluate the program on borrowed mesh views and require a certified receipt.
fn batch(meshes: &[&TriangleMesh], program: BooleanProgram<'_>) -> BooleanMeshBatch {
    let views = meshes.iter().map(|mesh| mesh.as_ref()).collect::<Vec<_>>();
    let outcome = hypermesh::boolean(&STRICT, &views, program).unwrap();
    assert_eq!(outcome.certainty, MeshCertainty::Certified);
    outcome.value
}

/// Materialize the single bounded result of a binary operation for the next cut.
fn operation(left: &TriangleMesh, right: &TriangleMesh, op: BooleanOp) -> TriangleMesh {
    TriangleMesh::try_from(batch(&[left, right], BooleanProgram::Operation(op))).unwrap()
}

/// The regularized set of one operand, through the Boolean kernel.
fn regularized(mesh: &TriangleMesh) -> TriangleMesh {
    TriangleMesh::try_from(batch(
        &[mesh],
        BooleanProgram::Expressions {
            nodes: &[BooleanExpression::Operand(0)],
            roots: &[0],
        },
    ))
    .unwrap()
}

/// Six times the signed enclosed volume, as an exact rational.
fn six_volume(mesh: &TriangleMesh) -> Rational {
    let mut volume = Real::zero();
    for triangle in mesh.triangles.iter() {
        let [a, b, c] = triangle.indices().map(|index| &mesh.positions[index]);
        volume += &a.x * &(&b.y * &c.z - &b.z * &c.y)
            + &a.y * &(&b.z * &c.x - &b.x * &c.z)
            + &a.z * &(&b.x * &c.y - &b.y * &c.x);
    }
    volume.exact_rational().expect("rational fixture volume")
}

/// Build an integer-valued rational for exact volume and incidence expectations.
fn rational(value: i64) -> Rational {
    Rational::new(value)
}

/// Copy fixture indices into the closure-check carrier with placeholder provenance.
fn as_result(mesh: &TriangleMesh) -> BooleanMeshResult {
    BooleanMeshResult {
        triangles: mesh
            .triangles
            .iter()
            .map(|triangle| triangle.indices().map(|index| index as u32))
            .collect(),
        sources: vec![Default::default(); mesh.triangles.len()],
        exterior_inside: false,
    }
}

/// Require paired geometric edges on unique nondegenerate faces, the expected sizes, the
/// expected exact volume and every vertex used.
fn assert_closed_solid(mesh: &TriangleMesh, triangles: usize, vertices: usize, volume: Rational) {
    let evidence = boolean_mesh_closure_evidence(&as_result(mesh));
    assert!(evidence.is_closed(), "{evidence:?}");
    let closed = mesh.has_paired_geometric_edges(&STRICT).unwrap();
    assert_eq!(closed.certainty, MeshCertainty::Certified);
    assert!(closed.value);
    assert_eq!(
        (mesh.triangles.len(), mesh.positions.len()),
        (triangles, vertices)
    );
    let used = mesh
        .triangles
        .iter()
        .flat_map(|triangle| triangle.indices())
        .collect::<BTreeSet<_>>();
    assert_eq!(used.len(), mesh.positions.len());
    assert_eq!(six_volume(mesh), &volume * &rational(6));
}

/// Order-independent oriented triangle rows, each rotated to its least vertex.
fn rows(mesh: &TriangleMesh) -> BTreeSet<[[String; 3]; 3]> {
    let point = |index: usize| {
        let point = &mesh.positions[index];
        [&point.x, &point.y, &point.z].map(|value| value.exact_rational().unwrap().to_string())
    };
    mesh.triangles
        .iter()
        .map(|triangle| {
            let [a, b, c] = triangle.indices().map(point);
            [
                [a.clone(), b.clone(), c.clone()],
                [b.clone(), c.clone(), a.clone()],
                [c, a, b],
            ]
            .into_iter()
            .min()
            .unwrap()
        })
        .collect()
}

/// Look for a fixture position whose three Real values match structurally.
fn has_point(mesh: &TriangleMesh, [x, y, z]: [Real; 3]) -> bool {
    mesh.positions
        .iter()
        .any(|point| point.x == x && point.y == y && point.z == z)
}

/// The top fan of a box reduces to two triangles and drops its center.
#[test]
fn a_vertex_interior_to_one_plane_is_removed() {
    // The top face of [0, 4] x [0, 4] x [0, 2] is a fan around its centre.
    let mut positions = box_corners(&[0, 0, 0].map(r), &[4, 4, 2].map(r));
    positions.push(Point3::new(r(2), r(2), r(2)));
    let mut triangles = BOX_TRIANGLES[2..].to_vec();
    triangles.extend([[4, 5, 8], [5, 6, 8], [6, 7, 8], [7, 4, 8]]);
    let output = regularized(&mesh(positions, &triangles));
    assert_closed_solid(&output, 12, 8, rational(32));
    assert!(!has_point(&output, [2, 2, 2].map(r)));
}

/// A square cap has either one central subdivision or two interior
/// vertices removed in succession. Each half of the final square must
/// name its own least positive-area contributor, also on the complement.
#[test]
fn reduced_fan_provenance_excludes_edge_and_vertex_contacts() {
    for (interior, cap) in [
        (
            vec![(4, 4)],
            vec![[4, 5, 8], [5, 6, 8], [6, 7, 8], [7, 4, 8]],
        ),
        (
            vec![(2, 3), (6, 5)],
            vec![
                [4, 8, 7],
                [4, 5, 8],
                [5, 9, 8],
                [5, 6, 9],
                [6, 7, 9],
                [7, 8, 9],
            ],
        ),
    ] {
        let mut positions = box_corners(&[0, 0, 0].map(r), &[8, 8, 4].map(r));
        positions.extend(
            interior
                .into_iter()
                .map(|(x, y)| Point3::new(r(x), r(y), r(4))),
        );
        let mut faces = cap.clone();
        faces.extend(&BOX_TRIANGLES[2..]);
        let block = mesh(positions, &faces);
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let outcome = hypermesh::boolean(
                &MeshContext::new(policy),
                &[block.as_ref()],
                BooleanProgram::Expressions {
                    nodes: &[BooleanExpression::Operand(0), BooleanExpression::Not(0)],
                    roots: &[0, 1],
                },
            )
            .unwrap();
            assert_eq!(outcome.certainty, MeshCertainty::Certified);
            let output = outcome.value;
            output.validate().unwrap();
            assert_eq!(output.results.len(), 2);
            for (result, orientation) in output.results.iter().zip([1, -1]) {
                assert_eq!(result.exterior_inside, orientation < 0);
                assert_eq!(result.triangles.len(), 12);
                let mut halves = BTreeSet::new();
                for (row, source) in result.triangles.iter().zip(&result.sources) {
                    let vertices = row.map(|i| &output.vertices[i as usize]);
                    if vertices.iter().any(|p| p.z != r(4)) {
                        continue;
                    }
                    // The fan apex at (0,0) fixes the diagonal x = y.
                    // A source has area on a side iff one vertex lies strictly there.
                    let side = |p: &Point3| {
                        (&p.x - &p.y)
                            .exact_rational()
                            .unwrap()
                            .partial_cmp(&rational(0))
                            .unwrap()
                    };
                    let signs = vertices.map(side);
                    assert_eq!(signs.iter().filter(|s| s.is_eq()).count(), 2);
                    let half = signs.into_iter().find(|s| !s.is_eq()).unwrap();
                    assert!(halves.insert(half));
                    let least = cap
                        .iter()
                        .position(|face| face.iter().any(|&i| side(&block.positions[i]) == half))
                        .unwrap();
                    assert_eq!(source.mesh, 0);
                    assert_eq!(
                        source.triangle, least as isize,
                        "{cap:?} {half:?} {policy:?}"
                    );
                    assert_eq!(source.orientation, orientation);
                }
                assert_eq!(halves.len(), 2);
            }
        }
    }
}

/// A midpoint shared by the front and top subdivisions disappears in the regularized box.
#[test]
fn a_vertex_on_a_straight_crease_between_two_planes_is_removed() {
    // The midpoint (2, 0, 2) of the top front edge splits both faces.
    let mut positions = box_corners(&[0, 0, 0].map(r), &[4, 4, 2].map(r));
    positions.push(Point3::new(r(2), r(0), r(2)));
    let mut triangles = BOX_TRIANGLES[2..10].to_vec();
    triangles.extend([
        [4, 8, 7],
        [8, 5, 6],
        [8, 6, 7],
        [0, 1, 5],
        [0, 5, 8],
        [0, 8, 4],
    ]);
    let output = regularized(&mesh(positions, &triangles));
    assert_closed_solid(&output, 12, 8, rational(32));
    assert!(!has_point(&output, [2, 0, 2].map(r)));
}

/// Check the outer and inner corners, boundary size and exact volume of a rectangular through-hole.
#[test]
fn a_through_hole_keeps_only_its_corners() {
    // The hole crosses the diagonal of the block's top and bottom faces, so
    // corefinement creates crossings on that diagonal and on the hole walls.
    let block = integer_box([0, 0, 0], [8, 8, 4]);
    let output = operation(
        &block,
        &integer_box([3, 2, -1], [5, 6, 5]),
        BooleanOp::Difference,
    );
    // Eight block and eight hole corners; the top and bottom are squares
    // with one hole (8 triangles each), plus four sides and four walls.
    assert_closed_solid(&output, 32, 16, rational(8 * 8 * 4 - 2 * 4 * 4));
    for (xs, ys) in [([0, 8], [0, 8]), ([3, 5], [2, 6])] {
        for x in xs {
            for y in ys {
                for z in [0, 4] {
                    assert!(has_point(&output, [x, y, z].map(r)));
                }
            }
        }
    }
    for point in output.positions.iter() {
        let corner = |value: &Real, values: [i64; 4]| values.iter().any(|&v| *value == r(v));
        assert!(corner(&point.x, [0, 8, 3, 5]), "{point:?}");
        assert!(corner(&point.y, [0, 8, 2, 6]), "{point:?}");
        assert!(corner(&point.z, [0, 4, 0, 4]), "{point:?}");
    }
}

/// Two adjacent cubes reduce to the eight corners and twelve triangles of their union.
#[test]
fn coplanar_neighbours_from_different_operands_merge() {
    let output = operation(
        &integer_box([0, 0, 0], [2, 2, 2]),
        &integer_box([2, 0, 0], [4, 2, 2]),
        BooleanOp::Union,
    );
    assert_closed_solid(&output, 12, 8, rational(16));
}

/// Each disjoint rational through-hole adds eight vertices and twenty triangles.
#[test]
fn successive_holes_stay_minimal() {
    // As in the successive-operations corpus: square holes at non-dyadic
    // offsets. Each needs eight vertices and twenty triangles.
    let steps = 6;
    let mut body = integer_box([0, 0, 0], [4 * steps + 4, 8, 4]);
    for k in 1..=steps {
        let x = q(3 * (4 * k - 1) + 1, 3);
        let hole = exact_box(
            [x.clone(), q(26, 7), r(-1)],
            [&x + &q(4, 3), q(31, 7), r(5)],
        );
        body = operation(&body, &hole, BooleanOp::Difference);
        // Volume: block minus k prisms of 4/3 x 5/7 x 4.
        let volume = &rational((4 * steps + 4) * 8 * 4) - &(&rational(80 * k) / &rational(21));
        assert_closed_solid(&body, (12 + 20 * k) as usize, (8 + 8 * k) as usize, volume);
    }
}

/// Reapplying either cutter to crossed axial tunnels preserves the oriented rational triangles.
#[test]
fn repeating_a_cut_that_leaves_the_set_unchanged_is_a_fixed_point() {
    let block = integer_box([0, 0, 0], [12, 12, 12]);
    let z_bar = integer_box([4, 4, -2], [8, 8, 14]);
    let y_bar = integer_box([4, -2, 4], [8, 14, 8]);
    let once = operation(
        &operation(&block, &z_bar, BooleanOp::Difference),
        &y_bar,
        BooleanOp::Difference,
    );
    // Only integer corners of the cross-shaped tunnel and the block remain.
    for point in once.positions.iter() {
        for value in [&point.x, &point.y, &point.z] {
            assert!(value.exact_rational().unwrap().denominator().bits() <= 1);
        }
    }
    let mut repeated = once.clone();
    for cutter in [&z_bar, &y_bar, &z_bar] {
        repeated = operation(&repeated, cutter, BooleanOp::Difference);
        assert_eq!(rows(&repeated), rows(&once));
        assert_eq!(repeated.positions.len(), once.positions.len());
    }
}

/// The shared edge of two boxes stays balanced with both contact endpoints present.
#[test]
fn touching_contacts_and_non_manifold_edges_keep_their_vertices() {
    // The boxes share the edge segment x = y = 2, 1 <= z <= 2. Its endpoints
    // lie on straight creases of one operand but bound a non-manifold edge.
    let output = batch(
        &[
            &integer_box([0, 0, 0], [2, 2, 2]),
            &integer_box([2, 2, 1], [4, 4, 3]),
        ],
        BooleanProgram::Operation(BooleanOp::Union),
    );
    let result = &output.results[0];
    let evidence = boolean_mesh_closure_evidence(result);
    assert!(evidence.has_no_boundary(), "{evidence:?}");
    assert_eq!(evidence.non_manifold_edges, 1);
    let positions = output.vertices.clone();
    let mesh = TriangleMesh::new(
        positions.to_vec(),
        result
            .triangles
            .iter()
            .map(|&[a, b, c]| Triangle::new(a as usize, b as usize, c as usize))
            .collect(),
    );
    assert!(has_point(&mesh, [2, 2, 1].map(r)));
    assert!(has_point(&mesh, [2, 2, 2].map(r)));
    assert_eq!(six_volume(&mesh), rational(6 * 16));
    // Eight corners per box. Each contact endpoint splits two faces of the
    // other box into three triangles: 2 * (4 * 2 + 2 * 3) triangles.
    assert_eq!((result.triangles.len(), mesh.positions.len()), (28, 16));
}

/// The complement of a drilled solid uses the same reduced triangles with reversed winding.
#[test]
fn complement_and_operand_rows_reduce_identically() {
    // The complement selects the same boundary with reversed orientation.
    let block = integer_box([0, 0, 0], [8, 8, 4]);
    let hole = integer_box([3, 2, -1], [5, 6, 5]);
    let output = batch(
        &[&block, &hole],
        BooleanProgram::Expressions {
            nodes: &[
                BooleanExpression::Operand(0),
                BooleanExpression::Operand(1),
                BooleanExpression::Not(1),
                BooleanExpression::And([0, 2]),
                BooleanExpression::Not(3),
            ],
            roots: &[3, 4],
        },
    );
    let [difference, complement] = [&output.results[0], &output.results[1]];
    assert!(!difference.exterior_inside);
    assert!(complement.exterior_inside);
    assert_eq!(difference.triangles.len(), 32);
    let oriented = |result: &BooleanMeshResult, reverse: bool| {
        result
            .triangles
            .iter()
            .map(|&triangle| {
                let mut triangle = triangle;
                if reverse {
                    triangle.swap(1, 2);
                }
                let start = (0..3).min_by_key(|&index| triangle[index]).unwrap();
                [0, 1, 2].map(|offset| triangle[(start + offset) % 3])
            })
            .collect::<BTreeSet<_>>()
    };
    assert_eq!(oriented(difference, false), oriented(complement, true));
}

/// A hexagonal prism of circumradius 1 around `(cx, cy)` for `z` in
/// `[-1, 5]`, with `sqrt(3)` coordinates.
fn hexagonal_drill(cx: i64, cy: i64) -> TriangleMesh {
    let half_root = (Real::from(3).sqrt().unwrap() / r(2)).unwrap();
    let (half, one) = (q(1, 2), r(1));
    let ring = [
        (one.clone(), r(0)),
        (half.clone(), half_root.clone()),
        (-&half, half_root.clone()),
        (-&one, r(0)),
        (-&half, -&half_root),
        (half.clone(), -&half_root),
    ];
    let mut positions = Vec::new();
    for z in [-1, 5] {
        for (x, y) in &ring {
            positions.push(Point3::new(x + &r(cx), y + &r(cy), r(z)));
        }
    }
    let mut triangles = vec![
        [0, 2, 1],
        [0, 3, 2],
        [0, 4, 3],
        [0, 5, 4],
        [6, 7, 8],
        [6, 8, 9],
        [6, 9, 10],
        [6, 10, 11],
    ];
    for i in 0..6 {
        let next = (i + 1) % 6;
        triangles.extend([[i, next, next + 6], [i, next + 6, i + 6]]);
    }
    mesh(positions, &triangles)
}

/// Compare cold and warm hexagonal cuts row for row, including exact positions and closure.
#[test]
fn symbolic_reduction_is_independent_of_cached_approximations() {
    // The block's top diagonal crosses the hole, so reduction triangulates
    // polygons with sqrt(3) coordinates.
    let cold = || {
        operation(
            &integer_box([0, 0, 0], [8, 8, 4]),
            &hexagonal_drill(3, 4),
            BooleanOp::Difference,
        )
    };
    let block = integer_box([0, 0, 0], [8, 8, 4]);
    let drill = hexagonal_drill(3, 4);
    let first = operation(&block, &drill, BooleanOp::Difference);
    // Repeating on the same inputs reuses their cached approximations.
    let warm = operation(&block, &drill, BooleanOp::Difference);
    let fresh = cold();
    for other in [&warm, &fresh] {
        assert_eq!(first.triangles, other.triangles);
        assert_eq!(first.positions, other.positions);
    }
    // Eight block and twelve hole corners; the top and bottom are squares
    // with one hexagonal hole, plus four sides and six walls.
    let evidence = boolean_mesh_closure_evidence(&as_result(&first));
    assert!(evidence.is_closed(), "{evidence:?}");
    assert_eq!((first.triangles.len(), first.positions.len()), (40, 20));
}

/// Recutting a hexagonal hole preserves every oriented triangle, even if
/// compaction assigns different indices to the twenty exact corners.
#[test]
fn repeated_symbolic_cut_preserves_the_oriented_boundary() {
    let block = integer_box([0, 0, 0], [8, 8, 4]);
    let drill = hexagonal_drill(3, 4);
    let mut corners = block.positions.to_vec();
    for z in [0, 4] {
        corners.extend(
            drill.positions[..6]
                .iter()
                .map(|p| Point3::new(p.x.clone(), p.y.clone(), r(z))),
        );
    }
    let oriented_rows = |mesh: &TriangleMesh| {
        let ids: Vec<_> = mesh
            .positions
            .iter()
            .map(|p| {
                corners
                    .iter()
                    .position(|q| {
                        [(&p.x, &q.x), (&p.y, &q.y), (&p.z, &q.z)].into_iter().all(
                            |(left, right)| {
                                hyperlimit::compare_reals(left, right, PredicatePolicy::STRICT)
                                    .value()
                                    == Some(std::cmp::Ordering::Equal)
                            },
                        )
                    })
                    .expect("expected an exact block or hole corner")
            })
            .collect();
        assert_eq!(ids.len(), corners.len());
        assert_eq!(ids.iter().collect::<BTreeSet<_>>().len(), corners.len());
        assert_eq!(mesh.triangles.len(), 40);
        let rows: BTreeSet<_> = mesh
            .triangles
            .iter()
            .map(|triangle| {
                let mut row = triangle.indices().map(|i| ids[i]);
                let start = (0..3).min_by_key(|&i| row[i]).unwrap();
                row.rotate_left(start);
                row
            })
            .collect();
        assert_eq!(rows.len(), 40);
        rows
    };
    let first = operation(&block, &drill, BooleanOp::Difference);
    let repeated = operation(&first, &drill, BooleanOp::Difference);
    assert_eq!(oriented_rows(&first), oriented_rows(&repeated));
}

/// Measure the deepest coordinate expression, requiring every bounded DAG traversal to finish.
fn max_coordinate_depth(mesh: &TriangleMesh) -> usize {
    mesh.positions
        .iter()
        .flat_map(|point| [&point.x, &point.y, &point.z])
        .map(|value| {
            let size = value.representation_size(1 << 16);
            assert!(size.complete);
            size.depth
        })
        .max()
        .unwrap_or(0)
}

/// Four separated tilted drills leave the maximum coordinate depth constant as hole count grows.
#[test]
fn tilted_symbolic_drills_keep_constant_coordinate_size() {
    // Hexagonal drills tilted about x by the rotation with cosine 12/13:
    // every hole corner is a drill edge crossing a block face plane, and
    // every coordinate mixes sqrt(3). The merged faces keep the block's own
    // planes, so a later corner is not built on a plane through earlier
    // corners.
    let tilted = |cx: i64| {
        let drill = hexagonal_drill(0, 0);
        let [c, s] = [q(12, 13), q(5, 13)];
        let positions = drill
            .positions
            .iter()
            .map(|point| {
                let z = &point.z + &r(1);
                Point3::new(
                    &point.x + &r(cx),
                    &(&c * &point.y - &s * &z) + &r(4),
                    &(&s * &point.y + &c * &z) - &r(1),
                )
            })
            .collect::<Vec<_>>();
        TriangleMesh::new(positions, drill.triangles.to_vec())
    };
    // No drill corner lies on the block's diagonals, where the arrangement
    // would build it from the crossed edge instead.
    let mut body = integer_box([0, 0, 0], [20, 9, 4]);
    let mut depths = Vec::new();
    for k in 0..4 {
        body = operation(&body, &tilted(3 + 4 * k), BooleanOp::Difference);
        depths.push(max_coordinate_depth(&body));
        let evidence = boolean_mesh_closure_evidence(&as_result(&body));
        assert!(evidence.is_closed(), "{evidence:?}");
        let k = k as usize + 1;
        assert_eq!(
            (body.triangles.len(), body.positions.len()),
            (12 + 28 * k, 8 + 12 * k)
        );
    }
    assert!(
        depths.windows(2).all(|pair| pair[0] == pair[1]),
        "{depths:?}"
    );
}

/// After the first overlap, five successive square cuts retain bounded, constant expression depth.
#[test]
fn overlapping_rotated_cuts_keep_constant_coordinate_depth() {
    // Square cutters rotated 30 degrees about z, each overlapping the last.
    // A cut's new corners are where its walls cross the creases between the
    // block's faces and the previous cut's walls, and those creases run
    // between corners built by earlier cuts. Built from the crease's two
    // retained planes and the cutting wall, a corner does not depend on how
    // the crease's endpoints were built. Interpolating between them
    // deepened the corners with every cut: depth 17, 28, 39, 50 and 61.
    let rotated = |dx: i64| {
        let [c, s] = [(Real::from(3).sqrt().unwrap() / r(2)).unwrap(), q(1, 2)];
        let square = integer_box([0, 0, -1], [3, 3, 5]);
        let positions = square
            .positions
            .iter()
            .map(|point| {
                Point3::new(
                    &(&c * &point.x - &s * &point.y) + &r(dx),
                    &(&s * &point.x + &c * &point.y) + &r(7),
                    point.z.clone(),
                )
            })
            .collect::<Vec<_>>();
        TriangleMesh::new(positions, square.triangles.to_vec())
    };
    let mut body = integer_box([0, 0, 0], [16, 10, 4]);
    let mut depths = Vec::new();
    for k in 1..=5 {
        body = operation(&body, &rotated(2 * k), BooleanOp::Difference);
        let evidence = boolean_mesh_closure_evidence(&as_result(&body));
        assert!(evidence.is_closed(), "{evidence:?}");
        depths.push(max_coordinate_depth(&body));
    }
    // The first cut keeps crossings between its own fresh corners; from the
    // second cut on, every result has the same depth.
    assert!(
        depths[1..].windows(2).all(|pair| pair[0] == pair[1]) && depths[1] <= depths[0],
        "{depths:?}"
    );
}

/// Pairs of coordinates on one axis that are equal but stored as different
/// expressions, which every comparison must prove equal again.
fn unshared_equal_coordinates(mesh: &TriangleMesh) -> usize {
    let mut count = 0;
    for axis in 0..3 {
        let values = mesh
            .positions
            .iter()
            .map(|point| [&point.x, &point.y, &point.z][axis])
            .collect::<Vec<_>>();
        for (index, left) in values.iter().enumerate() {
            for right in &values[index + 1..] {
                if left != right
                    && hyperlimit::compare_reals(left, right, PredicatePolicy::STRICT).value()
                        == Some(std::cmp::Ordering::Equal)
                {
                    count += 1;
                }
            }
        }
    }
    count
}

/// Repeated unions with translated golden-ratio corners leave no certified equal but structurally distinct pairs on any axis.
#[test]
fn equal_output_coordinates_share_one_expression() {
    // Translated copies of a tetrahedron with golden-ratio corners. The
    // copies share their y and z values, and the union's crossings
    // reproduce coordinates of earlier vertices through other expressions.
    // Each output stores the coordinates strict policy proves equal as one
    // expression, so the next union decides them structurally.
    let phi = ((r(1) + Real::from(5).sqrt().unwrap()) / r(2)).unwrap();
    let tetrahedron = |dx: i64| {
        let corner = |x: Real, y: Real, z: Real| Point3::new(&x + &q(dx, 2), y, z);
        mesh(
            vec![
                corner(-phi.clone(), r(0), r(0)),
                corner(phi.clone(), r(0), r(0)),
                corner(r(0), phi.clone(), r(0)),
                corner(r(0), r(0), phi.clone()),
            ],
            &[[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]],
        )
    };
    let mut body = tetrahedron(0);
    for k in 1..=3 {
        body = operation(&body, &tetrahedron(k), BooleanOp::Union);
        let evidence = boolean_mesh_closure_evidence(&as_result(&body));
        assert!(evidence.is_closed(), "{evidence:?}");
        assert_eq!(unshared_equal_coordinates(&body), 0, "union {k}");
    }
}

/// A tetrahedron with faces in z = 0 and y = 0 that meet along the x axis,
/// its base edge `[dx - 1, dx + 1]` on that axis.
fn strip_tetrahedron(dx: i64) -> TriangleMesh {
    mesh(
        vec![
            Point3::new(r(dx - 1), r(0), r(0)),
            Point3::new(r(dx + 1), r(0), r(0)),
            Point3::new(r(dx), r(1), r(0)),
            Point3::new(r(dx), r(0), r(1)),
        ],
        &[[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]],
    )
}

/// Count triangles at the growing crease end when the previous union is the first operand.
#[test]
fn coplanar_union_strips_fan_from_their_oldest_end() {
    // Tetrahedra translated along the x axis by half their base. The union's
    // faces in each plane form a strip whose one side is a single straight
    // edge, so its fewest triangles fan from that edge's two ends. Reduction
    // fans from the least vertex, and the previous union's vertices are used
    // first, so the newest end, where the next tetrahedron lands, keeps two
    // triangles in each strip, and a later coplanar face overlaps a bounded
    // number of them. Plain ear clipping fanned a strip from its newest end
    // instead, which had three triangles there after the second union.
    assert_strips_fan_from_their_oldest_end(false);
}

/// Repeat the bounded crease-incidence check with the new tetrahedron supplied first.
#[test]
fn coplanar_union_strips_fan_from_their_oldest_end_with_the_new_operand_first() {
    // The same unions with the new tetrahedron as the first operand. Its
    // vertices are then used first, and fanning from the first-used vertex
    // put a strip's fan at the growing end, with one more triangle there
    // after every union. Vertices of the operand that retains an earlier
    // Boolean's facts now rank first.
    assert_strips_fan_from_their_oldest_end(true);
}

/// Check closure and the exact number of incident triangles on both coordinate planes after each of six unions.
fn assert_strips_fan_from_their_oldest_end(new_operand_first: bool) {
    // With the new operand first, the earlier results' own rows still list
    // their newest geometry first, and first use is not an age within one
    // operand, so from the second union on the strip in y = 0 keeps three
    // triangles at its newest end. Without the ranking it kept `k + 1` after
    // union `k`.
    let mut body = strip_tetrahedron(0);
    for k in 1..=6 {
        body = if new_operand_first {
            operation(&strip_tetrahedron(k), &body, BooleanOp::Union)
        } else {
            operation(&body, &strip_tetrahedron(k), BooleanOp::Union)
        };
        let evidence = boolean_mesh_closure_evidence(&as_result(&body));
        assert!(evidence.is_closed(), "{evidence:?}");
        let newest = body
            .positions
            .iter()
            .position(|point| {
                point.x == r(k + 1) && point.y == Real::zero() && point.z == Real::zero()
            })
            .expect("the newest crease end is a vertex");
        for (plane, in_plane) in [
            (|point: &Point3| point.z == Real::zero()) as fn(&Point3) -> bool,
            |point: &Point3| point.y == Real::zero(),
        ]
        .into_iter()
        .enumerate()
        {
            let incident = body
                .triangles
                .iter()
                .filter(|triangle| {
                    let indices = triangle.indices();
                    indices.contains(&newest)
                        && indices
                            .iter()
                            .all(|&index| in_plane(&body.positions[index]))
                })
                .count();
            let expected = if new_operand_first && k > 1 && plane == 1 {
                3
            } else {
                2
            };
            assert_eq!(incident, expected, "union {k}, plane {plane}");
        }
    }
}

/// Check the claimed source plane and relative orientation of every reduced triangle of a drilled box.
#[test]
fn reduced_outputs_record_plane_provenance() {
    // Every output triangle names a source triangle in its own plane. The
    // reduced top face of the drilled block spans both source triangles of
    // the block's top, so its rows name one of them.
    let block = integer_box([0, 0, 0], [8, 8, 4]);
    let hole = integer_box([3, 2, -1], [5, 6, 5]);
    let output = batch(
        &[&block, &hole],
        BooleanProgram::Operation(BooleanOp::Difference),
    );
    let result = &output.results[0];
    assert_eq!(result.triangles.len(), result.sources.len());
    for (triangle, source) in result.triangles.iter().zip(&result.sources) {
        let (source_mesh, offset, orientation) = match source.mesh {
            0 => (&block, 0, 1),
            1 => (&hole, block.triangles.len(), -1),
            other => panic!("unknown source mesh {other}"),
        };
        let local = usize::try_from(source.triangle)
            .unwrap()
            .checked_sub(offset)
            .unwrap();
        let [a, b, c] = source_mesh.triangles[local]
            .indices()
            .map(|index| source_mesh.positions[index].clone());
        // Each output vertex lies in the plane of its named source triangle.
        for &vertex in triangle {
            let p = &output.vertices[vertex as usize];
            let ab = [&b.x - &a.x, &b.y - &a.y, &b.z - &a.z];
            let ac = [&c.x - &a.x, &c.y - &a.y, &c.z - &a.z];
            let ap = [&p.x - &a.x, &p.y - &a.y, &p.z - &a.z];
            let determinant = &ab[0] * &(&ac[1] * &ap[2] - &ac[2] * &ap[1])
                - &ab[1] * &(&ac[0] * &ap[2] - &ac[2] * &ap[0])
                + &ab[2] * &(&ac[0] * &ap[1] - &ac[1] * &ap[0]);
            assert_eq!(determinant.exact_rational(), Some(rational(0)));
        }
        assert_eq!(source.orientation, orientation);
        let source_normal = (&b - &a).cross(&(&c - &a));
        let [p, q, r] = triangle.map(|index| &output.vertices[index as usize]);
        let output_normal = (q - p).cross(&(r - p));
        let alignment = source_normal.dot(&output_normal).exact_rational().unwrap();
        assert!(if orientation > 0 {
            alignment.is_positive()
        } else {
            alignment.is_negative()
        });
    }
    assert_eq!(result.triangles.len(), 32);
}
