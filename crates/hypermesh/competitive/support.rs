//! Shared mesh Boolean fixtures and measurement adapters for tests, examples and benchmarks.
//! Native expression results and projected binary64 diagnostics have separate evidence.

use std::collections::{BTreeMap, BTreeSet, VecDeque};

mod yeahright;

use boolmesh::prelude::{Manifold as BoolmeshManifold, OpType as BoolmeshOp, compute_boolean};
use hypermesh::{
    BooleanExpression, BooleanMeshBatch, BooleanOp, BooleanProgram, MeshContext, MeshOutcome,
    Point3, PredicatePolicy, Real, Triangle, TriangleMesh, boolean, certify_convex_mesh,
};
use hyperreal::Rational;
use manifold_rust::{
    manifold::Manifold as ManifoldRs,
    types::{Error as ManifoldError, MeshGL64},
};
use three_d_asset::{Indices, Positions, TriMesh};
use tri_mesh::Mesh as TriMeshHalfEdge;

/// Relative tolerance with an absolute floor for metric comparisons, also the absolute threshold
/// for doubled triangle area.
const METRIC_TOLERANCE: f64 = 1.0e-8;
/// Multiply projected coordinates by this factor before rounding to integer diagnostic keys.
const KEY_SCALE: f64 = 1.0e9;
/// Permit the 512-bit approximate predicate terminal for native comparisons. Results carry their
/// own certainty.
pub const APPROXIMATE_CONTEXT: MeshContext = MeshContext::new(PredicatePolicy::APPROXIMATE_512);
/// Require the strict predicate policy for the corresponding native comparison rows.
pub const STRICT_CONTEXT: MeshContext = MeshContext::new(PredicatePolicy::STRICT);
/// Number of equal segments per original edge of each large overlapping box.
pub const LARGE_SUBDIVISIONS: usize = 16;
/// Expected surface size after subdividing all twelve box triangles.
pub const LARGE_TRIANGLES_PER_MESH: usize = 12 * LARGE_SUBDIVISIONS * LARGE_SUBDIVISIONS;
/// Edge subdivision schedules for coincident boxes with competing face diagonals.
pub const DENSE_COPLANAR_DIVISIONS: [usize; 3] = [4, 16, 32];
/// Strip counts per direction in the slab crossing stress family.
pub const DENSE_CROSSING_GRID_LINE_COUNTS: [usize; 3] = [5, 17, 65];
/// Number of disjoint grid cells contributing one shell to each operand.
pub const SPARSE_MULTISHELL_COUNTS: [usize; 3] = [8, 64, 512];
/// Numbers of separated crossing-shell pairs inside the self-intersecting operand.
pub const SELF_PWN_CLUSTER_COUNTS: [usize; 3] = [8, 64, 512];
/// Construction depths counting the initial square root and successive sine applications.
pub const DEEP_SYMBOLIC_TRANSLATION_DEPTHS: [usize; 4] = [1, 8, 32, 128];
/// Box edge segments held fixed while the exact similarity coefficient grows in width.
pub const WIDE_RATIONAL_DIVISIONS: usize = 16;
/// Binary denominator exponents for the near-unit exact similarity.
pub const WIDE_RATIONAL_SHIFTS: [u32; 3] = [64, 512, 2048];
/// Box edge segments held fixed while the z thickness decreases.
pub const THIN_DYADIC_DIVISIONS: usize = 16;
/// Powers of two dividing the exact z coordinates of sheared boxes.
pub const THIN_DYADIC_SHIFTS: [u32; 3] = [64, 512, 2048];
/// Initial edge segmentation of the snapped control hull before midpoint refinement.
pub const YEAHRIGHT_SUBDIVISIONS: usize = 2;
/// Position records expected in the original verified control OBJ.
pub const YEAHRIGHT_CONTROL_VERTICES: usize = 5_687;
/// Triangle rows expected from the original control OBJ before hull construction.
pub const YEAHRIGHT_CONTROL_TRIANGLES: usize = 11_894;
/// Final segments per original hull edge in the two larger memory workloads.
pub const YEAHRIGHT_STRESS_SUBDIVISIONS: [usize; 2] = [4, 8];

/// Bounded binary set operations common to the three comparison engines.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Operation {
    /// Retain material belonging to either operand.
    Union,
    /// Retain the common solid material.
    Intersection,
    /// Retain the left solid after removing the right.
    Difference,
}

impl Operation {
    /// Fixture expectation order shared by volume and bounds tables.
    pub const ALL: [Self; 3] = [Self::Union, Self::Intersection, Self::Difference];

    /// Stable lowercase operation label used in benchmark IDs and failure messages.
    pub const fn name(self) -> &'static str {
        match self {
            Self::Union => "union",
            Self::Intersection => "intersection",
            Self::Difference => "difference",
        }
    }

    /// Select the native two-operand program operator.
    fn hypermesh(self) -> BooleanOp {
        match self {
            Self::Union => BooleanOp::Union,
            Self::Intersection => BooleanOp::Intersection,
            Self::Difference => BooleanOp::Difference,
        }
    }

    /// Translate the comparison operation into boolmesh's add, intersect or subtract selector.
    fn boolmesh(self) -> BoolmeshOp {
        match self {
            Self::Union => BoolmeshOp::Add,
            Self::Intersection => BoolmeshOp::Intersect,
            Self::Difference => BoolmeshOp::Subtract,
        }
    }
}

/// Binary64 indexed surface for fixture exchange and projected measurements. Carries no native
/// predicate receipt or source-triangle mapping.
#[derive(Clone, Debug)]
pub struct RawMesh {
    /// Cartesian coordinates in vertex-index order. Distinct indices may have identical
    /// coordinates.
    pub positions: Vec<[f64; 3]>,
    /// Oriented zero-based triples referencing the position table.
    pub triangles: Vec<[usize; 3]>,
}

/// Two comparison surfaces with independently specified regularized volume and bounds
/// expectations for each common operation.
#[derive(Clone, Debug)]
pub struct Case {
    /// Corpus label shared by benchmark rows and diagnostic messages.
    pub name: &'static str,
    /// First input and the material retained by left-minus-right.
    pub left: RawMesh,
    /// Second input and the cutter for left-minus-right.
    pub right: RawMesh,
    /// Solid volumes in union, intersection and left-difference order.
    pub expected_volumes: [f64; 3],
    /// Cartesian extents in operation order, with no bounds for an empty result.
    pub expected_bounds: [Option<Bounds>; 3],
}

/// Named pair of projected fixture surfaces without analytic output tables.
#[derive(Clone, Debug)]
pub struct MeshPair {
    /// Fixture identifier used to select and report the workload.
    pub name: &'static str,
    /// Control surface or its subdivided hull, depending on the fixture.
    pub left: RawMesh,
    /// Clipping box or transformed control paired with the left surface.
    pub right: RawMesh,
}

/// Native inputs retaining their Real coordinate expressions through the Boolean call.
#[derive(Clone, Debug)]
pub struct ExactMeshPair {
    /// Workload label, including the parameter suffix at published stress sizes.
    pub name: &'static str,
    /// First native operand in the shared expression program.
    pub left: TriangleMesh,
    /// Second native operand in the shared expression program.
    pub right: TriangleMesh,
}

/// Import each fixture coordinate as its exact binary value and keep the case name. The returned
/// pair omits the measurement oracle.
pub fn exact_mesh_pair(case: Case) -> ExactMeshPair {
    ExactMeshPair {
        name: case.name,
        left: to_hypermesh(&case.left),
        right: to_hypermesh(&case.right),
    }
}

/// Read the nonzero denominator exponent from a parameterized wide-rational fixture name.
pub fn wide_rational_shift(name: &str) -> Option<u32> {
    fixture_shift(name, "wide_rational_boxes_")
}

/// Read the nonzero thickness exponent from a parameterized thin-box fixture name.
pub fn thin_dyadic_shift(name: &str) -> Option<u32> {
    fixture_shift(name, "thin_dyadic_boxes_")
}

/// Parse a matching prefix followed by a positive u32, returning None for a missing prefix,
/// overflow or invalid suffix.
fn fixture_shift(name: &str, prefix: &str) -> Option<u32> {
    name.strip_prefix(prefix)?
        .parse::<u32>()
        .ok()
        .filter(|shift| *shift != 0)
}

/// Read a positive usize depth from the symbolic translation workload label. Unparameterized or
/// malformed labels yield None.
pub fn deep_symbolic_translation_depth(name: &str) -> Option<usize> {
    name.strip_prefix("deep_symbolic_translated_boxes_")?
        .parse::<usize>()
        .ok()
        .filter(|depth| *depth != 0)
}

impl Case {
    /// Select the analytic volume for the requested Boolean.
    pub fn expected_volume(&self, operation: Operation) -> f64 {
        self.expected_volumes[operation_index(operation)]
    }

    /// Select the analytic bounding box, including the empty result.
    pub fn expected_bounds(&self, operation: Operation) -> Option<Bounds> {
        self.expected_bounds[operation_index(operation)]
    }
}

/// Axis-aligned extrema of a nonempty fixture or projected surface.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bounds {
    /// Lower Cartesian extent on each axis.
    pub min: [f64; 3],
    /// Upper Cartesian extent on each axis.
    pub max: [f64; 3],
}

/// Diagnostic measurements of projected triangles. Quantized edge adjacency and floating
/// arithmetic limit what these checks establish about native geometry.
#[derive(Clone, Debug)]
pub struct Summary {
    /// Distinct quantized position keys, or the number of stored positions when there are no
    /// faces.
    pub vertices: usize,
    /// Number of input face triples, including degenerate rows.
    pub triangles: usize,
    /// Face components connected by shared undirected quantized edges.
    pub components: usize,
    /// Magnitude of the sum of signed origin-tetrahedron volumes. Interpreting it as solid
    /// volume requires consistent boundary winding.
    pub volume: f64,
    /// Sum of unsigned projected triangle areas.
    pub surface_area: f64,
    /// Extrema of all stored positions when faces are present. A faceless mesh has no bounds.
    pub bounds: Option<Bounds>,
    /// Every quantized undirected edge occurs twice with opposite directions. The empty surface
    /// passes.
    pub closed: bool,
    /// Every stored coordinate is finite. Derived metric arithmetic is checked separately where
    /// consumed.
    pub finite: bool,
    /// Every triangle has doubled area above the absolute metric threshold.
    pub nondegenerate: bool,
}

/// Engine-specific imports of the same ordered pair, reusable across operation timings.
pub struct PreparedInputs {
    /// Native triangle meshes built from the exact binary coordinates.
    pub hypermesh: [TriangleMesh; 2],
    /// Manifold inputs constructed by boolmesh from flattened coordinates and indices.
    pub boolmesh: [BoolmeshManifold; 2],
    /// Validated Manifold imports carrying three double-precision position properties per
    /// vertex.
    pub manifold: [ManifoldRs; 2],
}

/// Multiply side lengths for ordered corners of an axis-aligned box.
fn box_volume(min: [f64; 3], max: [f64; 3]) -> f64 {
    (0..3).map(|axis| max[axis] - min[axis]).product()
}

/// Build the corpus's two positive-volume boxes with ordered corners, inclusion-exclusion
/// volumes, and regularized bounds. Only a cut spanning both transverse directions can
/// remove a whole extremal face.
pub(super) fn box_case(name: &'static str, inputs: [([f64; 3], [f64; 3]); 2]) -> Case {
    let [(left_min, left_max), (right_min, right_max)] = inputs;
    let intersection_min = std::array::from_fn(|axis| left_min[axis].max(right_min[axis]));
    let intersection_max = std::array::from_fn(|axis| left_max[axis].min(right_max[axis]));
    let intersection_volume = (0..3)
        .map(|axis| (intersection_max[axis] - intersection_min[axis]).max(0.0))
        .product::<f64>();
    let left_volume = box_volume(left_min, left_max);
    let right_volume = box_volume(right_min, right_max);
    let covered: [bool; 3] = std::array::from_fn(|axis| {
        right_min[axis] <= left_min[axis] && left_max[axis] <= right_max[axis]
    });
    let mut difference = Bounds {
        min: left_min,
        max: left_max,
    };
    for axis in 0..3 {
        if covered[(axis + 1) % 3] && covered[(axis + 2) % 3] {
            if right_min[axis] <= left_min[axis] {
                difference.min[axis] = left_min[axis].max(right_max[axis]);
            }
            if left_max[axis] <= right_max[axis] {
                difference.max[axis] = left_max[axis].min(right_min[axis]);
            }
        }
    }
    Case {
        name,
        left: box_mesh(left_min, left_max),
        right: box_mesh(right_min, right_max),
        expected_volumes: [
            left_volume + right_volume - intersection_volume,
            intersection_volume,
            left_volume - intersection_volume,
        ],
        expected_bounds: [
            Some(Bounds {
                min: std::array::from_fn(|axis| left_min[axis].min(right_min[axis])),
                max: std::array::from_fn(|axis| left_max[axis].max(right_max[axis])),
            }),
            (intersection_volume > 0.0).then_some(Bounds {
                min: intersection_min,
                max: intersection_max,
            }),
            (!covered.into_iter().all(|full| full)).then_some(difference),
        ],
    }
}

/// Map each position once and preserve face indices and winding order. Callers choose an
/// orientation-preserving map for solid fixtures.
fn transform_mesh(mesh: &RawMesh, transform: impl Fn([f64; 3]) -> [f64; 3]) -> RawMesh {
    RawMesh {
        positions: mesh.positions.iter().copied().map(transform).collect(),
        triangles: mesh.triangles.clone(),
    }
}

/// Two crossing L1 balls. Their intersection has no strictly contained source
/// vertex, so classification must be derived from the complete face
/// arrangement rather than a vertex-containment shortcut.
pub fn crossing_octahedra_case() -> Case {
    Case {
        name: "crossing_octahedra",
        left: octahedron([0.0; 3], 3.0),
        right: octahedron([1.0; 3], 3.0),
        expected_volumes: [58.5, 13.5, 22.5],
        expected_bounds: [
            Some(Bounds {
                min: [-3.0; 3],
                max: [4.0; 3],
            }),
            Some(Bounds {
                min: [-1.5; 3],
                max: [2.5; 3],
            }),
            Some(Bounds {
                min: [-3.0; 3],
                max: [3.0; 3],
            }),
        ],
    }
}

/// Two boxes under the integer affine map `(u, v, w) -> (2u + v, 2v, 2w)`.
/// The determinant is eight. Constant-u faces become oblique while the y and z
/// bounds can still be read directly from the scaled operand intervals.
pub fn affine_boxes_case() -> Case {
    let affine = |mesh: &RawMesh| transform_mesh(mesh, |[u, v, w]| [2.0 * u + v, 2.0 * v, 2.0 * w]);
    Case {
        name: "affine_boxes",
        left: affine(&box_mesh([0.0; 3], [2.0; 3])),
        right: affine(&box_mesh([1.0, 0.0, 0.0], [3.0, 2.0, 2.0])),
        expected_volumes: [96.0, 32.0, 32.0],
        expected_bounds: [
            Some(Bounds {
                min: [0.0; 3],
                max: [8.0, 4.0, 4.0],
            }),
            Some(Bounds {
                min: [2.0, 0.0, 0.0],
                max: [6.0, 4.0, 4.0],
            }),
            Some(Bounds {
                min: [0.0; 3],
                max: [4.0, 4.0, 4.0],
            }),
        ],
    }
}

/// Build the partially overlapping axis-aligned pair used as the base for subdivision and exact
/// scalar stress cases.
pub fn overlapping_boxes_case() -> Case {
    box_case(
        "overlapping_boxes",
        [
            ([0.0, 0.0, 0.0], [4.0, 4.0, 4.0]),
            ([2.0, 1.0, 1.0], [6.0, 3.0, 5.0]),
        ],
    )
}

/// Assemble bounded competitor cases covering containment, contact, crossings, disconnected
/// shells and a clipped torus.
pub fn corpus() -> Vec<Case> {
    vec![
        overlapping_boxes_case(),
        box_case(
            "disjoint_boxes",
            [
                ([0.0, 0.0, 0.0], [2.0, 2.0, 2.0]),
                ([3.0, 1.0, 0.0], [5.0, 3.0, 2.0]),
            ],
        ),
        box_case(
            "nested_boxes",
            [
                ([0.0, 0.0, 0.0], [6.0, 6.0, 6.0]),
                ([2.0, 1.0, 2.0], [4.0, 5.0, 4.0]),
            ],
        ),
        box_case(
            "identical_boxes",
            [
                ([0.0, 0.0, 0.0], [4.0, 4.0, 4.0]),
                ([0.0, 0.0, 0.0], [4.0, 4.0, 4.0]),
            ],
        ),
        box_case(
            "face_touching_boxes",
            [
                ([0.0, 0.0, 0.0], [2.0, 2.0, 2.0]),
                ([2.0, 0.0, 0.0], [4.0, 2.0, 2.0]),
            ],
        ),
        box_case(
            "partial_face_touching_boxes",
            [
                ([0.0, 0.0, 0.0], [2.0, 2.0, 2.0]),
                ([2.0, 1.0, 0.0], [4.0, 3.0, 2.0]),
            ],
        ),
        Case {
            name: "overlapping_tetrahedra",
            left: tetrahedron([0.0, 0.0, 0.0], 4.0),
            right: tetrahedron([1.0, 1.0, 1.0], 4.0),
            expected_volumes: [127.0 / 6.0, 1.0 / 6.0, 63.0 / 6.0],
            expected_bounds: [
                Some(Bounds {
                    min: [0.0, 0.0, 0.0],
                    max: [5.0, 5.0, 5.0],
                }),
                Some(Bounds {
                    min: [1.0, 1.0, 1.0],
                    max: [2.0, 2.0, 2.0],
                }),
                Some(Bounds {
                    min: [0.0, 0.0, 0.0],
                    max: [4.0, 4.0, 4.0],
                }),
            ],
        },
        crossing_octahedra_case(),
        affine_boxes_case(),
        sparse_multishell_tetrahedra_case(SPARSE_MULTISHELL_COUNTS[0]),
        clipped_voxel_torus_case(9),
    ]
}

/// Closed-PWN Boolean cases whose exact results may be non-manifold at a
/// lower-dimensional contact and therefore are not shared competitor rows.
pub fn lower_dimensional_contact_corpus() -> Vec<Case> {
    vec![
        box_case(
            "edge_touching_boxes",
            [
                ([0.0, 0.0, 0.0], [2.0, 2.0, 2.0]),
                ([2.0, 2.0, 0.0], [4.0, 4.0, 2.0]),
            ],
        ),
        box_case(
            "vertex_touching_boxes",
            [
                ([0.0, 0.0, 0.0], [2.0, 2.0, 2.0]),
                ([2.0, 2.0, 2.0], [4.0, 4.0, 4.0]),
            ],
        ),
        box_case(
            "face_tangent_containment_boxes",
            [
                ([0.0, 0.0, 0.0], [4.0, 4.0, 4.0]),
                ([0.0, 1.0, 1.0], [2.0, 3.0, 3.0]),
            ],
        ),
    ]
}

/// Builds an indexed rectangular voxel torus and clips it through its exact
/// symmetry plane. Known corpus scale points use `outer` values 9, 33, and 65.
pub fn clipped_voxel_torus_case(outer: usize) -> Case {
    assert!(outer >= 9 && (outer - 1).is_multiple_of(4));
    let wall = (outer - 1) / 4;
    let depth = wall;
    let inner = outer - 2 * wall;
    let left = voxel_torus_mesh(outer, wall, depth);
    let cut = outer as f64 / 2.0;
    let right = box_mesh(
        [-1.0, -1.0, -1.0],
        [cut, outer as f64 + 1.0, depth as f64 + 1.0],
    );
    let left_volume = ((outer * outer - inner * inner) * depth) as f64;
    let intersection_volume = left_volume / 2.0;
    let right_volume = (cut + 1.0) * (outer as f64 + 2.0) * (depth as f64 + 2.0);
    Case {
        name: match outer {
            9 => "clipped_voxel_torus_9",
            33 => "clipped_voxel_torus_33",
            65 => "clipped_voxel_torus_65",
            _ => "clipped_voxel_torus",
        },
        left,
        right,
        expected_volumes: [
            left_volume + right_volume - intersection_volume,
            intersection_volume,
            left_volume - intersection_volume,
        ],
        expected_bounds: [
            Some(Bounds {
                min: [-1.0, -1.0, -1.0],
                max: [outer as f64, outer as f64 + 1.0, depth as f64 + 1.0],
            }),
            Some(Bounds {
                min: [0.0, 0.0, 0.0],
                max: [cut, outer as f64, depth as f64],
            }),
            Some(Bounds {
                min: [cut, 0.0, 0.0],
                max: [outer as f64, outer as f64, depth as f64],
            }),
        ],
    }
}

/// Builds two exactly coincident boxes with opposite face diagonals and the
/// same power-of-two surface grid. Every face therefore exercises coplanar
/// overlay while coordinate storage remains bounded exact dyadic.
pub fn dense_coplanar_box_case(divisions: usize) -> Case {
    assert!(divisions >= 2 && divisions.is_power_of_two());
    let mut case = box_case(
        match divisions {
            4 => "dense_coplanar_boxes_4",
            16 => "dense_coplanar_boxes_16",
            32 => "dense_coplanar_boxes_32",
            _ => "dense_coplanar_boxes",
        },
        [
            ([0.0, 0.0, 0.0], [4.0, 4.0, 4.0]),
            ([0.0, 0.0, 0.0], [4.0, 4.0, 4.0]),
        ],
    );
    case.left = subdivide(&case.left, divisions);
    case.right = subdivide(
        &box_mesh_with_alternate_diagonals([0.0; 3], [4.0; 3]),
        divisions,
    );
    let triangles_per_mesh = 12 * divisions * divisions;
    assert_eq!(case.left.triangles.len(), triangles_per_mesh);
    assert_eq!(case.right.triangles.len(), triangles_per_mesh);
    case
}

/// Enumerate a square ring of occupied lattice cells, emit only exposed quads as oriented
/// triangle pairs and share their integer corners. Requires positive depth and walls with a
/// nonempty central hole.
fn voxel_torus_mesh(outer: usize, wall: usize, depth: usize) -> RawMesh {
    assert!(wall > 0 && depth > 0 && wall * 2 < outer);
    let outer = i32::try_from(outer).expect("voxel torus extent fits i32");
    let wall = i32::try_from(wall).expect("voxel torus wall fits i32");
    let depth = i32::try_from(depth).expect("voxel torus depth fits i32");
    let occupied = (0..outer)
        .flat_map(|x| (0..outer).flat_map(move |y| (0..depth).map(move |z| [x, y, z])))
        .filter(|&[x, y, _]| x < wall || x >= outer - wall || y < wall || y >= outer - wall)
        .collect::<BTreeSet<_>>();
    let faces = [
        ([-1, 0, 0], [[0, 0, 0], [0, 0, 1], [0, 1, 1], [0, 1, 0]]),
        ([1, 0, 0], [[1, 0, 0], [1, 1, 0], [1, 1, 1], [1, 0, 1]]),
        ([0, -1, 0], [[0, 0, 0], [1, 0, 0], [1, 0, 1], [0, 0, 1]]),
        ([0, 1, 0], [[0, 1, 0], [0, 1, 1], [1, 1, 1], [1, 1, 0]]),
        ([0, 0, -1], [[0, 0, 0], [0, 1, 0], [1, 1, 0], [1, 0, 0]]),
        ([0, 0, 1], [[0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]]),
    ];
    let mut vertex_ids = BTreeMap::<[i32; 3], usize>::new();
    let mut positions = Vec::new();
    let mut triangles = Vec::new();
    for &[x, y, z] in &occupied {
        for &(direction, offsets) in &faces {
            let neighbor = [x + direction[0], y + direction[1], z + direction[2]];
            if occupied.contains(&neighbor) {
                continue;
            }
            let grid = offsets.map(|[ox, oy, oz]| [x + ox, y + oy, z + oz]);
            let mut vertices = [0; 4];
            for (slot, coordinates) in vertices.iter_mut().zip(grid) {
                *slot = if let Some(&vertex) = vertex_ids.get(&coordinates) {
                    vertex
                } else {
                    let vertex = positions.len();
                    positions.push(coordinates.map(f64::from));
                    vertex_ids.insert(coordinates, vertex);
                    vertex
                };
            }
            triangles.push([vertices[0], vertices[1], vertices[2]]);
            triangles.push([vertices[0], vertices[2], vertices[3]]);
        }
    }
    let inner = outer - 2 * wall;
    let expected_triangles = 4 * (outer * outer - inner * inner) + 8 * (outer + inner) * depth;
    assert_eq!(
        triangles.len(),
        usize::try_from(expected_triangles).expect("voxel torus triangle count fits usize")
    );
    RawMesh {
        positions,
        triangles,
    }
}

/// Subdivide each base box into the published 3,072 triangles and assert both input sizes.
pub fn large_boolean_case() -> Case {
    let mut case = subdivided_overlapping_boxes(LARGE_SUBDIVISIONS);
    case.name = "subdivided_overlapping_boxes_3072_each";
    assert_eq!(case.left.triangles.len(), LARGE_TRIANGLES_PER_MESH);
    assert_eq!(case.right.triangles.len(), LARGE_TRIANGLES_PER_MESH);
    case
}

/// Split each base triangle into a square number of faces using a positive power-of-two edge
/// count. Retain the original solid expectations.
fn subdivided_overlapping_boxes(divisions: usize) -> Case {
    assert!(divisions > 0 && divisions.is_power_of_two());
    let mut case = overlapping_boxes_case();
    case.left = subdivide(&case.left, divisions);
    case.right = subdivide(&case.right, divisions);
    case
}

/// Construct the exact factor one plus two to the negative shift for the wide-rational box
/// similarity.
pub fn wide_rational_scale(shift: u32) -> Real {
    let denominator = fixture_power_of_two(shift);
    Real::new((&denominator + Rational::one()) / &denominator)
}

/// Raise rational two to the supplied exponent, panicking if the fixture exceeds the eager exact
/// power budget.
fn fixture_power_of_two(shift: u32) -> Rational {
    Rational::new(2)
        .powi(i64::from(shift).into())
        .expect("fixture shift fits Hyperreal's eager exact budget")
}

/// Applies one positive exact-rational similarity to an overlapping-box
/// surface grid. The scale `(2^shift + 1) / 2^shift` keeps geometry and its
/// binary64 approximation bounded while growing exact numerator and
/// denominator width through fixed-word and arbitrary-width schedules.
pub fn wide_rational_overlapping_box_case(divisions: usize, shift: u32) -> ExactMeshPair {
    let scale = wide_rational_scale(shift);
    let scale_mesh = |mesh: &RawMesh| {
        let exact = to_hypermesh(mesh);
        TriangleMesh::new(
            exact
                .positions
                .iter()
                .map(|point| Point3::new(&point.x * &scale, &point.y * &scale, &point.z * &scale))
                .collect(),
            exact.triangles.to_vec(),
        )
    };
    let case = subdivided_overlapping_boxes(divisions);
    ExactMeshPair {
        name: match (divisions, shift) {
            (WIDE_RATIONAL_DIVISIONS, 64) => "wide_rational_boxes_64",
            (WIDE_RATIONAL_DIVISIONS, 512) => "wide_rational_boxes_512",
            (WIDE_RATIONAL_DIVISIONS, 2048) => "wide_rational_boxes_2048",
            _ => "wide_rational_boxes",
        },
        left: scale_mesh(&case.left),
        right: scale_mesh(&case.right),
    }
}

/// Construct the positive exact z scale two to the negative shift.
pub fn thin_dyadic_scale(shift: u32) -> Real {
    let denominator = fixture_power_of_two(shift);
    Real::new(Rational::one() / denominator)
}

/// Applies the exact affine map `(x, y, z) -> (x + z, y, z / 2^shift)` to a
/// subdivided overlapping-box pair. Its determinant is `2^-shift`, so topology
/// stays fixed while parallel faces and their triangles become arbitrarily
/// close in exact geometry. At the largest corpus point the thin coordinate
/// underflows binary64, but remains an ordinary exact dyadic `Real`.
pub fn thin_dyadic_overlapping_box_case(divisions: usize, shift: u32) -> ExactMeshPair {
    let scale = thin_dyadic_scale(shift);
    let flatten_mesh = |mesh: &RawMesh| {
        let exact = to_hypermesh(mesh);
        TriangleMesh::new(
            exact
                .positions
                .iter()
                .map(|point| Point3::new(&point.x + &point.z, point.y.clone(), &point.z * &scale))
                .collect(),
            exact.triangles.to_vec(),
        )
    };
    let case = subdivided_overlapping_boxes(divisions);
    ExactMeshPair {
        name: match (divisions, shift) {
            (THIN_DYADIC_DIVISIONS, 64) => "thin_dyadic_boxes_64",
            (THIN_DYADIC_DIVISIONS, 512) => "thin_dyadic_boxes_512",
            (THIN_DYADIC_DIVISIONS, 2048) => "thin_dyadic_boxes_2048",
            _ => "thin_dyadic_boxes",
        },
        left: flatten_mesh(&case.left),
        right: flatten_mesh(&case.right),
    }
}

/// Build the opt-in hull and clipping box at the initial subdivision level.
pub fn yeahright_boolean_case() -> MeshPair {
    yeahright_boolean_case_with_subdivisions(YEAHRIGHT_SUBDIVISIONS)
}

/// Read the opt-in environment switch for external control-mesh acquisition.
pub fn yeahright_enabled() -> bool {
    yeahright::enabled()
}

/// Parse the verified opt-in OBJ and require the published position and triangle counts.
/// Acquisition and parse failures abort fixture setup.
pub fn yeahright_control_mesh() -> RawMesh {
    let mesh = parse_triangle_obj(&yeahright::control_mesh_source());
    assert_eq!(mesh.positions.len(), YEAHRIGHT_CONTROL_VERTICES);
    assert_eq!(mesh.triangles.len(), YEAHRIGHT_CONTROL_TRIANGLES);
    mesh
}

/// Full-resolution exact-empty competitor case used by correctness, heap, and
/// CGAL harnesses.
pub fn yeahright_full_rotated_case() -> MeshPair {
    let source = yeahright_control_mesh();
    let rotated = RawMesh {
        positions: source
            .positions
            .iter()
            .map(|[x, y, z]| [z + 1.0, y + 12.0, 1.0 - x])
            .collect(),
        triangles: source.triangles.clone(),
    };
    MeshPair {
        name: "yeahright_full_resolution_rotated_intersection",
        left: source,
        right: rotated,
    }
}

/// Import both full-resolution surfaces after the rotated copy has been constructed in binary64.
/// Native coordinates are exact relative to those inputs.
pub fn exact_yeahright_full_rotated_case() -> ExactMeshPair {
    let case = yeahright_full_rotated_case();
    ExactMeshPair {
        name: case.name,
        left: to_hypermesh(&case.left),
        right: to_hypermesh(&case.right),
    }
}

/// Require a certified control-point hull under the approximate policy, project and snap its vertices,
/// then subdivide against a fixed clipping box. Accept powers of two from two upward. The
/// published grid precision assumes at most eight segments per edge.
pub fn yeahright_boolean_case_with_subdivisions(subdivisions: usize) -> MeshPair {
    assert!(subdivisions.is_power_of_two());
    assert!(subdivisions >= YEAHRIGHT_SUBDIVISIONS);
    let control = yeahright_control_mesh();
    let hull = hypermesh::convex_hull(&APPROXIMATE_CONTEXT, &to_hypermesh(&control).positions)
        .expect("YeahRight control points span a three-dimensional hull");
    assert_eq!(
        hull.certainty,
        hypermesh::MeshCertainty::Certified,
        "YeahRight control hull"
    );
    let hull = hull.value;
    let base = RawMesh {
        positions: hull
            .positions
            .iter()
            .map(|point| {
                let point = [
                    approximate(&point.x),
                    approximate(&point.y),
                    approximate(&point.z),
                ];
                point.map(snap_yeahright_coordinate)
            })
            .collect(),
        triangles: hull
            .triangles
            .iter()
            .map(|triangle| triangle.indices())
            .collect(),
    };
    let mut left = subdivide(&base, YEAHRIGHT_SUBDIVISIONS);
    for _ in YEAHRIGHT_SUBDIVISIONS.ilog2()..subdivisions.ilog2() {
        left = subdivide_raw_midpoints(&left);
    }
    MeshPair {
        name: match subdivisions {
            2 => "yeahright_control_hull_subdivided_box",
            4 => "yeahright_control_hull_subdivided_4_box",
            8 => "yeahright_control_hull_subdivided_8_box",
            _ => "yeahright_hull_subdivided_box",
        },
        left,
        right: box_mesh([-20.0, -14.0, -20.0], [0.0, 26.0, 20.0]),
    }
}

/// Import both corpus operands for each engine before timing their Booleans.
pub fn prepare(case: &Case) -> PreparedInputs {
    prepare_meshes(&case.left, &case.right)
}

/// Build all three engine-specific pairs in left/right order. Competitor import errors abort
/// fixture setup.
pub fn prepare_meshes(left: &RawMesh, right: &RawMesh) -> PreparedInputs {
    PreparedInputs {
        hypermesh: [to_hypermesh(left), to_hypermesh(right)],
        boolmesh: [to_boolmesh(left), to_boolmesh(right)],
        manifold: [to_manifold(left), to_manifold(right)],
    }
}

/// Require certified convexity of the imported, snapped left hull before preparing the
/// competitor inputs. This check concerns the fixture after projection and subdivision.
pub fn prepare_yeahright(case: &MeshPair) -> PreparedInputs {
    let exact_hull = to_hypermesh(&case.left);
    let convexity = certify_convex_mesh(&APPROXIMATE_CONTEXT, exact_hull.as_ref())
        .expect("the dyadic YeahRight benchmark hull is convex");
    assert_eq!(
        convexity.certainty,
        hypermesh::MeshCertainty::Certified,
        "YeahRight subdivided hull convexity"
    );
    PreparedInputs {
        hypermesh: [exact_hull, to_hypermesh(&case.right)],
        boolmesh: [to_boolmesh(&case.left), to_boolmesh(&case.right)],
        manifold: [to_manifold(&case.left), to_manifold(&case.right)],
    }
}

/// Project the first native result to binary64 for cross-engine measurements.
/// This adapter returns only the projected comparison mesh.
pub fn run_hypermesh(inputs: &[TriangleMesh; 2], operation: Operation) -> RawMesh {
    let batch = run_hypermesh_batch(inputs, operation);
    raw_from_hypermesh_batch(&batch.value, 0)
}

/// Evaluate one operation on the two prepared native meshes. Preserve the
/// local receipt so exact-batch workloads can require certified completion.
pub fn run_hypermesh_batch(
    inputs: &[TriangleMesh; 2],
    operation: Operation,
) -> MeshOutcome<BooleanMeshBatch> {
    boolean(
        &APPROXIMATE_CONTEXT,
        &[inputs[0].as_ref(), inputs[1].as_ref()],
        BooleanProgram::Operation(operation.hypermesh()),
    )
    .unwrap_or_else(|error| panic!("hypermesh {} failed: {error}", operation.name()))
}

/// Materializes the four bounded two-operand results emitted by CGAL's
/// `corefine_and_compute_boolean_operations` from one shared arrangement. Roots are union,
/// intersection, left difference and right difference. The outcome retains local certainty.
pub fn run_hypermesh_all(
    context: &MeshContext,
    inputs: &[TriangleMesh; 2],
) -> MeshOutcome<BooleanMeshBatch> {
    let nodes = [
        BooleanExpression::Operand(0),
        BooleanExpression::Operand(1),
        BooleanExpression::Not(1),
        BooleanExpression::And([0, 2]),
        BooleanExpression::Not(0),
        BooleanExpression::And([1, 4]),
        BooleanExpression::Operation(BooleanOp::Union),
        BooleanExpression::Operation(BooleanOp::Intersection),
    ];
    let roots = [6, 7, 3, 5];
    boolean(
        context,
        &[inputs[0].as_ref(), inputs[1].as_ref()],
        BooleanProgram::Expressions {
            nodes: &nodes,
            roots: &roots,
        },
    )
    .expect("hypermesh shared four-result arrangement failed")
}

/// Run the binary operation and copy its indexed boundary. Normalize boolmesh's empty-position
/// error to an empty result and panic on other failures.
pub fn run_boolmesh(inputs: &[BoolmeshManifold; 2], operation: Operation) -> RawMesh {
    let result = match compute_boolean(&inputs[0], &inputs[1], operation.boolmesh()) {
        Ok(result) => result,
        // boolmesh 0.1.9 reports its valid empty-set result as an error because
        // its Manifold carrier cannot be constructed from an empty position
        // matrix. Normalize that carrier-level convention for comparison.
        Err(error) if error == "empty pos matrix" => {
            return RawMesh {
                positions: Vec::new(),
                triangles: Vec::new(),
            };
        }
        Err(error) => panic!("boolmesh {} failed: {error}", operation.name()),
    };
    RawMesh {
        positions: result
            .ps
            .iter()
            .map(|point| [point.x, point.y, point.z])
            .collect(),
        triangles: result
            .get_indices()
            .into_iter()
            .map(|triangle| [triangle.x, triangle.y, triangle.z])
            .collect(),
    }
}

/// Run the ordered Manifold operation, require successful status and copy the exported boundary.
pub fn run_manifold(inputs: &[ManifoldRs; 2], operation: Operation) -> RawMesh {
    let result = match operation {
        Operation::Union => inputs[0].union(&inputs[1]),
        Operation::Intersection => inputs[0].intersection(&inputs[1]),
        Operation::Difference => inputs[0].difference(&inputs[1]),
    };
    assert_eq!(
        result.status(),
        ManifoldError::NoError,
        "Manifold {} failed",
        operation.name()
    );
    raw_from_manifold(&result)
}

/// Measure oriented volume and unsigned area from projected corners. Round vertex keys for edge
/// balance and connectivity. Out-of-range indices panic. The edge-to-face adjacency can grow
/// quadratically at high-valence edges.
pub fn summarize(mesh: &RawMesh) -> Summary {
    if mesh.triangles.is_empty() {
        return Summary {
            vertices: mesh.positions.len(),
            triangles: 0,
            components: 0,
            volume: 0.0,
            surface_area: 0.0,
            bounds: None,
            closed: true,
            finite: mesh
                .positions
                .iter()
                .flatten()
                .all(|value| value.is_finite()),
            nondegenerate: true,
        };
    }

    let finite = mesh
        .positions
        .iter()
        .flatten()
        .all(|value| value.is_finite());
    let keys = mesh
        .positions
        .iter()
        .map(|position| position.map(quantize))
        .collect::<Vec<_>>();
    let mut edge_uses = BTreeMap::<([i64; 3], [i64; 3]), (usize, i64)>::new();
    let mut edge_faces = BTreeMap::<([i64; 3], [i64; 3]), Vec<usize>>::new();
    let mut volume_numerator = 0.0;
    let mut surface_area = 0.0;
    let mut nondegenerate = true;

    for (face_index, triangle) in mesh.triangles.iter().enumerate() {
        assert!(
            triangle.iter().all(|&index| index < mesh.positions.len()),
            "triangle index is out of range"
        );
        let [a, b, c] = triangle.map(|index| mesh.positions[index]);
        let ab = subtract(b, a);
        let ac = subtract(c, a);
        let area_vector = cross(ab, ac);
        let doubled_area = dot(area_vector, area_vector).sqrt();
        nondegenerate &= doubled_area > METRIC_TOLERANCE;
        surface_area += doubled_area * 0.5;
        volume_numerator += dot(a, cross(b, c));

        for [from, to] in [
            [triangle[0], triangle[1]],
            [triangle[1], triangle[2]],
            [triangle[2], triangle[0]],
        ] {
            let from = keys[from];
            let to = keys[to];
            let (edge, direction) = if from <= to {
                ((from, to), 1)
            } else {
                ((to, from), -1)
            };
            let uses = edge_uses.entry(edge).or_default();
            uses.0 += 1;
            uses.1 += direction;
            edge_faces.entry(edge).or_default().push(face_index);
        }
    }

    let closed = edge_uses
        .values()
        .all(|&(uses, direction)| uses == 2 && direction == 0);
    let bounds = Some(bounds(&mesh.positions));
    let components = component_count(mesh.triangles.len(), edge_faces.values());

    Summary {
        vertices: keys.into_iter().collect::<BTreeSet<_>>().len(),
        triangles: mesh.triangles.len(),
        components,
        volume: volume_numerator.abs() / 6.0,
        surface_area,
        bounds,
        closed,
        finite,
        nondegenerate,
    }
}

/// Require finite coordinates, positive nondegenerate face areas, paired edge uses and the
/// fixture volume and bounds. These are projected diagnostics for the shared corpus.
pub fn assert_summary(engine: &str, case: &Case, operation: Operation, summary: &Summary) {
    assert!(summary.finite, "{engine} produced non-finite coordinates");
    assert!(
        summary.nondegenerate,
        "{engine} produced a degenerate triangle for {} {}",
        case.name,
        operation.name()
    );
    assert!(
        summary.closed,
        "{engine} produced an open or non-manifold surface for {} {}",
        case.name,
        operation.name()
    );
    assert!(
        summary.surface_area.is_finite()
            && (summary.triangles == 0 || summary.surface_area > METRIC_TOLERANCE),
        "{engine} produced an invalid surface area for {} {}",
        case.name,
        operation.name()
    );
    assert_close(
        summary.volume,
        case.expected_volume(operation),
        &format!("{engine} {} {} volume", case.name, operation.name()),
    );
    assert_bounds_close(
        summary.bounds,
        case.expected_bounds(operation),
        &format!("{engine} {} {} bounds", case.name, operation.name()),
    );
}

/// Require finite operands and absolute error at most the tolerance times the larger magnitude,
/// with a scale floor of one. A mismatch panics with the caller's context.
pub fn assert_close(actual: f64, expected: f64, context: &str) {
    let scale = actual.abs().max(expected.abs()).max(1.0);
    assert!(
        actual.is_finite()
            && expected.is_finite()
            && (actual - expected).abs() <= METRIC_TOLERANCE * scale,
        "{context}: expected {expected}, got {actual}"
    );
}

/// Require equal presence of bounds and apply the finite metric tolerance to all six extrema.
pub fn assert_bounds_close(actual: Option<Bounds>, expected: Option<Bounds>, context: &str) {
    match (actual, expected) {
        (None, None) => {}
        (Some(actual), Some(expected)) => {
            for axis in 0..3 {
                assert_close(
                    actual.min[axis],
                    expected.min[axis],
                    &format!("{context} min axis {axis}"),
                );
                assert_close(
                    actual.max[axis],
                    expected.max[axis],
                    &format!("{context} max axis {axis}"),
                );
            }
        }
        (actual, expected) => {
            panic!("{context}: expected {expected:?}, got {actual:?}");
        }
    }
}

/// Import indexed topology into a half-edge mesh and require validity and closure. Return
/// vertex, face and component counts, or three zeros for a faceless input.
pub fn validate_with_tri_mesh(mesh: &RawMesh) -> (usize, usize, usize) {
    if mesh.triangles.is_empty() {
        return (0, 0, 0);
    }
    let asset = to_three_d_asset(mesh);
    let half_edge = TriMeshHalfEdge::new(&asset);
    half_edge
        .is_valid()
        .expect("tri-mesh rejected otherwise valid indexed topology");
    assert!(half_edge.is_closed(), "tri-mesh found a boundary");
    (
        half_edge.no_vertices(),
        half_edge.no_faces(),
        half_edge.connected_components().len(),
    )
}

/// Import finite binary64 coordinates exactly and preserve face indices. Nonfinite coordinates
/// panic at the scalar boundary.
pub fn to_hypermesh(mesh: &RawMesh) -> TriangleMesh {
    TriangleMesh::new(
        mesh.positions
            .iter()
            .map(|point| Point3::new(real(point[0]), real(point[1]), real(point[2])))
            .collect(),
        mesh.triangles
            .iter()
            .map(|triangle| Triangle::new(triangle[0], triangle[1], triangle[2]))
            .collect(),
    )
}

/// Flatten positions and triangle indices for boolmesh's manifold constructor. Invalid fixture
/// input panics.
pub fn to_boolmesh(mesh: &RawMesh) -> BoolmeshManifold {
    let positions = mesh.positions.iter().flatten().copied().collect::<Vec<_>>();
    let indices = mesh.triangles.iter().flatten().copied().collect::<Vec<_>>();
    BoolmeshManifold::new(&positions, &indices).expect("fixture is valid boolmesh input")
}

/// Import an indexed binary64 position-only mesh and require successful Manifold status.
pub fn to_manifold(mesh: &RawMesh) -> ManifoldRs {
    let manifold = ManifoldRs::from_mesh_gl64(&MeshGL64 {
        num_prop: 3,
        vert_properties: mesh.positions.iter().flatten().copied().collect(),
        tri_verts: mesh
            .triangles
            .iter()
            .flatten()
            .map(|&index| index as u64)
            .collect(),
        ..MeshGL64::default()
    });
    assert_eq!(
        manifold.status(),
        ManifoldError::NoError,
        "fixture is valid Manifold input"
    );
    manifold
}

/// Copy projected positions and flatten each oriented face for the half-edge importer. An index
/// exceeding the asset's u32 representation panics.
pub fn to_three_d_asset(mesh: &RawMesh) -> TriMesh {
    TriMesh {
        positions: Positions::F64(
            mesh.positions
                .iter()
                .map(|point| tri_mesh::math::vec3(point[0], point[1], point[2]))
                .collect(),
        ),
        indices: Indices::U32(
            mesh.triangles
                .iter()
                .flatten()
                .map(|&index| u32::try_from(index).expect("vertex index exceeds u32"))
                .collect(),
        ),
        ..TriMesh::default()
    }
}

/// Project one bounded root for measurement. Compact referenced vertices in native index order
/// and preserve triangle order and winding. Empty roots have no positions. An absent root,
/// invalid index, unbounded selection or unavailable projection panics. The raw surface omits
/// provenance and certainty.
pub fn raw_from_hypermesh_batch(batch: &BooleanMeshBatch, output: usize) -> RawMesh {
    let result = &batch.results[output];
    assert!(!result.exterior_inside, "unbounded Boolean output {output}");
    let mut indices: BTreeMap<_, _> = result.triangles.iter().flatten().map(|&i| (i, 0)).collect();
    let positions = indices
        .iter_mut()
        .enumerate()
        .map(|(local, (&global, index))| {
            *index = local;
            let vertex = &batch.vertices[global as usize];
            [
                approximate(&vertex.x),
                approximate(&vertex.y),
                approximate(&vertex.z),
            ]
        })
        .collect();
    RawMesh {
        positions,
        triangles: result
            .triangles
            .iter()
            .map(|row| row.map(|i| indices[&i]))
            .collect(),
    }
}

/// Copy xyz from each exported property row and group Manifold's triangle indices in threes.
/// Assumes a valid position-bearing export with indices representable on the host.
fn raw_from_manifold(manifold: &ManifoldRs) -> RawMesh {
    let mesh = manifold.get_mesh_gl64(-1);
    let stride = mesh.num_prop as usize;
    RawMesh {
        positions: mesh
            .vert_properties
            .chunks_exact(stride)
            .map(|properties| [properties[0], properties[1], properties[2]])
            .collect(),
        triangles: mesh
            .tri_verts
            .as_chunks::<3>()
            .0
            .iter()
            .map(|triangle| {
                [
                    triangle[0] as usize,
                    triangle[1] as usize,
                    triangle[2] as usize,
                ]
            })
            .collect(),
    }
}

/// Triangulate the six outward-oriented faces of the axis-aligned box between ordered corners.
pub fn box_mesh(min: [f64; 3], max: [f64; 3]) -> RawMesh {
    RawMesh {
        positions: vec![
            [min[0], min[1], min[2]],
            [max[0], min[1], min[2]],
            [max[0], max[1], min[2]],
            [min[0], max[1], min[2]],
            [min[0], min[1], max[2]],
            [max[0], min[1], max[2]],
            [max[0], max[1], max[2]],
            [min[0], max[1], max[2]],
        ],
        triangles: vec![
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
        ],
    }
}

/// Flip each box quad's diagonal while retaining its corner positions and outward winding.
fn box_mesh_with_alternate_diagonals(min: [f64; 3], max: [f64; 3]) -> RawMesh {
    let mut mesh = box_mesh(min, max);
    for pair in mesh.triangles.as_chunks_mut::<2>().0 {
        let [a, b, c] = pair[0];
        let [same_a, same_c, d] = pair[1];
        assert_eq!([same_a, same_c], [a, c]);
        pair[0] = [a, b, d];
        pair[1] = [b, c, d];
    }
    mesh
}

/// Place a right tetrahedron at the supplied corner, extending a positive size along each axis.
fn tetrahedron(origin: [f64; 3], size: f64) -> RawMesh {
    let [x, y, z] = origin;
    RawMesh {
        positions: vec![
            [x, y, z],
            [x + size, y, z],
            [x, y + size, z],
            [x, y, z + size],
        ],
        triangles: vec![[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]],
    }
}

/// Triangulate the boundary of the L1 ball with the given center and positive radius.
fn octahedron(center: [f64; 3], radius: f64) -> RawMesh {
    let [x, y, z] = center;
    RawMesh {
        positions: vec![
            [x + radius, y, z],
            [x - radius, y, z],
            [x, y + radius, z],
            [x, y - radius, z],
            [x, y, z + radius],
            [x, y, z - radius],
        ],
        triangles: vec![
            [0, 2, 4],
            [2, 1, 4],
            [1, 3, 4],
            [3, 0, 4],
            [2, 0, 5],
            [1, 2, 5],
            [3, 1, 5],
            [0, 3, 5],
        ],
    }
}

/// Append a disconnected indexed surface by translating its vertex indices by the original
/// position count. Checked index addition panics on overflow.
fn append_raw_mesh(target: &mut RawMesh, source: RawMesh) {
    let vertex_offset = target.positions.len();
    target.positions.extend(source.positions);
    target
        .triangles
        .extend(source.triangles.into_iter().map(|triangle| {
            triangle.map(|vertex| {
                vertex
                    .checked_add(vertex_offset)
                    .expect("competitive fixture vertex index fits usize")
            })
        }));
}

/// Find the smallest positive integer side whose cube accommodates the requested cells, treating
/// a cubing overflow as sufficient capacity.
fn cubic_grid_side(item_count: usize) -> usize {
    let mut side = 1_usize;
    while side
        .checked_pow(3)
        .is_some_and(|capacity| capacity < item_count)
    {
        side = side
            .checked_add(1)
            .expect("competitive fixture grid side fits usize");
    }
    side
}

/// Decode a zero-based grid index in x-fastest order for a positive side length.
fn grid_cell(item: usize, side: usize) -> [usize; 3] {
    [item % side, (item / side) % side, item / side / side]
}

/// Map a cell to an eight-unit lattice spacing. Scaled indices must fit u32 before exact
/// binary64 conversion.
fn grid_origin(cell: [usize; 3]) -> [f64; 3] {
    cell.map(|coordinate| {
        f64::from(
            u32::try_from(
                coordinate
                    .checked_mul(8)
                    .expect("grid coordinate fits usize"),
            )
            .expect("competitive fixture grid coordinate fits u32"),
        )
    })
}

/// Builds two operands containing the same number of widely separated
/// tetrahedral shells. Each corresponding pair has the geometry of the
/// permanent overlapping-tetrahedra case, while different grid cells are
/// provably disjoint. The family therefore scales disconnected components and
/// sparse broad-phase work without changing local intersection topology or
/// coordinate representation class.
pub fn sparse_multishell_tetrahedra_case(shell_count: usize) -> Case {
    assert!(shell_count > 0);
    let side = cubic_grid_side(shell_count);

    let mut left = RawMesh {
        positions: Vec::with_capacity(shell_count.saturating_mul(4)),
        triangles: Vec::with_capacity(shell_count.saturating_mul(4)),
    };
    let mut right = RawMesh {
        positions: Vec::with_capacity(shell_count.saturating_mul(4)),
        triangles: Vec::with_capacity(shell_count.saturating_mul(4)),
    };
    let mut max_cell = [0_usize; 3];
    for shell in 0..shell_count {
        let cell = grid_cell(shell, side);
        for axis in 0..3 {
            max_cell[axis] = max_cell[axis].max(cell[axis]);
        }
        let origin = grid_origin(cell);
        append_raw_mesh(&mut left, tetrahedron(origin, 4.0));
        append_raw_mesh(
            &mut right,
            tetrahedron(origin.map(|coordinate| coordinate + 1.0), 4.0),
        );
    }

    let shell_count_f64 =
        f64::from(u32::try_from(shell_count).expect("competitive fixture shell count fits u32"));
    let max_origin = max_cell.map(|coordinate| {
        f64::from(
            u32::try_from(
                coordinate
                    .checked_mul(8)
                    .expect("competitive fixture bound fits usize"),
            )
            .expect("competitive fixture bound fits u32"),
        )
    });
    Case {
        name: match shell_count {
            8 => "sparse_multishell_tetrahedra_8",
            64 => "sparse_multishell_tetrahedra_64",
            512 => "sparse_multishell_tetrahedra_512",
            _ => "sparse_multishell_tetrahedra",
        },
        left,
        right,
        expected_volumes: [
            shell_count_f64 * 127.0 / 6.0,
            shell_count_f64 / 6.0,
            shell_count_f64 * 63.0 / 6.0,
        ],
        expected_bounds: [
            Some(Bounds {
                min: [0.0; 3],
                max: max_origin.map(|coordinate| coordinate + 5.0),
            }),
            Some(Bounds {
                min: [1.0; 3],
                max: max_origin.map(|coordinate| coordinate + 2.0),
            }),
            Some(Bounds {
                min: [0.0; 3],
                max: max_origin.map(|coordinate| coordinate + 4.0),
            }),
        ],
    }
}

/// Builds one self-intersecting PWN operand from separated clusters of two
/// crossing tetrahedral shells. A disjoint tetrahedron is retained as the
/// second operand so all bounded binary Boolean results remain meaningful.
pub fn transverse_self_pwn_cluster_case(cluster_count: usize) -> Case {
    assert!(cluster_count > 0);
    let fixture_name = match cluster_count {
        8 => "transverse_self_pwn_clusters_8",
        64 => "transverse_self_pwn_clusters_64",
        512 => "transverse_self_pwn_clusters_512",
        _ => "transverse_self_pwn_clusters",
    };
    let side = cubic_grid_side(cluster_count);
    let mut left = RawMesh {
        positions: Vec::with_capacity(cluster_count.saturating_mul(8)),
        triangles: Vec::with_capacity(cluster_count.saturating_mul(8)),
    };
    let mut max_cell = [0_usize; 3];
    for cluster in 0..cluster_count {
        let cell = grid_cell(cluster, side);
        for axis in 0..3 {
            max_cell[axis] = max_cell[axis].max(cell[axis]);
        }
        let origin = grid_origin(cell);
        append_raw_mesh(&mut left, tetrahedron(origin, 4.0));
        append_raw_mesh(
            &mut left,
            tetrahedron(origin.map(|coordinate| coordinate + 1.0), 4.0),
        );
    }

    let max_origin = grid_origin(max_cell);
    let right_origin = [max_origin[0] + 16.0, 0.0, 0.0];
    let cluster_count_f64 =
        f64::from(u32::try_from(cluster_count).expect("cluster count fits u32"));
    Case {
        name: fixture_name,
        left,
        right: tetrahedron(right_origin, 4.0),
        expected_volumes: [
            (cluster_count_f64 * 127.0 + 64.0) / 6.0,
            0.0,
            cluster_count_f64 * 127.0 / 6.0,
        ],
        expected_bounds: [
            Some(Bounds {
                min: [0.0; 3],
                max: [
                    right_origin[0] + 4.0,
                    (max_origin[1] + 5.0).max(4.0),
                    (max_origin[2] + 5.0).max(4.0),
                ],
            }),
            None,
            Some(Bounds {
                min: [0.0; 3],
                max: max_origin.map(|coordinate| coordinate + 5.0),
            }),
        ],
    }
}

/// Intersects one enclosing slab with a PWN made from perpendicular box
/// strips. Every strip is a complete closed shell. On the slab's top face,
/// the two strip directions induce a finite grid of proper arrangement-line
/// crossings; increasing `line_count` scales that crossing schedule without
/// changing the scalar representation or local intersection topology.
pub fn dense_crossing_grid_case(line_count: usize) -> Case {
    assert!(line_count > 0);
    let line_count_u32 = u32::try_from(line_count).expect("crossing-grid size fits u32");
    let extent_u32 = line_count_u32
        .checked_mul(2)
        .and_then(|value| value.checked_add(1))
        .expect("crossing-grid extent fits u32");
    let extent = f64::from(extent_u32);
    let left = box_mesh([0.0, 0.0, -2.0], [extent, extent, 0.0]);
    let mut right = RawMesh {
        positions: Vec::with_capacity(line_count.saturating_mul(16)),
        triangles: Vec::with_capacity(line_count.saturating_mul(24)),
    };
    for line in 0..line_count_u32 {
        let coordinate = f64::from(line * 2 + 1);
        append_raw_mesh(
            &mut right,
            box_mesh(
                [coordinate, -1.0, -1.0],
                [coordinate + 1.0, extent + 1.0, 1.0],
            ),
        );
        append_raw_mesh(
            &mut right,
            box_mesh(
                [-1.0, coordinate, -1.0],
                [extent + 1.0, coordinate + 1.0, 1.0],
            ),
        );
    }

    let lines = f64::from(line_count_u32);
    let left_volume = 2.0 * extent * extent;
    let right_volume = 4.0 * lines * (extent + 2.0) - 2.0 * lines * lines;
    let intersection_volume = 2.0 * lines * extent - lines * lines;
    Case {
        name: match line_count {
            5 => "dense_crossing_grid_5",
            17 => "dense_crossing_grid_17",
            65 => "dense_crossing_grid_65",
            _ => "dense_crossing_grid",
        },
        left,
        right,
        expected_volumes: [
            left_volume + right_volume - intersection_volume,
            intersection_volume,
            left_volume - intersection_volume,
        ],
        expected_bounds: [
            Some(Bounds {
                min: [-1.0, -1.0, -2.0],
                max: [extent + 1.0, extent + 1.0, 1.0],
            }),
            Some(Bounds {
                min: [0.0, 0.0, -1.0],
                max: [extent, extent, 0.0],
            }),
            Some(Bounds {
                min: [0.0, 0.0, -2.0],
                max: [extent, extent, 0.0],
            }),
        ],
    }
}

/// Translates the ordinary overlapping-box case by one shared, genuinely
/// non-rational expression of controlled construction depth. Geometry and
/// topology stay fixed while the family exercises retained symbolic facts and,
/// when an exact sign remains unresolved, the configured terminal policy.
pub fn deep_symbolic_translated_box_case(depth: usize) -> (ExactMeshPair, [Real; 3]) {
    assert!(depth > 0);
    let mut translation = Real::from(2_i32)
        .sqrt()
        .expect("sqrt(2) is a valid symbolic translation");
    for _ in 1..depth {
        translation = translation.sin();
    }
    let offsets = [
        translation.clone(),
        -translation.clone(),
        &translation * Real::from(2_i32),
    ];
    let base = box_case(
        "overlapping_boxes",
        [
            ([0.0, 0.0, 0.0], [4.0, 4.0, 4.0]),
            ([2.0, 1.0, 1.0], [6.0, 3.0, 5.0]),
        ],
    );
    let translate = |mesh: &RawMesh| {
        let mesh = to_hypermesh(mesh);
        TriangleMesh::new(
            mesh.positions
                .iter()
                .map(|point| {
                    Point3::new(
                        &point.x + &offsets[0],
                        &point.y + &offsets[1],
                        &point.z + &offsets[2],
                    )
                })
                .collect(),
            mesh.triangles.to_vec(),
        )
    };
    (
        ExactMeshPair {
            name: match depth {
                1 => "deep_symbolic_translated_boxes_1",
                8 => "deep_symbolic_translated_boxes_8",
                32 => "deep_symbolic_translated_boxes_32",
                128 => "deep_symbolic_translated_boxes_128",
                _ => "deep_symbolic_translated_boxes",
            },
            left: translate(&base.left),
            right: translate(&base.right),
        },
        offsets,
    )
}

/// Split each face on a positive barycentric edge grid into divisions squared triangles. Weld
/// coincident diagnostic keys across faces, keeping the first position at each rounded key.
fn subdivide(mesh: &RawMesh, divisions: usize) -> RawMesh {
    assert!(divisions > 0);
    let mut positions = Vec::<[f64; 3]>::new();
    let mut position_indices = BTreeMap::<[i64; 3], usize>::new();
    let mut triangles = Vec::with_capacity(mesh.triangles.len() * divisions * divisions);

    let mut index = |point: [f64; 3]| {
        let key = point.map(quantize);
        *position_indices.entry(key).or_insert_with(|| {
            let index = positions.len();
            positions.push(point);
            index
        })
    };

    for triangle in &mesh.triangles {
        let [a, b, c] = triangle.map(|vertex| mesh.positions[vertex]);
        let mut rows = Vec::with_capacity(divisions + 1);
        for i in 0..=divisions {
            let mut row = Vec::with_capacity(divisions - i + 1);
            for j in 0..=divisions - i {
                let u = i as f64 / divisions as f64;
                let v = j as f64 / divisions as f64;
                row.push(index([
                    a[0] + u * (b[0] - a[0]) + v * (c[0] - a[0]),
                    a[1] + u * (b[1] - a[1]) + v * (c[1] - a[1]),
                    a[2] + u * (b[2] - a[2]) + v * (c[2] - a[2]),
                ]));
            }
            rows.push(row);
        }
        for i in 0..divisions {
            for j in 0..divisions - i {
                triangles.push([rows[i][j], rows[i + 1][j], rows[i][j + 1]]);
                if i + j + 1 < divisions {
                    triangles.push([rows[i + 1][j], rows[i + 1][j + 1], rows[i][j + 1]]);
                }
            }
        }
    }

    RawMesh {
        positions,
        triangles,
    }
}

/// Quarter each face using one binary64 midpoint per unordered pair of source vertex indices.
/// Existing vertices retain their indices.
fn subdivide_raw_midpoints(mesh: &RawMesh) -> RawMesh {
    let mut positions = mesh.positions.to_vec();
    let mut edge_midpoints = BTreeMap::<[usize; 2], usize>::new();
    let mut triangles = Vec::with_capacity(mesh.triangles.len() * 4);

    for &[a, b, c] in &mesh.triangles {
        let mut midpoint = |left: usize, right: usize| {
            let mut edge = [left, right];
            edge.sort_unstable();
            *edge_midpoints.entry(edge).or_insert_with(|| {
                let left = positions[left];
                let right = positions[right];
                let index = positions.len();
                positions.push(std::array::from_fn(|axis| (left[axis] + right[axis]) * 0.5));
                index
            })
        };
        let ab = midpoint(a, b);
        let bc = midpoint(b, c);
        let ac = midpoint(a, c);
        triangles.extend([[a, ab, ac], [ab, bc, ac], [ac, bc, c], [ab, b, bc]]);
    }

    RawMesh {
        positions,
        triangles,
    }
}

/// Read the first three binary64 coordinates of vertex rows and fan-triangulate faces in file
/// order. Face references use positive one-based position indices with optional slash fields.
/// Other record types are ignored. Malformed rows and unresolved indices panic. Coordinate
/// finiteness is checked at later import.
pub fn parse_triangle_obj(source: &str) -> RawMesh {
    let mut positions = Vec::new();
    let mut triangles = Vec::new();

    for (line_index, line) in source.lines().enumerate() {
        let mut fields = line.split_whitespace();
        match fields.next() {
            Some("v") => {
                let mut coordinate = || {
                    fields
                        .next()
                        .unwrap_or_else(|| {
                            panic!("OBJ vertex on line {} is incomplete", line_index + 1)
                        })
                        .parse::<f64>()
                        .unwrap_or_else(|error| {
                            panic!("invalid OBJ coordinate on line {}: {error}", line_index + 1)
                        })
                };
                positions.push([coordinate(), coordinate(), coordinate()]);
            }
            Some("f") => {
                let face = fields
                    .map(|field| {
                        let index = field
                            .split('/')
                            .next()
                            .expect("split always returns the index field")
                            .parse::<usize>()
                            .unwrap_or_else(|error| {
                                panic!("invalid OBJ index on line {}: {error}", line_index + 1)
                            });
                        assert!(index > 0, "OBJ indices must be one-based");
                        index - 1
                    })
                    .collect::<Vec<_>>();
                assert!(
                    face.len() >= 3,
                    "OBJ face on line {} is incomplete",
                    line_index + 1
                );
                for index in 1..face.len() - 1 {
                    triangles.push([face[0], face[index], face[index + 1]]);
                }
            }
            _ => {}
        }
    }

    assert!(
        triangles
            .iter()
            .flatten()
            .all(|&index| index < positions.len()),
        "OBJ face index is out of range"
    );
    RawMesh {
        positions,
        triangles,
    }
}

/// Index the fixture oracle in union, intersection and left-difference order.
fn operation_index(operation: Operation) -> usize {
    match operation {
        Operation::Union => 0,
        Operation::Intersection => 1,
        Operation::Difference => 2,
    }
}

/// Import the exact binary value of a finite fixture coordinate, panicking otherwise.
fn real(value: f64) -> Real {
    Real::try_from(value).expect("fixture coordinate is finite")
}

/// Request a finite lossy coordinate for comparative measurements, panicking if projection
/// overflows.
fn approximate(value: &Real) -> f64 {
    value
        .to_f64_lossy()
        .expect("competitive fixture result has a finite approximation")
}

/// Round finite hull coordinates of magnitude at most 512 to multiples of two to the negative
/// fortieth power for the midpoint stress corpus.
fn snap_yeahright_coordinate(value: f64) -> f64 {
    // The largest stress subdivision has eight segments per source edge.
    // Keeping source coordinates on a 2^-40 grid leaves three exact midpoint
    // bits below binary64's 53-bit significand throughout this corpus.
    /// Grid units per coordinate unit before rounding a hull vertex.
    const SCALE: f64 = (1_u64 << 40) as f64;
    assert!(
        value.is_finite() && value.abs() <= 512.0,
        "YeahRight hull coordinate exceeds the exact subdivision grid"
    );
    (value * SCALE).round() / SCALE
}

/// Round projected coordinates on the diagnostic billionth-unit grid. The integer cast saturates
/// out-of-range values and maps NaN to zero.
fn quantize(value: f64) -> i64 {
    (value * KEY_SCALE).round() as i64
}

/// Compute a projected triangle edge by componentwise subtraction.
fn subtract(left: [f64; 3], right: [f64; 3]) -> [f64; 3] {
    [left[0] - right[0], left[1] - right[1], left[2] - right[2]]
}

/// Compute the oriented binary64 cross product used in projected area and volume measurements.
fn cross(left: [f64; 3], right: [f64; 3]) -> [f64; 3] {
    [
        left[1] * right[2] - left[2] * right[1],
        left[2] * right[0] - left[0] * right[2],
        left[0] * right[1] - left[1] * right[0],
    ]
}

/// Accumulate three component products for a squared length or oriented determinant.
fn dot(left: [f64; 3], right: [f64; 3]) -> f64 {
    left[0] * right[0] + left[1] * right[1] + left[2] * right[2]
}

/// Reduce each position axis independently to its extrema. The summary calls this for nonempty
/// face data with addressable corners.
fn bounds(positions: &[[f64; 3]]) -> Bounds {
    let mut min = [f64::INFINITY; 3];
    let mut max = [f64::NEG_INFINITY; 3];
    for position in positions {
        for axis in 0..3 {
            min[axis] = min[axis].min(position[axis]);
            max[axis] = max[axis].max(position[axis]);
        }
    }
    Bounds { min, max }
}

/// Count face components by breadth-first traversal of shared quantized edges. All incident
/// faces become neighbors, including on non-manifold edges.
fn component_count<'a>(
    face_count: usize,
    edge_faces: impl Iterator<Item = &'a Vec<usize>>,
) -> usize {
    if face_count == 0 {
        return 0;
    }
    let mut adjacent = vec![Vec::new(); face_count];
    for faces in edge_faces {
        for &left in faces {
            for &right in faces {
                if left != right {
                    adjacent[left].push(right);
                }
            }
        }
    }
    let mut unseen = (0..face_count).collect::<BTreeSet<_>>();
    let mut components = 0;
    while let Some(seed) = unseen.pop_first() {
        components += 1;
        let mut queue = VecDeque::from([seed]);
        while let Some(face) = queue.pop_front() {
            for &neighbor in &adjacent[face] {
                if unseen.remove(&neighbor) {
                    queue.push_back(neighbor);
                }
            }
        }
    }
    components
}
