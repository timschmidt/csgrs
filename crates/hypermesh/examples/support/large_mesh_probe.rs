//! Fixture selection, exact input preparation and cache ownership for the two heap probes.

use crate::competitive_support::{
    THIN_DYADIC_DIVISIONS, THIN_DYADIC_SHIFTS, WIDE_RATIONAL_DIVISIONS, WIDE_RATIONAL_SHIFTS,
    box_mesh, clipped_voxel_torus_case, dense_coplanar_box_case, dense_crossing_grid_case,
    large_boolean_case, parse_triangle_obj, sparse_multishell_tetrahedra_case,
    thin_dyadic_overlapping_box_case, to_hypermesh, transverse_self_pwn_cluster_case,
    wide_rational_overlapping_box_case, yeahright_boolean_case,
    yeahright_boolean_case_with_subdivisions, yeahright_full_rotated_case,
};
use crate::mesh_common;
use hypermesh::{BooleanOp, MeshContext, TriangleMesh, TriangleMeshRef, polygon_soup};

/// Usage text for a missing or unknown fixture selector.
pub(crate) const FIXTURE_HELP: &str = "expected <boxes-3072|boxes-3072-general|dense-coplanar-16|dense-coplanar-32|dense-crossing-65|sparse-shells-512|self-pwn-clusters-512|wide-rational-64|wide-rational-512|wide-rational-2048|thin-dyadic-64|thin-dyadic-512|thin-dyadic-2048|voxel-torus-33|voxel-torus-65|yeahright|yeahright-4|yeahright-8|yeahright-full-rotated> <policy>";

/// Choose how the measured Boolean receives its borrowed triangle views.
#[derive(Clone, Copy)]
pub(crate) enum InputPath {
    /// Borrow the original owners so the kernel may reuse compatible geometric facts.
    Native {
        /// Build and discard a soup before measurement to populate validation caches.
        prime_pwn: bool,
    },
    /// Borrow only the coordinate and index slices, without their native caches.
    Raw,
}

/// The two owned operands and the operation and borrowing mode selected for this run.
pub(crate) struct PreparedLargeFixture {
    /// Label printed with the measured output.
    pub(crate) name: &'static str,
    /// Owned left and right operands, in Boolean input order.
    pub(crate) meshes: [TriangleMesh; 2],
    /// Whether priming and native fact reuse are available.
    pub(crate) input_path: InputPath,
    /// The regularized operation measured on these operands.
    pub(crate) operation: BooleanOp,
}

/// Resolve the selector to its corpus generator and Boolean. Wide-rational
/// and thin-dyadic fixtures retain their exact coordinates. Raw fixture
/// coordinates enter as the exact values of their finite binary64 inputs.
/// For `yeahright`, `YEAHRIGHT_HULL_OBJ` selects a caller-supplied OBJ.
/// Unknown selectors and unavailable or malformed assets terminate the probe.
pub(crate) fn prepare_large_fixture(selector: &str) -> PreparedLargeFixture {
    let exact_case = selector
        .rsplit_once('-')
        .and_then(|(family, shift)| shift.parse::<u32>().ok().map(|shift| (family, shift)))
        .and_then(|(family, shift)| match family {
            "wide-rational" if WIDE_RATIONAL_SHIFTS.contains(&shift) => Some(
                wide_rational_overlapping_box_case(WIDE_RATIONAL_DIVISIONS, shift),
            ),
            "thin-dyadic" if THIN_DYADIC_SHIFTS.contains(&shift) => Some(
                thin_dyadic_overlapping_box_case(THIN_DYADIC_DIVISIONS, shift),
            ),
            _ => None,
        });
    if let Some(case) = exact_case {
        return PreparedLargeFixture {
            name: case.name,
            meshes: [case.left, case.right],
            input_path: InputPath::Native { prime_pwn: true },
            operation: BooleanOp::Union,
        };
    }
    let (name, left, right, input_path, operation) = match selector {
        "boxes-3072" => {
            let case = large_boolean_case();
            (
                case.name,
                case.left,
                case.right,
                InputPath::Native { prime_pwn: true },
                BooleanOp::Union,
            )
        }
        "boxes-3072-general" => {
            let case = large_boolean_case();
            (
                "subdivided_boxes_3072_each_general_path",
                case.left,
                case.right,
                InputPath::Raw,
                BooleanOp::Union,
            )
        }
        "dense-coplanar-16" => {
            let case = dense_coplanar_box_case(16);
            (
                case.name,
                case.left,
                case.right,
                InputPath::Native { prime_pwn: true },
                BooleanOp::Intersection,
            )
        }
        "dense-coplanar-32" => {
            let case = dense_coplanar_box_case(32);
            (
                case.name,
                case.left,
                case.right,
                InputPath::Native { prime_pwn: true },
                BooleanOp::Intersection,
            )
        }
        "dense-crossing-65" => {
            let case = dense_crossing_grid_case(65);
            (
                case.name,
                case.left,
                case.right,
                InputPath::Native { prime_pwn: true },
                BooleanOp::Intersection,
            )
        }
        "sparse-shells-512" => {
            let case = sparse_multishell_tetrahedra_case(512);
            (
                case.name,
                case.left,
                case.right,
                InputPath::Native { prime_pwn: true },
                BooleanOp::Union,
            )
        }
        "self-pwn-clusters-512" => {
            let case = transverse_self_pwn_cluster_case(512);
            (
                case.name,
                case.left,
                case.right,
                InputPath::Native { prime_pwn: true },
                BooleanOp::Union,
            )
        }
        "voxel-torus-33" => {
            let case = clipped_voxel_torus_case(33);
            (
                case.name,
                case.left,
                case.right,
                InputPath::Native { prime_pwn: true },
                BooleanOp::Intersection,
            )
        }
        "voxel-torus-65" => {
            let case = clipped_voxel_torus_case(65);
            (
                case.name,
                case.left,
                case.right,
                InputPath::Native { prime_pwn: true },
                BooleanOp::Intersection,
            )
        }
        "yeahright" => {
            if let Some(path) = std::env::var_os("YEAHRIGHT_HULL_OBJ") {
                let source = std::fs::read_to_string(&path)
                    .unwrap_or_else(|error| panic!("failed to read {path:?}: {error}"));
                return external_obj_fixture(source);
            }
            let case = yeahright_boolean_case();
            (
                case.name,
                case.left,
                case.right,
                InputPath::Native { prime_pwn: true },
                BooleanOp::Union,
            )
        }
        "yeahright-4" => {
            let case = yeahright_boolean_case_with_subdivisions(4);
            (
                case.name,
                case.left,
                case.right,
                InputPath::Native { prime_pwn: true },
                BooleanOp::Union,
            )
        }
        "yeahright-8" => {
            let case = yeahright_boolean_case_with_subdivisions(8);
            (
                case.name,
                case.left,
                case.right,
                InputPath::Native { prime_pwn: true },
                BooleanOp::Union,
            )
        }
        "yeahright-full-rotated" => {
            let case = yeahright_full_rotated_case();
            (
                case.name,
                case.left,
                case.right,
                InputPath::Native { prime_pwn: false },
                BooleanOp::Intersection,
            )
        }
        _ => panic!("{FIXTURE_HELP}"),
    };
    let exact_left = to_hypermesh(&left);
    let exact_right = to_hypermesh(&right);
    drop((left, right));
    PreparedLargeFixture {
        name,
        meshes: [exact_left, exact_right],
        input_path,
        operation,
    }
}

/// Subdivide the supplied OBJ triangles once at exact edge midpoints and pair
/// them with the fixed clipping box for union. The label identifies the input
/// as external. The caller supplies its provenance and any historical digest.
fn external_obj_fixture(source: String) -> PreparedLargeFixture {
    let hull = parse_triangle_obj(&source);
    drop(source);
    let left = mesh_common::subdivide_triangles(to_hypermesh(&hull), 1);
    drop(hull);
    let right = to_hypermesh(&box_mesh([-20.0, -14.0, -20.0], [0.0, 26.0, 20.0]));
    PreparedLargeFixture {
        name: "external_obj_subdivided_box",
        meshes: [left, right],
        input_path: InputPath::Native { prime_pwn: true },
        operation: BooleanOp::Union,
    }
}

/// If requested, validate the native views and discard the soup, leaving
/// owner-attached facts available for the measured call. The reported certainty
/// comes from decisions consumed by that Boolean, including facts it reuses.
pub(crate) fn prime_input(
    context: &MeshContext,
    meshes: &[TriangleMesh; 2],
    input_path: InputPath,
) {
    if let InputPath::Native { prime_pwn: true } = input_path {
        drop(
            polygon_soup(context, &[meshes[0].as_ref(), meshes[1].as_ref()])
                .expect("large-mesh native PWN facts must validate")
                .into_value(),
        );
    }
}

/// Borrow the same coordinates and triangle order in both modes. Only the
/// native views carry a link to their mesh's retained facts.
pub(crate) fn input_views(
    meshes: &[TriangleMesh; 2],
    input_path: InputPath,
) -> [TriangleMeshRef<'_>; 2] {
    match input_path {
        InputPath::Native { .. } => [meshes[0].as_ref(), meshes[1].as_ref()],
        InputPath::Raw => [
            TriangleMeshRef::new(&meshes[0].positions, &meshes[0].triangles),
            TriangleMeshRef::new(&meshes[1].positions, &meshes[1].triangles),
        ],
    }
}

/// A tetrahedral OBJ remains an external fixture after exact subdivision.
#[cfg(test)]
mod tests {
    use super::*;

    /// Four supplied triangles become sixteen without acquiring the historical
    /// YeahRight fixture name. The second operand remains the twelve-face box.
    #[test]
    fn external_obj_reports_its_own_source() {
        let fixture = external_obj_fixture(
            "v 2 0 0\nv 3 0 0\nv 2 1 0\nv 2 0 1\nf 1 3 2\nf 1 2 4\nf 1 4 3\nf 2 3 4".into(),
        );
        assert_eq!(fixture.name, "external_obj_subdivided_box");
        assert_eq!(fixture.operation, BooleanOp::Union);
        assert!(matches!(
            fixture.input_path,
            InputPath::Native { prime_pwn: true }
        ));
        assert_eq!(fixture.meshes[0].positions.len(), 10);
        assert_eq!(fixture.meshes[0].triangles.len(), 16);
        assert_eq!(fixture.meshes[1].triangles.len(), 12);
    }
}
