//! Interpret mesh instructions until the byte cursor reaches the end or
//! the stack reaches twelve meshes. Operand bytes wrap through nonempty
//! input, including opcode bytes. The cursor itself always advances.
//! The stack limit bounds live entries, not triangle count or total work.

use crate::{
    assert_mesh_rows,
    input::{at_least_tolerance, clamp_real, decode_real},
};
use csgrs::solid::{self, SolidExt};
use hypermesh::TriangleMesh;

/// Start with no operands. Every published mesh must have addressable
/// triangle indices and structurally finite coordinates, even if the next
/// instruction immediately consumes it.
pub fn run(bytes: &[u8]) {
    execute(bytes, &mut Vec::new());
}

/// Opcodes modulo 14 select cube, sphere, translation, rotation, scale,
/// identity, mesh clone, winding reversal, union, ordered difference,
/// intersection, XOR, Laplacian or Taubin smoothing. Dimensions have a
/// positive floor, spheres use 3–18 segments and smoothing uses 0–2 rounds.
/// Missing operands skip the instruction before decoding its arguments.
/// Refused transforms and Booleans consume their inputs and push nothing.
/// Canonical empty successes remain available for subsequent instructions.
fn execute(bytes: &[u8], stack: &mut Vec<TriangleMesh>) {
    let decode = |idx: &mut usize| decode_real(bytes, idx, 1.0e4);
    let mut idx = 0;

    while idx < bytes.len() && stack.len() < 12 {
        let op = bytes[idx] % 14;
        idx += 1;
        match op {
            0 => {
                let size = at_least_tolerance(decode(&mut idx).abs());
                stack.push(solid::cube(size).expect("valid primitive fixture"));
            },
            1 => {
                let radius = at_least_tolerance(decode(&mut idx).abs());
                let segments = (bytes[idx % bytes.len()] as usize % 16) + 3;
                idx += 1;
                stack.push(
                    solid::sphere(radius, segments, segments)
                        .expect("valid primitive fixture"),
                );
            },
            2 => {
                let Some(mesh) = stack.pop() else { continue };
                let dx = decode(&mut idx);
                let dy = decode(&mut idx);
                let dz = decode(&mut idx);
                if let Ok(transformed) = mesh.translated(dx, dy, dz) {
                    stack.push(transformed);
                }
            },
            3 => {
                let Some(mesh) = stack.pop() else { continue };
                let rx = decode(&mut idx);
                let ry = decode(&mut idx);
                let rz = decode(&mut idx);
                if let Ok(transformed) = solid::rotate(&mesh, rx, ry, rz) {
                    stack.push(transformed);
                }
            },
            4 => {
                let Some(mesh) = stack.pop() else { continue };
                let sx = clamp_real(decode(&mut idx), -10.0, 10.0);
                let sy = clamp_real(decode(&mut idx), -10.0, 10.0);
                let sz = clamp_real(decode(&mut idx), -10.0, 10.0);
                if let Ok(transformed) = solid::scale(&mesh, sx, sy, sz) {
                    stack.push(transformed);
                }
            },
            5 => continue,
            6 => {
                let Some(mesh) = stack.pop() else { continue };
                let copy = mesh.clone();
                assert_eq!(copy.construction_evidence(), mesh.construction_evidence());
                stack.push(copy);
            },
            7 => {
                let Some(mesh) = stack.pop() else { continue };
                stack.push(solid::inverse(&mesh));
            },
            8..=11 => {
                if stack.len() < 2 {
                    continue;
                }
                let b = stack.pop().expect("right operand");
                let a = stack.pop().expect("left operand");
                let result = match op {
                    8 => a.try_union(&b),
                    9 => a.try_difference(&b),
                    10 => a.try_intersection(&b),
                    _ => a.try_xor(&b),
                };
                if let Ok(mesh) = result {
                    stack.push(mesh);
                }
            },
            12 => {
                let Some(mesh) = stack.pop() else { continue };
                let lambda = clamp_real(decode(&mut idx), -1.0, 1.0);
                let iterations = bytes[idx % bytes.len()] as usize % 3;
                idx += 1;
                stack.push(
                    mesh.laplacian_smooth(&lambda, iterations)
                        .expect("generated mesh indices remain valid during smoothing"),
                );
            },
            _ => {
                let Some(mesh) = stack.pop() else { continue };
                let lambda = clamp_real(decode(&mut idx), -1.0, 1.0);
                let mu = clamp_real(decode(&mut idx), -1.0, 1.0);
                let iterations = bytes[idx % bytes.len()] as usize % 3;
                idx += 1;
                stack.push(
                    mesh.taubin_smooth(&lambda, &mu, iterations)
                        .expect("generated mesh indices remain valid during smoothing"),
                );
            },
        }
        if let Some(mesh) = stack.last() {
            assert_mesh_rows(mesh);
        }
    }
}

/// Deterministic stack witnesses independent of corpus mutation.
#[cfg(test)]
mod tests {
    use super::*;
    use hyperlattice::{Point3, Real};
    use hypermesh::Triangle;

    /// Cloning keeps one operand and shares both native buffers. Coordinate
    /// projection remains recorded even when all coordinates are integral.
    #[test]
    fn clone_keeps_buffers_and_projection_history() {
        use std::sync::Arc;

        let cube = solid::cube(Real::one()).unwrap();
        let mesh = cube.materialize_finite().unwrap();
        assert!(mesh.construction_evidence().coordinates_projected());
        let mut stack = vec![mesh.clone()];
        execute(&[6], &mut stack);
        let [copy] = stack.as_slice() else {
            panic!("clone must replace exactly one operand");
        };
        assert!(Arc::ptr_eq(&mesh.positions, &copy.positions));
        assert!(Arc::ptr_eq(&mesh.triangles, &copy.triangles));
        assert_eq!(copy.construction_evidence(), mesh.construction_evidence());
    }

    /// Invalid right operands must never substitute the left mesh, even if it
    /// happens to be empty. Both popped operands are consumed on refusal.
    #[test]
    fn rejected_booleans_produce_no_stack_value() {
        let invalid = TriangleMesh::new(vec![Point3::origin()], vec![Triangle::new(0, 1, 2)]);
        for op in 8..=11 {
            for left in [solid::empty(), solid::cube(Real::one()).unwrap()] {
                let mut stack = vec![left, invalid.clone()];
                execute(&[op], &mut stack);
                assert!(stack.is_empty(), "opcode {op} fabricated a result");
            }
        }
    }

    /// Subtracting a cube from itself publishes a canonical empty mesh. A
    /// subsequent union with an earlier cube must consume that empty result
    /// and reproduce the original oriented faces up to renumbering.
    #[test]
    fn successful_empty_is_available_to_the_next_operation() {
        let cube = solid::cube(Real::one()).unwrap();
        let mut stack = vec![cube.clone(), cube.clone(), cube.clone()];
        execute(&[9], &mut stack);
        assert_eq!(stack.len(), 2);
        assert!(stack[1].positions.is_empty() && stack[1].triangles.is_empty());
        execute(&[8], &mut stack);
        assert_eq!(stack.len(), 1);
        assert!(!stack[0].triangles.is_empty());
        crate::downstream_workloads::assert_certified_paired_edges(&stack[0], "stack union");
        assert!(crate::downstream_workloads::same_triangle_rows(
            &cube, &stack[0]
        ));
    }
}
