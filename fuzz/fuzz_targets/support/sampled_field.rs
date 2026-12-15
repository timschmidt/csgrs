//! Shared scalar decoding and mesh row checks for sampled fields and primitive mesh handoffs.

use hyperlattice::Real;
use hypermesh::TriangleMesh;

/// Promote a finite binary64 fixture value to its exact binary rational.
pub(super) fn real(value: f64) -> Real {
    Real::try_from(value).expect("fuzz decoder clamps to finite values")
}

/// Consume eight cyclic bytes from a nonempty input as a signed little-endian
/// integer. Convert through binary64, divide by 10¹² and clamp to [-100, 100]
/// before promotion. The decoder deliberately samples finite binary values.
pub(super) fn decode_real(bytes: &[u8], idx: &mut usize) -> Real {
    let mut raw = [0u8; 8];
    for slot in &mut raw {
        *slot = bytes[*idx % bytes.len()];
        *idx += 1;
    }
    let value = i64::from_le_bytes(raw) as f64 / 1.0e12;
    real(value.clamp(-100.0, 100.0))
}

/// Check index addressability and the native finite-coordinate contract.
/// Real's finiteness query is structural and does not force scalar evaluation.
pub(super) fn assert_mesh_rows(mesh: &TriangleMesh) {
    for triangle in mesh.triangles.iter() {
        assert!(
            triangle
                .indices()
                .into_iter()
                .all(|i| i < mesh.positions.len())
        );
    }
    for position in mesh.positions.iter() {
        assert!(position.x.is_finite());
        assert!(position.y.is_finite());
        assert!(position.z.is_finite());
    }
}
