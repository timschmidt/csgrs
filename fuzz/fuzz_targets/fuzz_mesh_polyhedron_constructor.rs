//! Exercise strict polygon-face admission with up to 15 points and 15 faces.
//! Each face has zero to seven indices, including deliberately out-of-range
//! candidates. On success even unreferenced position rows retain their input
//! values. Open and empty surfaces are valid inputs.

#![no_main]

use hyperlattice::Real;
use libfuzzer_sys::fuzz_target;

/// Lift a finite binary64 fixture to its exact binary value.
fn real(value: f64) -> Real {
    Real::try_from(value).expect("fuzz decoder clamps to finite values")
}

/// Wrap within the nonempty input to read a little-endian signed word. Round
/// through binary64, scale and clamp to ±1000 before exact model admission.
fn decode_real(bytes: &[u8], idx: &mut usize) -> Real {
    let mut raw = [0u8; 8];
    for slot in &mut raw {
        *slot = bytes[*idx % bytes.len()];
        *idx += 1;
    }
    let value = i64::from_le_bytes(raw) as f64 / 1.0e12;
    real(value.clamp(-1.0e3, 1.0e3))
}

fuzz_target!(|bytes: &[u8]| {
    if bytes.len() < 4 {
        return;
    }
    let mut idx = 0usize;
    let point_count = (bytes[idx % bytes.len()] as usize % 16).min(bytes.len());
    idx += 1;
    let mut points = Vec::with_capacity(point_count);
    for _ in 0..point_count {
        points.push([
            decode_real(bytes, &mut idx),
            decode_real(bytes, &mut idx),
            decode_real(bytes, &mut idx),
        ]);
    }

    let mut owned_faces: Vec<Vec<usize>> = Vec::new();
    let face_count = bytes[idx % bytes.len()] as usize % 16;
    idx += 1;
    for _ in 0..face_count {
        let len = bytes[idx % bytes.len()] as usize % 8;
        idx += 1;
        let mut face = Vec::with_capacity(len);
        for _ in 0..len {
            face.push(bytes[idx % bytes.len()] as usize % (point_count + 4));
            idx += 1;
        }
        owned_faces.push(face);
    }
    let faces = owned_faces.iter().map(Vec::as_slice).collect::<Vec<_>>();

    if let Ok(mesh) = csgrs::solid::polyhedron(&points, &faces) {
        assert_eq!(mesh.positions.len(), points.len());
        for (position, source) in mesh.positions.iter().zip(&points) {
            assert_eq!([&position.x, &position.y, &position.z], source.each_ref());
            assert!(position.x.is_finite());
            assert!(position.y.is_finite());
            assert!(position.z.is_finite());
        }
        for triangle in mesh.triangles.iter() {
            assert!(
                triangle
                    .indices()
                    .into_iter()
                    .all(|index| index < points.len())
            );
        }
    }
});
