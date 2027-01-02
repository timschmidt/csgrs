//! Exercise strict polygon-face admission with up to 15 points and 15 faces.
//! Each face has zero to seven indices, including deliberately out-of-range
//! candidates. On success even unreferenced position rows retain their input
//! values. Coordinates use cyclic signed words scaled through binary64
//! and clamped to ±1,000. Open and empty surfaces are valid inputs.
//! Require a certified local receipt for every admitted set of faces.
#![cfg_attr(doc, doc = include_str!("../driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(bytes: &[u8]) -> ()`")]
#![no_main]

use csgrs_fuzz::input::decode_real;
use libfuzzer_sys::fuzz_target;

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
            decode_real(bytes, &mut idx, 1000.0),
            decode_real(bytes, &mut idx, 1000.0),
            decode_real(bytes, &mut idx, 1000.0),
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

    let session = csgrs::Csg::strict();
    if let Ok(outcome) =
        csgrs::solid::polyhedron_with_context(&points, &faces, session.context())
    {
        let mesh = csgrs_fuzz::checked_mesh(outcome, &session);
        assert_eq!(mesh.positions.len(), points.len());
        for (position, source) in mesh.positions.iter().zip(&points) {
            assert_eq!([&position.x, &position.y, &position.z], source.each_ref());
        }
        csgrs_fuzz::assert_mesh_rows(&mesh);
    }
});
