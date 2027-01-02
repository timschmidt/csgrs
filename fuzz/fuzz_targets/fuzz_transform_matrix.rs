//! Read sixteen cyclic words from nonempty input in row-major order,
//! bounded by ±1,000,000. Apply the homogeneous matrix to a unit cube.
//! Strict transformation can reject singular maps or triangles meeting
//! the plane at infinity. Completed meshes must retain valid indices,
//! finite coordinates and the original face count. Check local certainty
//! separately from the input cube's construction qualifications.
#![cfg_attr(doc, doc = include_str!("../driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(bytes: &[u8]) -> ()`")]
#![no_main]

use hyperlattice::{Matrix4, Real};
use libfuzzer_sys::fuzz_target;

fuzz_target!(|bytes: &[u8]| {
    if bytes.is_empty() {
        return;
    }
    let mut idx = 0;
    let values =
        std::array::from_fn(|_| csgrs_fuzz::input::decode_real(bytes, &mut idx, 1.0e6));
    let matrix = Matrix4::from_row_major(values);
    let mesh = csgrs::solid::cube(Real::one()).expect("valid primitive fixture");
    let session = csgrs::Csg::strict();
    let Ok(outcome) = csgrs::solid::transform_with_context(&mesh, &matrix, session.context())
    else {
        return;
    };

    let transformed = csgrs_fuzz::checked_mesh(outcome, &session);
    assert_eq!(
        transformed.construction_evidence(),
        mesh.construction_evidence()
    );
    assert_eq!(transformed.triangles.len(), mesh.triangles.len());
    csgrs_fuzz::assert_mesh_rows(&transformed);
});
