//! Parse the original byte stream as DXF, including empty input.
//! Rejections end the case. Check strict receipts, missing source history,
//! index bounds and structural coordinate finiteness on success.
//! Even empty DXF imports must record the coordinate projection.
#![cfg_attr(doc, doc = include_str!("../driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(bytes: &[u8]) -> ()`")]
#![no_main]

use libfuzzer_sys::fuzz_target;

fuzz_target!(|bytes: &[u8]| {
    let session = csgrs::Csg::strict();
    if let Ok(outcome) = csgrs::io::dxf::from_dxf_with_context(bytes, session.context()) {
        let mesh = csgrs_fuzz::checked_mesh(outcome, &session);
        assert!(mesh.construction_evidence().source_history_missing());
        assert!(mesh.construction_evidence().coordinates_projected());
        csgrs_fuzz::assert_mesh_rows(&mesh);
    }
});
