//! Decode arbitrary bytes as lossy UTF-8 and parse the resulting OBJ text.
//! Rejections end the case. Check strict receipts, missing source history,
//! index bounds and structural coordinate finiteness on success.
//! Empty input can succeed. This check allows open and degenerate faces.
#![cfg_attr(doc, doc = include_str!("../driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(bytes: &[u8]) -> ()`")]
#![no_main]

use libfuzzer_sys::fuzz_target;
use std::io::Cursor;

fuzz_target!(|bytes: &[u8]| {
    let text = String::from_utf8_lossy(bytes);
    let session = csgrs::Csg::strict();
    if let Ok(outcome) =
        csgrs::io::obj::from_obj_with_context(Cursor::new(text.as_bytes()), session.context())
    {
        let mesh = csgrs_fuzz::checked_mesh(outcome, &session);
        assert!(mesh.construction_evidence().source_history_missing());
        csgrs_fuzz::assert_mesh_rows(&mesh);
    }
});
