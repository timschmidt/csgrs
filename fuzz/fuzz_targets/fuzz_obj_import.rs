//! Decode arbitrary bytes as lossy UTF-8 and parse the resulting OBJ text.
//! A parser rejection ends the case. Check successful triangle indices
//! and structural coordinate finiteness without requiring a closed solid.

#![no_main]

use libfuzzer_sys::fuzz_target;
use std::io::Cursor;

fuzz_target!(|bytes: &[u8]| {
    let text = String::from_utf8_lossy(bytes);
    if let Ok(mesh) = csgrs::io::obj::from_obj(Cursor::new(text.as_bytes())) {
        csgrs_fuzz::assert_mesh_rows(&mesh);
    }
});
