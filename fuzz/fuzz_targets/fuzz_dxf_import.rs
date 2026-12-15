//! Parse the original byte stream as DXF, including empty input.
//! A parser rejection ends the case. Check successful triangle indices
//! and structural coordinate finiteness without requiring a closed solid.

#![no_main]

use libfuzzer_sys::fuzz_target;

fuzz_target!(|bytes: &[u8]| {
    if let Ok(mesh) = csgrs::io::dxf::from_dxf(bytes) {
        csgrs_fuzz::assert_mesh_rows(&mesh);
    }
});
