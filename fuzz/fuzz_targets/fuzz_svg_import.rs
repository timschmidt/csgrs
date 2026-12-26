//! Import SVG after lossy UTF-8 decoding and try strict
//! triangulation of the resulting region. Either stage may decline.
//! Inspect the local receipt, triangle geometry and zero Z coordinates
//! on success. This does not check import metadata or curve fidelity.
#![cfg_attr(doc, doc = include_str!("../driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(bytes: &[u8]) -> ()`")]
#![no_main]

use libfuzzer_sys::fuzz_target;

fuzz_target!(|bytes: &[u8]| {
    let text = String::from_utf8_lossy(bytes);
    if let Ok((region, _, _)) = csgrs::io::svg::import_svg(&text) {
        let Ok(mesh) = csgrs::curve::try_triangulate(&region, csgrs::GeometryContext::STRICT)
        else {
            return;
        };
        csgrs_fuzz::check_triangulation(mesh, csgrs::GeometryContext::STRICT);
    }
});
