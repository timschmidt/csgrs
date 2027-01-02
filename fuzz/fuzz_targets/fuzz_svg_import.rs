//! Decode lossy UTF-8 and import SVG under strict predicates. Check only
//! the filled channel. Import and nonempty triangulation can fail. Empty
//! regions must yield empty buffers. Check the triangulation receipt,
//! triangle geometry and zero Z coordinates independently of SVG fidelity.
#![cfg_attr(doc, doc = include_str!("../driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(bytes: &[u8]) -> ()`")]
#![no_main]

use libfuzzer_sys::fuzz_target;

fuzz_target!(|bytes: &[u8]| {
    let text = String::from_utf8_lossy(bytes);
    if let Ok((region, _, _)) = csgrs::io::svg::import_svg(&text) {
        csgrs_fuzz::profile::check_triangulation(&region, &csgrs::Csg::strict());
    }
});
