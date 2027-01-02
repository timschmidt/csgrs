//! Exercises SVG path-data and document parsing on inputs up to 16 KiB.
//! Invalid UTF-8 is replaced for the text parsers. A successful document
//! import also attempts export with at most 4,096 segments per projected
//! stroke or profile ring and 64 KiB of decoded data per extension. These
//! limits do not bound aggregate work or guarantee a lossless round trip.
//! A separate pair of documents places the original bytes, hex-encoded,
//! in version 3 and 4 native path attributes on the same straight stroke.
//! Parser and exporter errors are accepted by the harness.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(bytes: &[u8]) -> ()`")]
#![no_main]

use hypercurve::{SvgOptions, import_svg_document, parse_svg_path_data};
use libfuzzer_sys::fuzz_target;
use std::fmt::Write;

fuzz_target!(|bytes: &[u8]| {
    if bytes.len() > 16 * 1024 {
        return;
    }
    let input = String::from_utf8_lossy(bytes);
    let _ = parse_svg_path_data(&input);
    if let Ok(geometry) = import_svg_document(&input) {
        let _ = geometry.to_svg_with_options(SvgOptions {
            curve_tolerance: 0.1,
            max_curve_segments: 4096,
            max_extension_bytes: 64 * 1024,
            ..SvgOptions::default()
        });
    }

    let mut extension = String::with_capacity(bytes.len() * 2);
    for byte in bytes {
        write!(&mut extension, "{byte:02x}").unwrap();
    }
    for version in [3, 4] {
        let document = format!(
            r#"<svg xmlns="http://www.w3.org/2000/svg"><path fill="none" stroke="black" data-hypercurve-path="{version}:{extension}" d="M0 0 L1 1"/></svg>"#
        );
        let _ = import_svg_document(&document);
    }
});
