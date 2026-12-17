//! Header-only witnesses for both review-image and drawing diagnostics.

use super::{
    PackageInputs, drawing_sidecar_parser_diagnostics, explicit_package_inputs,
    manufacturing_handoff_diagnostics,
};
use crate::io::{IoAdapter, IoRole};
use crate::report::Severity;

/// Send the same temporary file through both dispatchers. Check the complete
/// sequence, source and severity so a missing or extra summary cannot pass.
fn check(extension: &str, bytes: Option<&[u8]>, outcome: &str, fragments: &[&str]) {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join(format!("review.{extension}"));
    if let Some(bytes) = bytes {
        std::fs::write(&path, bytes).unwrap();
    }
    let files =
        |role| explicit_package_inputs(std::slice::from_ref(&path), IoAdapter::DirectFile, role);
    let preview = manufacturing_handoff_diagnostics(&files(IoRole::ManufacturingHandoff));
    let drawing = drawing_sidecar_parser_diagnostics(&PackageInputs {
        rout_drawing_files: files(IoRole::RoutDrawingFile),
        ..PackageInputs::default()
    });
    for (prefix, rows) in [
        ("manufacturing-handoff::review-image", preview),
        ("drawing::raster", drawing),
    ] {
        let mut expected = Vec::new();
        if bytes.is_some() && prefix.starts_with("manufacturing") {
            expected.push(format!("{prefix}-present"));
        }
        if outcome == "format-mismatch" {
            expected.push(format!("{prefix}-format-mismatch"));
        }
        let terminal = if outcome == "format-mismatch" {
            "summary"
        } else {
            outcome
        };
        expected.push(format!("{prefix}-{terminal}"));
        assert_eq!(
            rows.iter().map(|row| &row.code).collect::<Vec<_>>(),
            expected.iter().collect::<Vec<_>>(),
            "{extension} {bytes:?} {rows:?}"
        );
        for row in &rows {
            assert_eq!(row.source, path.display().to_string());
            assert_eq!(row.severity, Severity::Warning);
            assert_eq!(row.line, None);
            if prefix.starts_with("drawing") {
                assert!(row.message.contains("rout/panel drawing"), "{row:?}");
            }
        }
        for fragment in fragments {
            assert!(
                rows.last().unwrap().message.contains(fragment),
                "missing {fragment} in {rows:?}"
            );
        }
    }
}

/// A complete IHDR body for a 320 by 240 truecolor preview, without a CRC.
const PNG: &[u8] = b"\x89PNG\r\n\x1a\n\0\0\0\rIHDR\0\0\x01\x40\0\0\0\xf0\x08\x02\0\0\0";

/// A single grayscale component in a progressive JPEG frame.
const FRAME: &[u8] = b"\xff\xc2\0\x0b\x08\0\xf0\x01\x40\x01\x01\x11\0";

/// Require the fields that define the dimensions, without requiring pixels.
fn complete(extension: &str, bytes: &[u8]) {
    check(
        extension,
        Some(bytes),
        "summary",
        &["width=320, height=240, pixels=76800, aspect=1.333333"],
    );
    for end in 0..bytes.len() {
        check(extension, Some(&bytes[..end]), "unknown-dimensions", &[]);
    }
}

/// Missing files and truncated or impossible IHDR declarations have different warnings.
#[test]
fn raster_evidence_png_header() {
    check("png", None, "unreadable", &[]);
    for (index, value) in [(11, 12), (16, 128), (23, 0)] {
        let mut bad = PNG.to_vec();
        bad[index] = value;
        check("png", Some(&bad), "unknown-dimensions", &[]);
    }
    complete("png", PNG);
}

/// The suffix selects the reader, while the signature identifies the evidence.
#[test]
fn raster_evidence_conflicting_suffix() {
    check("JpG", Some(PNG), "format-mismatch", &["PNG", "width=320"]);
}

/// Do not search a second image or scan payload for a frame. Skip APP payloads
/// by length and allow marker fill bytes before the real frame.
#[test]
fn raster_evidence_jpeg_boundaries() {
    for prefix in [
        &b"\xff\xd8\xff\xd9"[..],
        b"\xff\xd8\xff\xda\0\x08\x01\x01\0\0\x3f\0",
        b"\xff\xd8\xff\xd8",
    ] {
        check(
            "jpeg",
            Some(&[prefix, FRAME].concat()),
            "unknown-dimensions",
            &[],
        );
    }
    complete(
        "jpg",
        &[&b"\xff\xd8\xff\xe1\0\x04\xff\xd9\xff"[..], FRAME].concat(),
    );
}

/// A JPEG frame needs a complete component table and a known height.
#[test]
fn raster_evidence_jpeg_frame() {
    for (index, value) in [(3, 7), (6, 0), (9, 2)] {
        let mut bad = FRAME.to_vec();
        bad[index] = value;
        check(
            "jpg",
            Some(&[&b"\xff\xd8"[..], &bad].concat()),
            "unknown-dimensions",
            &[],
        );
    }
}

/// Build a classic little-endian directory with two inline LONG values.
fn tiff(width: u32, height: u32) -> Vec<u8> {
    [
        &b"II*\0\x08\0\0\0\x02\0\0\x01\x04\0\x01\0\0\0"[..],
        &width.to_le_bytes(),
        b"\x01\x01\x04\0\x01\0\0\0",
        &height.to_le_bytes(),
    ]
    .concat()
}

/// Keep the first directory unambiguous, including entries after the dimensions.
#[test]
fn raster_evidence_tiff_directory() {
    let mut duplicate = tiff(320, 240);
    duplicate[8] = 3;
    duplicate.extend_from_slice(b"\0\x01\x04\0\x01\0\0\0\x01\0\0\0");
    check("tif", Some(&duplicate), "unknown-dimensions", &[]);
    check(
        "tif",
        Some(b"II*\0\xff\xff\xff\xff"),
        "unknown-dimensions",
        &[],
    );
    complete("tiff", &tiff(320, 240));
    complete("tif",b"MM\0*\0\0\0\x0a\0\0\0\x02\x01\0\0\x03\0\0\0\x01\x01\x40\0\0\x01\x01\0\x03\0\0\0\x01\0\xf0\0\0");
}

/// The exact ratio survives rounding, including halfway cases and a tiny aspect.
#[test]
fn raster_evidence_ratio() {
    check(
        "tif",
        Some(&tiff(5, 2_000_000)),
        "summary",
        &["aspect=0.000002", "ratio=5/2000000"],
    );
    check(
        "tif",
        Some(&tiff(1, 4_000_000)),
        "summary",
        &["aspect=1/4000000"],
    );
    check(
        "tif",
        Some(&tiff(u32::MAX, u32::MAX)),
        "summary",
        &["pixels=18446744065119617025", "aspect=1.000000"],
    );
}

/// Core bitmaps store two unsigned words. Only the info header's height
/// can encode a top-down bitmap by its sign.
#[test]
fn raster_evidence_bitmap_layout() {
    let mut bmp =
        b"BM\0\0\0\0\0\0\0\0\x36\0\0\0\x28\0\0\0\x40\x01\0\0\x10\xff\xff\xff\x01\0\x18\0".to_vec();
    bmp.resize(54, 0);
    complete(
        "bmp",
        b"BM\0\0\0\0\0\0\0\0\x1a\0\0\0\x0c\0\0\0\x40\x01\xf0\0\x01\0\x18\0",
    );
    complete("bmp", &bmp);
    for (index, value) in [(21, 255), (26, 2), (14, 13)] {
        let mut bad = bmp.clone();
        bad[index] = value;
        check("bmp", Some(&bad), "unknown-dimensions", &[]);
    }
}

/// Simple lossy and lossless WebP encode frame dimensions differently.
#[test]
fn raster_evidence_webp_frames() {
    complete(
        "webp",
        b"RIFF\x16\0\0\0WEBPVP8 \x0a\0\0\0\x10\0\0\x9d\x01\x2a\x40\x01\xf0\0",
    );
    complete(
        "webp",
        b"RIFF\x12\0\0\0WEBPVP8L\x05\0\0\0\x2f\x3f\xc1\x3b\0",
    );
}

/// A canvas must fit both declared containers and the WebP area limit.
#[test]
fn raster_evidence_webp_canvas() {
    let webp = b"RIFF\x16\0\0\0WEBPVP8X\x0a\0\0\0\0\0\0\0\x3f\x01\0\xef\0\0";
    for (index, value) in [(4, 20), (16, 9), (26, 255)] {
        let mut bad = *webp;
        bad[index] = value;
        if index == 26 {
            bad[29] = 255;
        }
        check("webp", Some(&bad), "unknown-dimensions", &[]);
    }
    complete("webp", webp);
}

/// OS/2's second bitmap header carries unsigned 32-bit extents even
/// where a Windows bitmap would encode a negative height.
#[test]
fn raster_evidence_os2_bitmap() {
    let mut bmp =
        b"BM\0\0\0\0\0\0\0\0\x4e\0\0\0\x40\0\0\0\x01\0\0\0\x01\0\0\x80\x01\0\x18\0".to_vec();
    bmp.resize(78, 0);
    check(
        "bmp",
        Some(&bmp),
        "summary",
        &["width=1, height=2147483649, pixels=2147483649"],
    );
    check("bmp", Some(&bmp[..77]), "unknown-dimensions", &[]);
    bmp[14] = 16;
    check(
        "bmp",
        Some(&bmp[..30]),
        "summary",
        &["width=1, height=2147483649"],
    );
}
