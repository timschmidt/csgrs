//! Verify workbook evidence independently of the cached table projection.

use super::{spreadsheet_parser_diagnostics, write_zip_entries, xlsx_metadata_diagnostics};
use crate::checks::TextArtifactParserKind::{Bom, Centroid, Netlist};
use crate::report::{Diagnostic, Severity};

/// Inspect a minimal collection of package parts. Preserve the caller's
/// display source instead of publishing a ZIP member as a filename.
fn metadata(entries: &[(&str, &[u8])]) -> Vec<Diagnostic> {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("parts.XLSX");
    write_zip_entries(&path, entries);
    let rows = xlsx_metadata_diagnostics(&path, Bom, "release");
    for row in &rows {
        assert_eq!(row.source, "release");
        assert_eq!(row.severity, Severity::Warning);
        assert_eq!(row.line, None);
        assert!(row.code.starts_with("artifact-table::bom::spreadsheet-"));
    }
    rows
}

/// Select a unique diagnostic by suffix, retaining the role in the check.
fn message<'a>(rows: &'a [Diagnostic], suffix: &str) -> &'a str {
    let mut found = rows
        .iter()
        .filter(|row| row.code == format!("artifact-table::bom::spreadsheet-{suffix}"));
    let row = found
        .next()
        .unwrap_or_else(|| panic!("{suffix} missing in {rows:?}"));
    assert!(found.next().is_none(), "{rows:?}");
    &row.message
}

/// An incomplete worksheet must not contribute provisional hyperlinks.
#[test]
fn workbook_evidence_unclosed_sheet() {
    let rows = metadata(&[(
        "xl/worksheets/sheet1.xml",
        b"<worksheet>\n<hyperlinks><hyperlink/></hyperlinks>",
    )]);
    assert_eq!(rows.len(), 1, "{rows:?}");
    let error = message(&rows, "xlsx-metadata-unreadable");
    assert!(
        error.contains("xl/worksheets/sheet1.xml") && error.contains("line 2"),
        "{error}"
    );
}

/// Keep complete sheet counts, explicitly qualifying the incomplete scan.
#[test]
fn workbook_evidence_partial_sheet_totals() {
    let rows = metadata(&[
        (
            "xl/worksheets/sheet2.xml",
            b"<worksheet><autoFilter/></bad>",
        ),
        (
            "xl/worksheets/sheet1.xml",
            b"<worksheet><autoFilter/></worksheet>",
        ),
    ]);
    assert_eq!(rows.len(), 2, "{rows:?}");
    assert!(message(&rows, "xlsx-metadata-unreadable").contains("sheet2.xml"));
    let count = message(&rows, "autofilters");
    assert!(
        count.contains("1 worksheet autofilter") && count.contains("partial"),
        "{count}"
    );
}

/// A read error is separate from an XML parse error, including in a
/// worksheet whose filename does not use the sheetN convention.
#[test]
fn workbook_evidence_bad_sheet_bytes() {
    let rows = metadata(&[("xl/worksheets/release.xml", b"\xFF\xFE")]);
    let error = message(&rows, "xlsx-metadata-unreadable");
    assert!(
        error.contains("release.xml") && error.contains("read"),
        "{error}"
    );
}

/// Inspect any immediate worksheet XML part, including strict namespaces.
#[test]
fn workbook_evidence_sheet_names() {
    let rows = metadata(&[(
        "xl/worksheets/release.xml",
        br#"<s:worksheet xmlns:s="http://purl.oclc.org/ooxml/spreadsheetml/main"><s:autoFilter/></s:worksheet>"#,
    )]);
    assert!(message(&rows, "autofilters").contains("1 worksheet autofilter"));
}

/// Foreign namesakes cannot become workbook features. Keep supported
/// Microsoft extensions and the main worksheet namespace independent.
#[test]
fn workbook_evidence_namespaces() {
    let rows = metadata(&[(
        "xl/worksheets/sheet1.xml",
        br#"<worksheet xmlns="http://schemas.openxmlformats.org/spreadsheetml/2006/main" xmlns:x="http://schemas.microsoft.com/office/spreadsheetml/2009/9/main" xmlns:f="urn:example"><autoFilter/><f:autoFilter/><f:hyperlink/><x:dataValidations><x:dataValidation/></x:dataValidations><f:dataValidation/></worksheet>"#,
    )]);
    assert_eq!(rows.len(), 2, "{rows:?}");
    assert!(message(&rows, "autofilters").contains("1 worksheet autofilter"));
    assert!(message(&rows, "data-validations").contains("1 data validation"));
}

/// Multiple roots, duplicate attributes and the wrong document type
/// are distinct from a well-formed sheet with no supported features.
#[test]
fn workbook_evidence_sheet_structure() {
    for xml in [
        "",
        "<worksheet/><worksheet/>",
        "<worksheet><autoFilter x='1' x='2'/></worksheet>",
        "<styleSheet><autoFilter/></styleSheet>",
        "<worksheet xmlns='urn:foreign'/>",
    ] {
        let rows = metadata(&[("xl/worksheets/sheet1.xml", xml.as_bytes())]);
        assert_eq!(rows.len(), 1, "{xml} {rows:?}");
        assert!(message(&rows, "xlsx-metadata-unreadable").contains("sheet1.xml"));
    }
}

/// A single base style and a single cell format are separate defaults.
#[test]
fn workbook_evidence_default_styles() {
    let rows = metadata(&[(
        "xl/styles.xml",
        b"<styleSheet><cellStyleXfs><xf/></cellStyleXfs><cellXfs><xf/></cellXfs></styleSheet>",
    )]);
    assert!(rows.is_empty(), "{rows:?}");
}

/// A number format nested in a differential style is not a second
/// custom number format definition. Foreign formats do not count.
#[test]
fn workbook_evidence_style_groups() {
    let rows = metadata(&[(
        "xl/styles.xml",
        b"<styleSheet xmlns:f='urn:note'><numFmts><numFmt/></numFmts><dxfs><dxf><numFmt/></dxf></dxfs><f:numFmt/></styleSheet>",
    )]);
    assert!(message(&rows, "custom-number-formats").contains("1 custom number format"));
    message(&rows, "cell-styles");
}

/// Retain healthy worksheet evidence when the style part is incomplete.
#[test]
fn workbook_evidence_style_errors() {
    let rows = metadata(&[
        ("xl/styles.xml", b"<styleSheet><numFmts><numFmt/></numFmts>"),
        (
            "xl/worksheets/sheet1.xml",
            b"<worksheet><autoFilter/></worksheet>",
        ),
    ]);
    assert_eq!(rows.len(), 2, "{rows:?}");
    assert!(message(&rows, "xlsx-metadata-unreadable").contains("xl/styles.xml"));
    message(&rows, "autofilters");
}

/// Directory entries and unrelated metadata cannot supply drawings,
/// comments, embedded media, charts or pivot table definitions.
#[test]
fn workbook_evidence_non_parts() {
    let rows = metadata(&[
        ("xl/media/", b""),
        ("xl/threadedComments/", b""),
        ("xl/threadedComments/log.txt", b""),
        ("xl/commentsBackup.xml", b""),
        ("xl/charts/style1.xml", b""),
        ("xl/charts/colors1.xml", b""),
        ("xl/drawings/_rels/drawing1.xml", b""),
        ("xl/pivotTables/_rels/pivotTable1.xml", b""),
    ]);
    assert!(rows.is_empty(), "{rows:?}");
}

/// Keep conventional flat and nested comments alongside threaded ones.
#[test]
fn workbook_evidence_part_counts() {
    let rows = metadata(&[
        ("xl/media/", b""),
        ("xl/media/image1.png", b""),
        ("xl/comments1.xml", b""),
        ("xl/comments/comment1.xml", b""),
        ("xl/threadedComments/threadedComment1.xml", b""),
        ("xl/drawings/drawing1.xml", b""),
        ("xl/charts/chart1.xml", b""),
        ("xl/charts/style1.xml", b""),
        ("xl/pivotTables/pivotTable1.xml", b""),
    ]);
    for (key, n) in [
        ("embedded-media", 1),
        ("comments", 3),
        ("drawing-objects", 1),
        ("charts", 1),
        ("pivot-tables", 1),
    ] {
        assert!(
            message(&rows, key).contains(&format!("contains {n} ")),
            "{rows:?}"
        );
    }
}

/// A link named like a packaged image cannot establish embedded bytes.
#[test]
fn workbook_evidence_link() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("test.xlsm");
    let mut zip = zip::ZipWriter::new(std::fs::File::create(&path).unwrap());
    zip.add_symlink(
        "xl/media/image1.png",
        "missing",
        zip::write::SimpleFileOptions::default(),
    )
    .unwrap();
    zip.finish().unwrap();
    let rows = xlsx_metadata_diagnostics(&path, Bom, "release");
    assert!(
        rows.iter().all(|r| !r.code.ends_with("embedded-media")),
        "{rows:?}"
    );
}

/// Preserve the original relationship and tab name while omitting or
/// replacing only the second worksheet part.
fn damaged_workbook(second: Option<&[u8]>) -> Vec<Diagnostic> {
    use std::io::Write as _;
    let dir = tempfile::tempdir().unwrap();
    let original = dir.path().join("full.xlsx");
    let path = dir.path().join("incomplete.xlsx");
    super::tests::write_two_sheet_xlsx(&original, &[&["Reference"], &["R1"]], &[&["Reference"]]);
    let mut book = zip::ZipArchive::new(std::fs::File::open(original).unwrap()).unwrap();
    let mut writer = zip::ZipWriter::new(std::fs::File::create(&path).unwrap());
    for i in 0..book.len() {
        let entry = book.by_index(i).unwrap();
        if entry.name() != "xl/worksheets/sheet2.xml" {
            writer.raw_copy_file(entry).unwrap();
        }
    }
    if let Some(bytes) = second {
        writer
            .start_file(
                "xl/worksheets/sheet2.xml",
                zip::write::SimpleFileOptions::default(),
            )
            .unwrap();
        writer.write_all(bytes).unwrap();
    }
    writer.finish().unwrap();
    spreadsheet_parser_diagnostics(&path, Bom)
}

/// A sheet listed in the workbook but missing from the ZIP cannot be
/// classified as empty or silently omitted by a bulk range iterator.
#[test]
fn workbook_evidence_missing_tab() {
    let rows = damaged_workbook(None);
    assert!(message(&rows, "merged-regions-unreadable").contains("Bottom"));
    assert!(message(&rows, "worksheet-unreadable").contains("Bottom"));
    assert!(message(&rows, "formulas-unreadable").contains("Bottom"));
    assert!(
        rows.iter().all(|r| !r.code.ends_with("empty-sheets")),
        "{rows:?}"
    );
}

/// All table roles retain their own warning codes and display labels.
#[test]
fn workbook_evidence_roles() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("invalid.xlsx");
    std::fs::write(&path, b"not an archive").unwrap();
    for (kind, code, label) in [
        (Bom, "bom", "BOM"),
        (Centroid, "centroid", "centroid"),
        (Netlist, "netlist", "netlist"),
    ] {
        let rows = spreadsheet_parser_diagnostics(&path, kind);
        assert!(
            rows.iter().any(|row| row.code
                == format!("artifact-table::{code}::spreadsheet-unreadable")
                && row.message.starts_with(label)
                && row.source == path.display().to_string()),
            "{rows:?}"
        );
    }
}

/// Preserve the limits of the ZIP inspector independently of the
/// workbook reader, including mixed-case macro-enabled extensions.
#[test]
fn workbook_evidence_formats() {
    let dir = tempfile::tempdir().unwrap();
    for ext in ["xlsm", "XLAM", "xlsb", "ods", "xls"] {
        let path = dir.path().join(format!("test.{ext}"));
        write_zip_entries(
            &path,
            &[(
                "xl/worksheets/sheet1.xml",
                b"<worksheet><autoFilter/></worksheet>",
            )],
        );
        let rows = xlsx_metadata_diagnostics(&path, Bom, "release");
        if matches!(ext, "xlsm" | "XLAM") {
            message(&rows, "autofilters");
        } else {
            assert!(rows.is_empty());
        }
    }
}

/// The cached reader can stop at the end of sheetData. An empty range
/// is not proof that the rest of that worksheet was empty or complete.
#[test]
fn workbook_evidence_empty_range_before_truncation() {
    let rows = damaged_workbook(Some(
        b"<worksheet><sheetData/><hyperlinks><hyperlink/></hyperlinks>",
    ));
    let empty = message(&rows, "empty-sheets");
    assert!(
        empty.contains("1 worksheet range(s) with no cached values"),
        "{empty}"
    );
    assert!(message(&rows, "xlsx-metadata-unreadable").contains("sheet2.xml"));
    assert!(
        rows.iter().all(|r| !r.code.ends_with("hyperlinks")),
        "{rows:?}"
    );
}
