//! Publication of the generated Criterion section in a crate's hand-edited Markdown report.

mod criterion;
pub use criterion::{BenchSuite, ReportSummary, read_bench_suites, write_report};

use std::fs::OpenOptions;
use std::io::{self, Read, Write};
use std::ops::Range;
use std::path::Path;

/// Standalone line opening the generated report.
pub const BEGIN: &str = "<!-- BEGIN COMPLETE BENCHMARK REPORT -->";
/// Standalone line closing the generated report.
pub const END: &str = "<!-- END COMPLETE BENCHMARK REPORT -->";

/// Locate the unique pair of marker lines. The byte range ends before the
/// closing line's terminator so the caller retains the surrounding line endings.
fn section_range(text: &str) -> io::Result<Option<Range<usize>>> {
    let mut start = None;
    let mut range = None;
    let mut offset = 0;
    for line in text.split_inclusive('\n') {
        let content = line.trim_end_matches(['\r', '\n']);
        match content {
            BEGIN if start.is_none() && range.is_none() => start = Some(offset),
            END if start.is_some() => range = start.take().map(|i| i..offset + END.len()),
            BEGIN | END => {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    "unexpected benchmark report marker",
                ));
            }
            _ => {}
        }
        offset += line.len();
    }
    if start.is_some() {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "missing closing benchmark report marker",
        ));
    }
    Ok(range)
}

/// Replace one generated section while preserving every byte outside its markers.
/// Append to a document with no section. Both marker lines must appear exactly
/// once in the replacement, in order, enclosing all its content. Invalid or
/// ambiguous markers in either input return an invalid-data error.
pub fn replace_section(current: &str, section: &str) -> io::Result<String> {
    let body = section.trim_end_matches(['\r', '\n']);
    if section_range(body)? != Some(0..body.len()) {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "expected a complete generated benchmark section",
        ));
    }
    if let Some(range) = section_range(current)? {
        let mut updated = current.to_owned();
        updated.replace_range(range, body);
        return Ok(updated);
    }
    let separator =
        if current.is_empty() || current.ends_with("\n\n") || current.ends_with("\r\n\r\n") {
            ""
        } else if current.ends_with('\n') {
            "\n"
        } else {
            "\n\n"
        };
    Ok(format!("{current}{separator}{section}"))
}

/// Publish a complete section to a UTF-8 Markdown file. An absent file starts
/// with a crate heading. Existing symlinks resolve to their targets and existing
/// file permissions are copied. Invalid input and read/write errors propagate.
/// A temporary file in the destination directory keeps the preceding report
/// readable until replacement. Concurrent regenerations of an existing report
/// publish whole snapshots. Editing other sections concurrently requires coordination.
pub fn write_section(path: &Path, crate_title: &str, section: &str) -> io::Result<()> {
    let (destination, current, permissions) = match path.canonicalize() {
        Ok(destination) => {
            let mut file = OpenOptions::new()
                .read(true)
                .write(true)
                .open(&destination)?;
            let mut current = String::new();
            file.read_to_string(&mut current)?;
            (destination, current, Some(file.metadata()?.permissions()))
        }
        Err(error) if error.kind() == io::ErrorKind::NotFound && !path.is_symlink() => (
            path.to_owned(),
            format!(
                "# {crate_title} Benchmarks\n\nThis file is updated automatically by the benchmark binaries.\n"
            ),
            None,
        ),
        Err(error) => return Err(error),
    };
    let updated = replace_section(&current, section)?;
    if updated == current {
        return Ok(());
    }
    let directory = destination
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or(Path::new("."));
    let mut builder = tempfile::Builder::new();
    builder.prefix(".benchmarks-");
    #[cfg(unix)]
    if permissions.is_none() {
        use std::os::unix::fs::PermissionsExt;
        builder.permissions(std::fs::Permissions::from_mode(0o666));
    }
    let mut temporary = builder.tempfile_in(directory)?;
    temporary.write_all(updated.as_bytes())?;
    if let Some(permissions) = permissions {
        temporary.as_file().set_permissions(permissions)?;
        temporary.persist(destination)?;
    } else {
        temporary.persist_noclobber(destination)?;
    }
    Ok(())
}

/// Fixtures for updating reports that also contain authored notes or other generated sections.
#[cfg(test)]
mod tests {
    use super::*;
    use std::fs;

    /// Changing a complete section preserves byte offsets outside its markers, including
    /// meaningful Markdown indentation, trailing spaces, CRLF and a missing final newline.
    #[test]
    fn preserves_surrounding_markdown_and_repeated_updates() {
        let before = format!("An inline `{BEGIN}` example.  \r\n\r\n");
        let after = "\r\n\r\n    code block  \r\nlast line";
        let current = format!("{before}{BEGIN}\r\nold\r\n{END}{after}");
        let section = format!("{BEGIN}\nnew\n{END}\n");
        let updated = replace_section(&current, &section).unwrap();
        assert_eq!(updated, format!("{before}{BEGIN}\nnew\n{END}{after}"));
        assert_eq!(replace_section(&updated, &section).unwrap(), updated);

        let manual = "Manual notes  ";
        assert_eq!(
            replace_section(manual, &section).unwrap(),
            format!("{manual}\n\n{section}")
        );
    }

    /// Each malformed source or replacement must fail before changing the old file.
    #[test]
    fn malformed_markers_and_invalid_utf8_preserve_the_report() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("benchmarks.md");
        let section = format!("{BEGIN}\nnew\n{END}\n");
        for old in [
            format!("heading\n{BEGIN}\nhand-written appendix"),
            format!("{END}\n{BEGIN}"),
            format!("{BEGIN}\n{BEGIN}\n{END}"),
            format!("{BEGIN}\n{END}\n{END}"),
            section.repeat(2),
        ] {
            fs::write(&path, &old).unwrap();
            assert_eq!(
                write_section(&path, "Test", &section).unwrap_err().kind(),
                io::ErrorKind::InvalidData
            );
            assert_eq!(fs::read_to_string(&path).unwrap(), old);
        }
        fs::write(&path, &section).unwrap();
        for malformed in [String::new(), format!("{section}extra"), section.repeat(2)] {
            assert_eq!(
                write_section(&path, "Test", &malformed).unwrap_err().kind(),
                io::ErrorKind::InvalidData
            );
            assert_eq!(fs::read_to_string(&path).unwrap(), section);
        }
        fs::write(&path, [0xff]).unwrap();
        assert_eq!(
            write_section(&path, "Test", &section).unwrap_err().kind(),
            io::ErrorKind::InvalidData
        );
        assert_eq!(fs::read(&path).unwrap(), [0xff]);
        assert_eq!(fs::read_dir(dir.path()).unwrap().count(), 1);
    }

    /// Create a missing report and publish another section through its Unix symlink.
    /// A restricted destination keeps its access mode across replacement.
    #[cfg(unix)]
    #[test]
    fn follows_report_symlinks_and_preserves_permissions() {
        use std::os::unix::fs::{PermissionsExt, symlink};
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("report.md");
        let link = dir.path().join("benchmarks.md");
        let section = format!("{BEGIN}\nfirst\n{END}\n");
        write_section(&path, "Test", &section).unwrap();
        let original = fs::read_to_string(&path).unwrap();
        assert!(original.starts_with("# Test Benchmarks\n"));
        assert!(original.ends_with(&section));
        fs::set_permissions(&path, fs::Permissions::from_mode(0o640)).unwrap();
        symlink(&path, &link).unwrap();
        write_section(&link, "Test", &section.replace("first", "next")).unwrap();
        assert!(link.is_symlink());
        assert_eq!(
            fs::read_to_string(&path).unwrap(),
            original.replace("first", "next")
        );
        assert_eq!(
            fs::metadata(path).unwrap().permissions().mode() & 0o777,
            0o640
        );
    }
}
