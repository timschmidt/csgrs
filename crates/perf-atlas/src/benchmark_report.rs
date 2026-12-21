//! Publish generated benchmark snapshots and update sections of hand-edited reports.

mod criterion;
/// Explicit Cargo benchmark target with required features and source-based classification.
///
#[doc(inline)]
pub use criterion::BenchSuite;
/// Destination and inventory counts returned after successful catalog publication.
///
#[doc(inline)]
pub use criterion::ReportSummary;
/// Authored row selecting one stored estimate by group and benchmark name.
///
#[doc(inline)]
pub use criterion::binary::BenchDoc;
/// Ordered rows and descriptive text for one group in a per-binary report.
///
#[doc(inline)]
pub use criterion::binary::BenchGroupDoc;
/// Publish a binary’s marked section using its authored rows and available estimates.
///
#[doc(inline)]
pub use criterion::binary::write_binary_report;
/// Read and classify explicitly declared benchmark targets in name order.
///
#[doc(inline)]
pub use criterion::read_bench_suites;
/// Render stored Criterion results and update the crate’s marked catalog section.
///
#[doc(inline)]
pub use criterion::write_report;

use std::fs::{File, OpenOptions, Permissions};
use std::io::{self, Read, Write};
use std::ops::Range;
use std::path::{Path, PathBuf};

/// Standalone line opening the generated report.
pub const BEGIN: &str = "<!-- BEGIN COMPLETE BENCHMARK REPORT -->";
/// Standalone line closing the generated report.
pub const END: &str = "<!-- END COMPLETE BENCHMARK REPORT -->";

/// Skip timing and automatic reports unless a user argument is exactly `--bench`.
/// An exact `--test`, `--list` or `--help` anywhere among those arguments takes
/// precedence. Other arguments, including non-Unicode values, have no effect.
/// Callers check their own environment switches separately.
pub fn metadata_only_invocation() -> bool {
    metadata_only_args(std::env::args_os())
}

/// Classify the native argument sequence after skipping the executable name.
fn metadata_only_args(argv: impl Iterator<Item = std::ffi::OsString>) -> bool {
    let mut bench = false;
    for arg in argv.skip(1) {
        if arg == "--test" || arg == "--list" || arg == "--help" {
            return true;
        }
        bench |= arg == "--bench";
    }
    !bench
}

/// Independently replaceable parts of the same benchmark catalog.
#[derive(Clone, Copy)]
pub(crate) enum Section<'a> {
    /// Criterion inventory appended after existing authored content.
    Catalog,
    /// Retained-case score prepended before existing authored content.
    Promoted,
    /// Catalogue of explicitly described rows for one benchmark executable.
    Binary {
        /// Standalone opening comment naming this executable.
        begin: &'a str,
        /// Matching closing comment.
        end: &'a str,
    },
}

impl Section<'_> {
    /// Locate the unique pair of marker lines. The byte range ends before the
    /// closing line's terminator so the caller retains the surrounding line endings.
    pub(crate) fn range(self, text: &str) -> io::Result<Option<Range<usize>>> {
        let (begin, end) = match self {
            Self::Binary { begin, end } => (begin, end),
            Self::Catalog => (BEGIN, END),
            Self::Promoted => (
                crate::retained_fuzz::SCORE_SECTION_BEGIN,
                crate::retained_fuzz::SCORE_SECTION_END,
            ),
        };
        let mut start = None;
        let mut range = None;
        let mut offset = 0;
        for line in text.split_inclusive('\n') {
            let content = line.trim_end_matches(['\r', '\n']);
            match content {
                line if line == begin && start.is_none() && range.is_none() => start = Some(offset),
                line if line == end && start.is_some() => {
                    range = start.take().map(|i| i..offset + end.len())
                }
                line if line == begin || line == end => {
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
    /// Insert at the usual position if the document has no marker pair. Both marker
    /// lines must enclose the whole replacement exactly once and in order. Invalid or
    /// ambiguous markers in either input return an invalid-data error.
    fn replace(self, current: &str, section: &str) -> io::Result<String> {
        let body = section.trim_end_matches(['\r', '\n']);
        if self.range(body)? != Some(0..body.len()) {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "expected a complete generated benchmark section",
            ));
        }
        if let Some(range) = self.range(current)? {
            let mut updated = current.to_owned();
            updated.replace_range(range, body);
            return Ok(updated);
        }
        if matches!(self, Self::Promoted) {
            return Ok(format!("{section}\n{current}"));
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
    /// publish whole snapshots. WASI updates existing promoted scores and per-binary sections in place:
    /// Preview 1 cannot copy the existing permissions to a replacement. Editing
    /// other sections concurrently requires coordination.
    pub(crate) fn write(self, path: &Path, crate_title: &str, section: &str) -> io::Result<()> {
        let (destination, file) = open_destination(path, true)?;
        let (current, permissions) = if let Some(mut file) = file {
            let mut current = String::new();
            file.read_to_string(&mut current)?;
            (current, Some(file.metadata()?.permissions()))
        } else {
            (
                format!(
                    "# {crate_title} Benchmarks\n\nThis file is updated automatically by the benchmark binaries.\n"
                ),
                None,
            )
        };
        let updated = self.replace(&current, section)?;
        if updated == current {
            return Ok(());
        }
        #[cfg(target_os = "wasi")]
        if matches!(self, Self::Promoted | Self::Binary { .. }) && permissions.is_some() {
            // Preserve the existing inode and its host mode. WASI cannot chmod
            // a staged file, and its permission view cannot verify matching modes.
            return std::fs::write(destination, updated);
        }
        publish(&destination, permissions, &updated)
    }
}

/// Replace the Criterion catalog between its unique standalone markers, preserving
/// surrounding Markdown. Append to an unmarked document. Malformed markers in
/// either input produce an invalid-data error.
pub fn replace_section(current: &str, section: &str) -> io::Result<String> {
    Section::Catalog.replace(current, section)
}

/// Publish a Criterion catalog section through a same-directory temporary file.
/// Keep surrounding Markdown, existing permissions and symlink targets. Competing
/// edits to other sections require coordination. Read and write failures propagate,
/// including an unsupported permission copy on replacement under WASI Preview 1.
pub fn write_section(path: &Path, crate_title: &str, section: &str) -> io::Result<()> {
    Section::Catalog.write(path, crate_title, section)
}

/// Publish Markdown between the standalone BEGIN and END comments for a benchmark
/// binary. The trusted binary name identifies the section. An unmarked document
/// gains a section at the end. An incomplete or duplicate marker pair is an error.
/// Existing content outside the pair and the destination's permissions survive a
/// refresh. Callers updating separate sections must serialize their writes.
pub fn write_binary_section(
    path: &Path,
    crate_title: &str,
    bench_binary: &str,
    body: &str,
) -> io::Result<()> {
    let begin = format!("<!-- BEGIN {bench_binary} -->");
    let end = format!("<!-- END {bench_binary} -->");
    let separator = if body.ends_with('\n') { "" } else { "\n" };
    let section = format!("{begin}\n{body}{separator}{end}\n");
    Section::Binary {
        begin: &begin,
        end: &end,
    }
    .write(path, crate_title, &section)
}

/// Replace a wholly generated report, or create it if absent. Follow existing
/// symlinks and preserve target permissions. I/O errors leave the previous
/// contents in place. Concurrent writers to an existing file publish whole
/// snapshots, while competing creators can receive an already-exists error.
pub fn write_snapshot(path: &Path, contents: &str) -> io::Result<()> {
    let (destination, file) = open_destination(path, false)?;
    let permissions = file
        .map(|file| file.metadata().map(|m| m.permissions()))
        .transpose()?;
    publish(&destination, permissions, contents)
}

/// Resolve an existing regular file and verify write access without truncation.
/// Only section updates also need read access. A dangling symlink is an error.
fn open_destination(path: &Path, read: bool) -> io::Result<(PathBuf, Option<File>)> {
    match path.canonicalize() {
        Ok(destination) => {
            if !destination.metadata()?.is_file() {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidInput,
                    "expected a regular report file",
                ));
            }
            let file = OpenOptions::new()
                .read(read)
                .write(true)
                .open(&destination)?;
            Ok((destination, Some(file)))
        }
        Err(error) if error.kind() == io::ErrorKind::NotFound && !path.is_symlink() => {
            Ok((path.to_owned(), None))
        }
        Err(error) => Err(error),
    }
}

/// Stage complete contents beside the destination. Preserve mode on replacement
/// and use no-clobber publication when the caller observed an absent destination.
fn publish(destination: &Path, permissions: Option<Permissions>, contents: &str) -> io::Result<()> {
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
    temporary.write_all(contents.as_bytes())?;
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

    /// Only exact user flags select timing. A metadata flag wins in either order.
    #[test]
    fn metadata_flags_exclude_the_executable_name() {
        for (argv, metadata) in [
            (&[][..], true),
            (&["--bench"], true),
            (&["--help", "--bench"], false),
            (&["tool", "--bench=1", "prefix--bench"], true),
            (&["tool", "--benchmark", "--bench", "--helpful"], false),
        ] {
            assert_eq!(
                metadata_only_args(argv.iter().map(std::ffi::OsString::from)),
                metadata,
                "{argv:?}"
            );
        }
        for flag in ["--test", "--list", "--help"] {
            for args in [["tool", "--bench", flag], ["tool", flag, "--bench"]] {
                assert!(metadata_only_args(
                    args.into_iter().map(std::ffi::OsString::from)
                ));
            }
        }
    }

    /// Invalid UTF-8 in either the executable or a filter cannot select or veto timing.
    #[cfg(unix)]
    #[test]
    fn native_arguments_need_no_unicode_conversion() {
        use std::ffi::OsString;
        use std::os::unix::ffi::OsStringExt;
        let opaque = OsString::from_vec(b"--bench\xff".to_vec());
        assert!(metadata_only_args(
            [opaque.clone(), opaque.clone()].into_iter()
        ));
        assert!(!metadata_only_args(
            [opaque.clone(), "--bench".into(), opaque].into_iter()
        ));
    }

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
