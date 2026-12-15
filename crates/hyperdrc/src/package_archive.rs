//! Manufacturing package archive extraction.
//!
//! Archives are expanded into a run-scoped temporary workspace and then fed
//! through the same directory discovery path as ordinary Gerber packages.
//! Extraction is selective. Unsafe member paths are skipped and repeated
//! file names can overwrite earlier contents. There is no aggregate limit
//! on member count, expanded bytes or work. Use trusted packages or
//! enforce external resource limits.

use std::fs::{self, File};
use std::io;
use std::path::{Component, Path, PathBuf};

use anyhow::{Context, Result, anyhow};

/// Extracted archive package directories kept alive for the duration of a run.
#[derive(Debug)]
pub struct ExtractedPackages {
    /// Exclusively created directory, absent when the input list is empty.
    root: Option<PathBuf>,
    /// Successfully extracted packages in caller order.
    packages: Vec<ExtractedPackage>,
}

/// One extracted package directory and the source archive it came from.
#[derive(Clone, Debug)]
pub struct ExtractedPackage {
    /// Original archive path.
    pub archive: PathBuf,
    /// Temporary directory valid while the owning [`ExtractedPackages`] lives.
    /// Cloning this record does not extend the directory lifetime.
    pub directory: PathBuf,
}

impl ExtractedPackages {
    /// Expand ZIP, TAR, TAR.GZ or TGZ files in order into separate directories.
    ///
    /// An empty request performs no filesystem work. Unsupported extensions,
    /// malformed data and I/O errors abort the entire batch. The owner tries
    /// to remove its workspace on failure and on normal drop. Immediate process
    /// exit bypasses Rust destructors. Extraction alone does not establish
    /// package completeness or validate the resulting Gerber layers.
    pub fn extract(archives: &[PathBuf]) -> Result<Self> {
        let mut batch = Self {
            root: None,
            packages: Vec::new(),
        };
        if archives.is_empty() {
            return Ok(batch);
        }
        // Install ownership before any subsequent operation can return an error.
        let root = batch.root.insert(temp_root()?);
        for (index, archive) in archives.iter().enumerate() {
            let directory = root.join(format!("package-{index}"));
            fs::create_dir_all(&directory).with_context(|| {
                format!(
                    "failed to create archive output directory {}",
                    directory.display()
                )
            })?;
            extract_archive(archive, &directory)?;
            batch.packages.push(ExtractedPackage {
                archive: archive.clone(),
                directory,
            });
        }
        Ok(batch)
    }

    /// Borrow each input archive and its corresponding extraction path in input order.
    pub fn packages(&self) -> &[ExtractedPackage] {
        &self.packages
    }

    /// Copy directory paths in input order. Keep the owner alive while using them.
    pub fn directories(&self) -> Vec<PathBuf> {
        self.packages
            .iter()
            .map(|package| package.directory.clone())
            .collect()
    }
}

impl Drop for ExtractedPackages {
    /// Best-effort removal also covers directories left by a failed member read.
    fn drop(&mut self) {
        if let Some(root) = &self.root {
            let _ = fs::remove_dir_all(root);
        }
    }
}

/// Dispatch by case-insensitive filename suffix without guessing from archive bytes.
fn extract_archive(archive: &Path, output_dir: &Path) -> Result<()> {
    let lower = archive
        .file_name()
        .and_then(|name| name.to_str())
        .unwrap_or_default()
        .to_ascii_lowercase();
    if lower.ends_with(".zip") {
        extract_zip(archive, output_dir)
    } else if lower.ends_with(".tar.gz") || lower.ends_with(".tgz") {
        extract_tar_gz(archive, output_dir)
    } else if lower.ends_with(".tar") {
        extract_tar(archive, output_dir)
    } else {
        Err(anyhow!(
            "unsupported package archive {}; expected .zip, .tar, .tar.gz, or .tgz",
            archive.display()
        ))
    }
}

/// Skip unsafe paths, create directories and copy remaining ZIP entries as file bytes.
fn extract_zip(archive: &Path, output_dir: &Path) -> Result<()> {
    let file =
        File::open(archive).with_context(|| format!("failed to open {}", archive.display()))?;
    let mut zip = zip::ZipArchive::new(file)
        .with_context(|| format!("failed to read zip archive {}", archive.display()))?;
    for index in 0..zip.len() {
        let mut entry = zip.by_index(index).with_context(|| {
            format!(
                "failed to read entry {index} from zip archive {}",
                archive.display()
            )
        })?;
        let Some(relative) = safe_archive_name(entry.name()) else {
            continue;
        };
        let output_path = output_dir.join(relative);
        if entry.is_dir() {
            fs::create_dir_all(&output_path).with_context(|| {
                format!(
                    "failed to create extracted directory {}",
                    output_path.display()
                )
            })?;
            continue;
        }
        if let Some(parent) = output_path.parent() {
            fs::create_dir_all(parent).with_context(|| {
                format!("failed to create extracted directory {}", parent.display())
            })?;
        }
        let mut output = File::create(&output_path).with_context(|| {
            format!("failed to create extracted file {}", output_path.display())
        })?;
        io::copy(&mut entry, &mut output)
            .with_context(|| format!("failed to extract {}", output_path.display()))?;
    }
    Ok(())
}

/// Feed a gzip decoder into the shared TAR member reader.
fn extract_tar_gz(archive: &Path, output_dir: &Path) -> Result<()> {
    let file =
        File::open(archive).with_context(|| format!("failed to open {}", archive.display()))?;
    let decoder = flate2::read::GzDecoder::new(file);
    extract_tar_reader(decoder, archive, output_dir)
}

/// Open an uncompressed TAR and retain the archive name for errors.
fn extract_tar(archive: &Path, output_dir: &Path) -> Result<()> {
    let file =
        File::open(archive).with_context(|| format!("failed to open {}", archive.display()))?;
    extract_tar_reader(file, archive, output_dir)
}

/// Unpack regular files and directories with accepted paths, ignoring links and special entries.
fn extract_tar_reader<R: io::Read>(reader: R, archive: &Path, output_dir: &Path) -> Result<()> {
    let mut tar = tar::Archive::new(reader);
    for entry in tar
        .entries()
        .with_context(|| format!("failed to read tar archive {}", archive.display()))?
    {
        let mut entry =
            entry.with_context(|| format!("failed to read entry from {}", archive.display()))?;
        let path = entry
            .path()
            .with_context(|| format!("failed to read tar entry path from {}", archive.display()))?;
        let Some(relative) = safe_relative_path(&path) else {
            continue;
        };
        let output_path = output_dir.join(relative);
        let entry_type = entry.header().entry_type();
        if entry_type.is_dir() {
            fs::create_dir_all(&output_path).with_context(|| {
                format!(
                    "failed to create extracted directory {}",
                    output_path.display()
                )
            })?;
            continue;
        }
        if !entry_type.is_file() {
            continue;
        }
        if let Some(parent) = output_path.parent() {
            fs::create_dir_all(parent).with_context(|| {
                format!("failed to create extracted directory {}", parent.display())
            })?;
        }
        entry
            .unpack(&output_path)
            .with_context(|| format!("failed to extract {}", output_path.display()))?;
    }
    Ok(())
}

/// Discard current-directory components and reject empty, rooted, prefixed or parent paths.
fn safe_relative_path(path: &Path) -> Option<PathBuf> {
    let mut safe = PathBuf::new();
    for component in path.components() {
        match component {
            Component::Normal(part) => safe.push(part),
            Component::CurDir => {}
            Component::RootDir | Component::Prefix(_) | Component::ParentDir => return None,
        }
    }
    (!safe.as_os_str().is_empty()).then_some(safe)
}

/// Reject embedded NUL bytes and treat ZIP backslashes as separators before path validation.
fn safe_archive_name(name: &str) -> Option<PathBuf> {
    if name.contains('\0') {
        return None;
    }
    let normalized = name.replace('\\', "/");
    safe_relative_path(Path::new(&normalized))
}

/// Claim a private workspace in one filesystem operation. Retry up to
/// 1,000 collisions after the first candidate, including dangling symlinks.
/// Never adopt a directory already owned by another extraction.
fn temp_root() -> Result<PathBuf> {
    let base = std::env::temp_dir();
    fs::create_dir_all(&base)
        .with_context(|| format!("failed to create temporary directory {}", base.display()))?;
    let builder = &mut fs::DirBuilder::new();
    #[cfg(unix)]
    {
        use std::os::unix::fs::DirBuilderExt;
        builder.mode(0o700);
    }
    for attempt in 0..=1000 {
        let candidate = base.join(format!(
            "hyperdrc-archives-{}-{attempt}",
            std::process::id()
        ));
        match builder.create(&candidate) {
            Ok(()) => return Ok(candidate),
            Err(error) if error.kind() == io::ErrorKind::AlreadyExists => continue,
            Err(error) => {
                return Err(error).with_context(|| {
                    format!("failed to create archive workspace {}", candidate.display())
                });
            }
        }
    }
    Err(anyhow!("failed to allocate a temporary archive workspace"))
}

/// Exercise path selection, extracted bytes and workspace ownership with real archives.
#[cfg(test)]
mod tests {
    use std::fs::{File, create_dir_all, read_to_string, remove_dir_all, write};
    use std::io::Write;

    use super::{ExtractedPackages, safe_archive_name, safe_relative_path};

    /// Distinguish fixture paths by process ID and wall-clock nanoseconds.
    fn id() -> String {
        format!(
            "{}-{:?}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        )
    }

    /// Check relative paths, backslash normalization and invalid ZIP member names.
    #[test]
    fn safe_relative_paths_reject_traversal() {
        assert!(safe_relative_path(std::path::Path::new("gerbers/top.gtl")).is_some());
        assert!(safe_relative_path(std::path::Path::new("../top.gtl")).is_none());
        assert!(safe_relative_path(std::path::Path::new("/tmp/top.gtl")).is_none());
        assert!(safe_archive_name("gerbers\\top.gtl").is_some());
        assert!(safe_archive_name("..\\top.gtl").is_none());
        assert!(safe_archive_name("gerbers/\0/top.gtl").is_none());
    }

    /// Preserve nested Gerber bytes and skip the parent-directory ZIP entry.
    #[test]
    fn extracts_zip_packages() {
        let dir = std::env::temp_dir().join(format!("hyperdrc-zip-source-{}", id()));
        let _ = remove_dir_all(&dir);
        create_dir_all(&dir).unwrap();
        let archive_path = dir.join("package.zip");
        {
            let file = File::create(&archive_path).unwrap();
            let mut writer = zip::ZipWriter::new(file);
            let options = zip::write::SimpleFileOptions::default();
            writer.start_file("gerbers/top.gtl", options).unwrap();
            writer.write_all(b"%MOMM*%\nM02*\n").unwrap();
            writer.start_file("../evil.gtl", options).unwrap();
            writer.write_all(b"bad").unwrap();
            writer.finish().unwrap();
        }

        let extracted = ExtractedPackages::extract(std::slice::from_ref(&archive_path)).unwrap();
        let package = &extracted.packages()[0];

        assert!(package.directory.join("gerbers/top.gtl").exists());
        assert!(!package.directory.join("evil.gtl").exists());
        assert_eq!(
            read_to_string(package.directory.join("gerbers/top.gtl")).unwrap(),
            "%MOMM*%\nM02*\n"
        );
        let _ = remove_dir_all(dir);
    }

    /// Find the nested bottom layer under its TAR member path.
    #[test]
    fn extracts_tar_packages() {
        let dir = std::env::temp_dir().join(format!("hyperdrc-tar-source-{}", id()));
        let _ = remove_dir_all(&dir);
        create_dir_all(dir.join("input")).unwrap();
        write(dir.join("input/bottom.gbl"), "%MOMM*%\nM02*\n").unwrap();
        let archive_path = dir.join("package.tar");
        {
            let file = File::create(&archive_path).unwrap();
            let mut builder = tar::Builder::new(file);
            builder
                .append_path_with_name(dir.join("input/bottom.gbl"), "gerbers/bottom.gbl")
                .unwrap();
            builder.finish().unwrap();
        }

        let extracted = ExtractedPackages::extract(std::slice::from_ref(&archive_path)).unwrap();

        assert!(
            extracted.packages()[0]
                .directory
                .join("gerbers/bottom.gbl")
                .exists()
        );
        let _ = remove_dir_all(dir);
    }

    /// Exercise temporary directory selection in a fresh process without
    /// changing the environment of other tests running in parallel.
    fn in_isolated_temp(test_name: &str, check: impl FnOnce(&std::path::Path)) {
        let test = format!("package_archive::tests::{test_name}");
        if std::env::var("HYPERDRC_WORKSPACE_CASE").as_deref() == Ok(test.as_str()) {
            check(&std::env::temp_dir());
            return;
        }
        let dir = tempfile::tempdir().unwrap();
        let result = std::process::Command::new(std::env::current_exe().unwrap())
            .env("HYPERDRC_WORKSPACE_CASE", &test)
            .env("TMPDIR", dir.path())
            .env("TMP", dir.path())
            .env("TEMP", dir.path())
            .args(["--exact", &test])
            .output()
            .unwrap();
        let output = String::from_utf8_lossy(&result.stdout);
        assert!(
            result.status.success() && output.contains("1 passed"),
            "{output} {}",
            String::from_utf8_lossy(&result.stderr)
        );
    }

    /// Without archive inputs even an interrupted conversion needs no extraction workspace.
    #[test]
    fn empty_request_creates_no_workspace() {
        in_isolated_temp("empty_request_creates_no_workspace", |root| {
            let extracted = ExtractedPackages::extract(&[]).unwrap();
            assert!(extracted.packages().is_empty());
            assert!(extracted.directories().is_empty());
            assert_eq!(std::fs::read_dir(root).unwrap().count(), 0);
        });
    }

    /// Roll back an entire batch when a later archive fails, leaving inputs intact.
    #[test]
    fn later_error_removes_partial_workspace() {
        in_isolated_temp("later_error_removes_partial_workspace", |root| {
            let valid = root.join("valid.zip");
            let mut writer = zip::ZipWriter::new(File::create(&valid).unwrap());
            writer
                .start_file("front.gtl", zip::write::SimpleFileOptions::default())
                .unwrap();
            writer.write_all(b"board").unwrap();
            writer.finish().unwrap();
            let invalid = root.join("invalid.tar");
            write(&invalid, b"short").unwrap();
            let err = ExtractedPackages::extract(&[valid.clone(), invalid.clone()]).unwrap_err();
            assert!(format!("{err:#}").contains("invalid.tar"));
            assert!(valid.is_file() && invalid.is_file());
            assert_eq!(std::fs::read_dir(root).unwrap().count(), 2);
            let retry = ExtractedPackages::extract(&[valid]).unwrap();
            assert_eq!(
                read_to_string(retry.directories()[0].join("front.gtl")).unwrap(),
                "board"
            );
            drop(retry);
            assert_eq!(std::fs::read_dir(root).unwrap().count(), 2);
        });
    }

    /// Overlapping owners cannot share a root or remove another batch's files.
    #[test]
    fn independent_workspaces_preserve_existing_directories() {
        in_isolated_temp(
            "independent_workspaces_preserve_existing_directories",
            |root| {
                let occupied = root.join(format!("hyperdrc-archives-{}-0", std::process::id()));
                create_dir_all(&occupied).unwrap();
                write(occupied.join("keep"), b"keep").unwrap();
                let valid = root.join("valid.zip");
                zip::ZipWriter::new(File::create(&valid).unwrap())
                    .finish()
                    .unwrap();
                let first = ExtractedPackages::extract(std::slice::from_ref(&valid)).unwrap();
                let second = ExtractedPackages::extract(&[valid]).unwrap();
                let left = first.directories().remove(0);
                let right = second.directories().remove(0);
                assert_ne!(left.parent(), right.parent());
                drop(first);
                assert!(!left.exists() && right.is_dir());
                drop(second);
                assert!(!right.exists());
                assert_eq!(read_to_string(occupied.join("keep")).unwrap(), "keep");
                assert_eq!(std::fs::read_dir(root).unwrap().count(), 2);
            },
        );
    }

    /// Reserve the first name with a dangling symlink and verify the next
    /// workspace belongs to the caller alone.
    #[cfg(unix)]
    #[test]
    fn occupied_link_is_not_an_available_root() {
        use std::os::unix::fs::{PermissionsExt, symlink};
        in_isolated_temp("occupied_link_is_not_an_available_root", |root| {
            let link = root.join(format!("hyperdrc-archives-{}-0", std::process::id()));
            symlink("missing", &link).unwrap();
            let valid = root.join("valid.zip");
            zip::ZipWriter::new(File::create(&valid).unwrap())
                .finish()
                .unwrap();
            let owner = ExtractedPackages::extract(&[valid]).unwrap();
            let workspace = owner.root.as_ref().unwrap();
            assert_ne!(workspace, &link);
            assert_eq!(
                std::fs::metadata(workspace).unwrap().permissions().mode() & 0o077,
                0
            );
            drop(owner);
            assert!(link.is_symlink());
            assert!(!root.join("missing").exists());
        });
    }
}
