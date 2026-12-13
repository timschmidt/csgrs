//! Filesystem boundary shared by the part and circuit package formats.
//! Writers install a synced staging file at its final digest path without replacing an existing object.

use std::fmt::{Display, Formatter};
use std::fs::{self, File};
use std::io::{self, Read, Write};
use std::path::{Path, PathBuf};
use std::sync::Arc;

use super::PackageResolutionError;

/// Filesystem operation, affected path and original OS error for a package read or publication.
/// Clones share the native cause. Equality compares context, error kind, OS code and diagnostic text.
#[derive(Clone, Debug)]
pub struct PackageFileError {
    /// Operation that failed while accessing a package or its staging file.
    pub operation: &'static str,
    /// Path supplied to the failed operation, or the parent directory for staging-file creation.
    pub path: PathBuf,
    /// Original error shared by clones of the diagnostic.
    source: Arc<io::Error>,
}

impl PartialEq for PackageFileError {
    /// Compare observable filesystem diagnostics, including independently obtained failures.
    fn eq(&self, other: &Self) -> bool {
        self.operation == other.operation
            && self.path == other.path
            && self.source.kind() == other.source.kind()
            && self.source.raw_os_error() == other.source.raw_os_error()
            && self.source.to_string() == other.source.to_string()
    }
}

impl Eq for PackageFileError {}

impl Display for PackageFileError {
    /// Include the operation and path alongside the native diagnostic.
    fn fmt(&self, f: &mut Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "{} {}: {}",
            self.operation,
            self.path.display(),
            self.source
        )
    }
}

impl std::error::Error for PackageFileError {
    /// Expose the original I/O error and any source it retains.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        Some(self.source.as_ref())
    }
}

/// Preserve the failed operation and native error independently of its formatted message.
fn failure(operation: &'static str, path: &Path, source: io::Error) -> PackageResolutionError {
    PackageResolutionError::ArtifactIo(PackageFileError {
        operation,
        path: path.to_owned(),
        source: Arc::new(source),
    })
}

/// Read stored bytes for digest, canonical encoding and package-coordinate verification.
pub(super) fn read(path: &Path) -> Result<Vec<u8>, PackageResolutionError> {
    fs::read(path).map_err(|source| failure("read package", path, source))
}

/// Compare bytes through EOF with a fixed-size buffer. Return an existing hit only
/// when the entire file matches, including its length.
fn confirm_existing(
    mut file: File,
    path: &Path,
    mut expected: &[u8],
) -> Result<(), PackageResolutionError> {
    let mut buffer = [0; 8192];
    loop {
        let count = match file.read(&mut buffer) {
            Ok(count) => count,
            Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
            Err(e) => return Err(failure("compare stored package", path, e)),
        };
        if count == 0 {
            return if expected.is_empty() {
                Ok(())
            } else {
                Err(PackageResolutionError::ArtifactDigestCollision)
            };
        }
        expected = expected
            .strip_prefix(&buffer[..count])
            .ok_or(PackageResolutionError::ArtifactDigestCollision)?;
    }
}

/// Return true for the sole creator and false for a byte-identical hit. A competing
/// writer can observe the final name only after the full contents have been synced.
/// Abrupt process termination can leave a staging file. Such files are outside
/// the digest namespace. Persistence of directory entries across power loss is filesystem-dependent.
pub(super) fn publish(path: &Path, bytes: &[u8]) -> Result<bool, PackageResolutionError> {
    match File::open(path) {
        Ok(file) => {
            confirm_existing(file, path, bytes)?;
            return Ok(false);
        }
        Err(e) if e.kind() == io::ErrorKind::NotFound => {}
        Err(e) => return Err(failure("open stored package", path, e)),
    }
    let parent = path
        .parent()
        .expect("artifact paths include package and version directories");
    fs::create_dir_all(parent).map_err(|e| failure("create package directory", parent, e))?;
    let mut builder = tempfile::Builder::new();
    builder.prefix(".package-");
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        builder.permissions(fs::Permissions::from_mode(0o666));
    }
    let mut staged = builder
        .tempfile_in(parent)
        .map_err(|e| failure("create staging file in", parent, e))?;
    staged
        .write_all(bytes)
        .map_err(|e| failure("write staging file", staged.path(), e))?;
    staged
        .as_file()
        .sync_all()
        .map_err(|e| failure("sync staging file", staged.path(), e))?;
    match staged.persist_noclobber(path) {
        Ok(_) => Ok(true),
        Err(e) if e.error.kind() == io::ErrorKind::AlreadyExists => {
            let file = File::open(path).map_err(|e| failure("open competing package", path, e))?;
            confirm_existing(file, path, bytes)?;
            Ok(false)
        }
        Err(e) => Err(failure("install package", path, e.error)),
    }
}
