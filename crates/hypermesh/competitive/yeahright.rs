//! Content-verified acquisition of the opt-in YeahRight control mesh.
//! Rust benchmark consumers share the archive, member name and expected bytes.

use std::{
    env, fs,
    fs::File,
    io,
    path::{Path, PathBuf},
    process::{Command, Stdio},
};

use sha2::{Digest, Sha256};
use tempfile::NamedTempFile;

/// Runtime switch enabling the external fixture for this process.
const ENABLE_ENV: &str = "YEAHRIGHT_BENCH";
/// Upstream ZIP containing the control mesh and other model assets.
const YEAHRIGHT_ARCHIVE_URL: &str =
    "https://www.cs.cmu.edu/~kmcrane/Projects/ModelRepository/yeahright.zip";
/// Digest of the complete archive, checked on download and cache reuse.
const YEAHRIGHT_ARCHIVE_SHA256: &str =
    "b3a4f314bfb8c67e36eab5faa96a146ffac90524e120769b5adb8a71be8ba3dc";
/// Uncompressed length of the selected OBJ member.
const CONTROL_MESH_BYTES: u64 = 615_279;
/// Digest of the control OBJ text, including its original line endings.
const CONTROL_MESH_SHA256: &str =
    "bf8768bf019ac505c39c92ae5d63808ee1773047aefd5d5d6700b88c1b5f1c3e";

/// Read the opt-in switch. Accept ASCII case variants of 1, true, yes and on.
/// Missing, non-Unicode and whitespace-padded values leave acquisition disabled.
pub fn enabled() -> bool {
    env::var(ENABLE_ENV).ok().is_some_and(|value| {
        matches!(
            value.to_ascii_lowercase().as_str(),
            "1" | "true" | "yes" | "on"
        )
    })
}

/// Return the verified control OBJ. Check the archive first even on a warm cache.
/// A miss uses curl with redirects and three retries, then unzip for the named
/// member. Disabled acquisition, command errors and verification failures panic.
pub fn control_mesh_path() -> PathBuf {
    assert!(
        enabled(),
        "the YeahRight benchmark is opt-in; set {ENABLE_ENV}=1 to download and run it"
    );
    let directory = fixture_directory();
    fs::create_dir_all(&directory).unwrap_or_else(|error| {
        panic!(
            "failed to create YeahRight benchmark cache {}: {error}",
            directory.display()
        )
    });
    let archive = directory.join("yeahright.zip");
    ensure_verified(&archive, None, YEAHRIGHT_ARCHIVE_SHA256, |temporary| {
        let status = Command::new("curl")
            .args(["-fL", "--retry", "3", "--output"])
            .arg(temporary.path())
            .arg(YEAHRIGHT_ARCHIVE_URL)
            .status()
            .expect("failed to execute curl for YeahRight");
        assert!(status.success(), "YeahRight download failed: {status}");
    });
    let control_mesh = directory.join("controlmesh.obj");
    ensure_verified(
        &control_mesh,
        Some(CONTROL_MESH_BYTES),
        CONTROL_MESH_SHA256,
        |temporary| {
            let output = temporary
                .as_file()
                .try_clone()
                .expect("open staging file for unzip");
            let status = Command::new("unzip")
                .arg("-p")
                .arg(&archive)
                .arg("controlmesh.obj")
                .stdout(Stdio::from(output))
                .status()
                .expect("failed to execute unzip for YeahRight");
            assert!(
                status.success(),
                "could not extract controlmesh.obj: {status}"
            );
        },
    );
    control_mesh
}

/// Read the verified OBJ as UTF-8 text. Read and acquisition failures panic.
pub fn control_mesh_source() -> String {
    let path = control_mesh_path();
    fs::read_to_string(&path)
        .unwrap_or_else(|error| panic!("failed to read {}: {error}", path.display()))
}

/// Use the runtime Cargo target override or the compiling package's target directory.
/// A relative override is resolved against the working directory.
fn fixture_directory() -> PathBuf {
    let target = if let Some(directory) = env::var_os("CARGO_TARGET_DIR") {
        std::path::absolute(directory).expect("resolve benchmark target directory")
    } else {
        Path::new(env!("CARGO_MANIFEST_DIR")).join("target")
    };
    target.join("benchmark-fixtures/yeahright")
}

/// Reuse a matching file or have the producer fill a separate file in its directory.
/// Every writer verifies its own bytes before atomic replacement. Concurrent misses
/// may duplicate work. Returning or unwinding from a failed attempt drops its staging
/// file. Abrupt process termination can leave a temporary file behind.
pub(super) fn ensure_verified(
    path: &Path,
    bytes: Option<u64>,
    sha256: &str,
    produce: impl FnOnce(&mut NamedTempFile),
) {
    if file_matches(path, bytes, sha256) {
        return;
    }
    let builder = &mut tempfile::Builder::new();
    // Keep ordinary file creation permissions for runners sharing a Unix cache.
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        builder.permissions(fs::Permissions::from_mode(0o666));
    }
    let mut staged = builder
        .tempfile_in(path.parent().expect("fixture has a cache directory"))
        .unwrap_or_else(|error| panic!("could not stage {}: {error}", path.display()));
    produce(&mut staged);
    assert!(
        file_matches(staged.path(), bytes, sha256),
        "fixture verification failed for {}",
        path.display()
    );
    staged
        .persist(path)
        .unwrap_or_else(|error| panic!("could not install {}: {error}", path.display()));
}

/// Stream the file into SHA-256 after checking any required length on the same
/// open handle. An unreadable file or mismatching length or digest is a cache miss.
fn file_matches(path: &Path, bytes: Option<u64>, sha256: &str) -> bool {
    let Ok(mut file) = File::open(path) else {
        return false;
    };
    if let Some(bytes) = bytes
        && file.metadata().map(|m| m.len()).ok() != Some(bytes)
    {
        return false;
    }
    let mut hash = Sha256::new();
    io::copy(&mut file, &mut hash).is_ok() && format!("{:x}", hash.finalize()) == sha256
}
