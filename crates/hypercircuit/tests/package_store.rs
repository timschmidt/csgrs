//! Publication, interruption and retry through the public content-addressed store.
#![cfg(feature = "interchange")]

use hypercircuit::{
    AdapterKind, Circuit, CircuitId, CircuitLibrary, CircuitLibraryArtifact, CircuitPackageName,
    CircuitPackageStore, LockedCircuitPackage, PackageResolutionError, PackageSource,
    SignalBundleLibrary, TransientPolicy,
};
use semver::Version;

/// A valid circuit library whose compact JSON exceeds the child writer's file-size limit.
fn artifact() -> CircuitLibraryArtifact {
    let circuit = Circuit::new(
        CircuitId::new("controller".repeat(512)).unwrap(),
        TransientPolicy::Static,
        AdapterKind::Dc,
    );
    CircuitLibraryArtifact::new(
        CircuitPackageName::new("controls").unwrap(),
        Version::new(1, 0, 0),
        CircuitLibrary {
            root: circuit.id.clone(),
            circuits: vec![circuit],
        },
        SignalBundleLibrary::new(),
    )
    .unwrap()
}

/// Retain the expected lock coordinate independently of the publish result.
fn coordinate(artifact: &CircuitLibraryArtifact) -> LockedCircuitPackage {
    LockedCircuitPackage {
        name: artifact.package.clone(),
        version: artifact.version.clone(),
        source: PackageSource::Path("fixture".into()),
        digest: artifact.digest().unwrap(),
    }
}

/// A missing object must expose the native I/O kind to both library loaders.
#[test]
fn missing_artifact_preserves_io_cause() {
    use std::error::Error;
    let root = tempfile::tempdir().unwrap();
    let store = CircuitPackageStore::new(root.path());
    let locked = coordinate(&artifact());
    for error in [
        store.load(&locked).unwrap_err(),
        store.load_circuit_library(&locked).unwrap_err(),
    ] {
        let PackageResolutionError::ArtifactIo(ref failure) = error else {
            panic!("{error}")
        };
        assert_eq!(failure.operation, "read package");
        assert_eq!(
            failure.path.file_stem().unwrap().to_str().unwrap(),
            locked.digest.value
        );
        let cause = error
            .source()
            .and_then(|source| source.downcast_ref::<std::io::Error>());
        assert_eq!(
            cause.map(std::io::Error::kind),
            Some(std::io::ErrorKind::NotFound)
        );
    }
}

/// Kill a writer at its first over-limit write in a child process. A fresh writer
/// must recover the coordinate without manual removal of a partially written object.
#[cfg(target_os = "linux")]
#[test]
fn interrupted_publication_allows_fresh_retry() {
    use std::os::unix::process::ExitStatusExt;
    /// Isolated destination passed from the parent test to its capped writer.
    const CHILD_ROOT: &str = "HYPERCIRCUIT_INTERRUPTED_PUBLICATION_STORE";
    /// Distinguish ordinary write failure from abrupt child termination.
    const HANDLE_LIMIT: &str = "HYPERCIRCUIT_TEST_HANDLE_FILE_LIMIT";
    let artifact = artifact();
    let locked = coordinate(&artifact);
    if let Some(root) = std::env::var_os(CHILD_ROOT) {
        use std::error::Error;
        let error = CircuitPackageStore::new(root)
            .publish_circuit_library(&artifact, locked.source)
            .unwrap_err();
        assert!(
            std::env::var_os(HANDLE_LIMIT).is_some(),
            "expected a file-size signal"
        );
        let PackageResolutionError::ArtifactIo(ref failure) = error else {
            panic!("{error}")
        };
        assert_eq!(failure.operation, "write staging file");
        assert_eq!(
            error
                .source()
                .unwrap()
                .downcast_ref::<std::io::Error>()
                .unwrap()
                .kind(),
            std::io::ErrorKind::FileTooLarge
        );
        assert_eq!(
            std::fs::read_dir(failure.path.parent().unwrap())
                .unwrap()
                .count(),
            0
        );
        return;
    }
    for handled in [false, true] {
        let root = tempfile::tempdir().unwrap();
        let mut child = std::process::Command::new("sh");
        let script = if handled {
            child.env(HANDLE_LIMIT, "1");
            r#"trap '' XFSZ && ulimit -f 1 && exec "$@""#
        } else {
            child.env_remove(HANDLE_LIMIT);
            r#"ulimit -c 0 && ulimit -f 1 && exec "$@""#
        };
        let output = child
            .args(["-c", script, "sh"])
            .arg(std::env::current_exe().unwrap())
            .args(["--exact", "interrupted_publication_allows_fresh_retry"])
            .env(CHILD_ROOT, root.path())
            .output()
            .unwrap();
        let status = output.status;
        if handled {
            assert!(
                status.success(),
                "{status}\n{}\n{}",
                String::from_utf8_lossy(&output.stdout),
                String::from_utf8_lossy(&output.stderr)
            );
        } else {
            let signal = status
                .signal()
                .expect("expected termination by a file-size signal");
            let name = std::process::Command::new("sh")
                .args(["-c", r#"kill -l "$1""#, "sh", &signal.to_string()])
                .output()
                .unwrap();
            assert!(name.status.success());
            assert_eq!(String::from_utf8(name.stdout).unwrap().trim(), "XFSZ");
        }
        let store = CircuitPackageStore::new(root.path());
        let missing = store.load_circuit_library(&locked).unwrap_err();
        assert!(matches!(missing, PackageResolutionError::ArtifactIo(_)));
        let retry = store
            .publish_circuit_library(&artifact, locked.source.clone())
            .unwrap();
        assert!(retry.created);
        assert_eq!(
            std::fs::read(&retry.path).unwrap(),
            artifact.canonical_bytes().unwrap()
        );
        assert_eq!(store.load_circuit_library(&locked).unwrap(), artifact);
    }
}

/// Concurrent creators of the same valid object agree on one creation and retain
/// the exact bytes. A later conflicting file is preserved for diagnosis.
#[test]
fn concurrent_publication_preserves_bytes_and_existing_collisions() {
    let root = tempfile::tempdir().unwrap();
    let store = CircuitPackageStore::new(root.path());
    let artifact = artifact();
    let locked = coordinate(&artifact);
    let start = std::sync::Barrier::new(4);
    let publications = std::thread::scope(|scope| {
        let threads = (0..4)
            .map(|_| {
                scope.spawn(|| {
                    let candidate = self::artifact();
                    start.wait();
                    store
                        .publish_circuit_library(&candidate, PackageSource::Path("fixture".into()))
                        .unwrap()
                })
            })
            .collect::<Vec<_>>();
        threads
            .into_iter()
            .map(|thread| thread.join().unwrap())
            .collect::<Vec<_>>()
    });
    assert_eq!(
        publications.iter().filter(|report| report.created).count(),
        1
    );
    let path = &publications[0].path;
    assert!(
        publications
            .iter()
            .all(|report| &report.path == path && report.release.digest == locked.digest)
    );
    assert_eq!(
        std::fs::read_dir(path.parent().unwrap()).unwrap().count(),
        1
    );
    assert_eq!(
        std::fs::read(path).unwrap(),
        artifact.canonical_bytes().unwrap()
    );
    assert_eq!(store.load_circuit_library(&locked).unwrap(), artifact);
    let canonical = artifact.canonical_bytes().unwrap();
    let mut changed = canonical.clone();
    changed[0] ^= 1;
    let mut trailing = canonical.clone();
    trailing.push(b' ');
    for different in [
        changed,
        trailing,
        canonical[..canonical.len() - 1].to_vec(),
        Vec::new(),
    ] {
        std::fs::write(path, &different).unwrap();
        assert_eq!(
            store
                .publish_circuit_library(&artifact, locked.source.clone())
                .unwrap_err(),
            PackageResolutionError::ArtifactDigestCollision
        );
        assert_eq!(std::fs::read(path).unwrap(), different);
    }
}

/// Keep the ordinary create-mode and process umask for a newly published store object.
#[cfg(unix)]
#[test]
fn published_file_keeps_store_creation_permissions() {
    use std::os::unix::fs::PermissionsExt;
    let root = tempfile::tempdir().unwrap();
    let reference = root.path().join("reference");
    std::fs::write(&reference, []).unwrap();
    let candidate = artifact();
    let published = CircuitPackageStore::new(root.path())
        .publish_circuit_library(&candidate, PackageSource::Path("fixture".into()))
        .unwrap();
    assert_eq!(
        std::fs::metadata(&published.path)
            .unwrap()
            .permissions()
            .mode()
            & 0o777,
        std::fs::metadata(reference).unwrap().permissions().mode() & 0o777
    );
}
