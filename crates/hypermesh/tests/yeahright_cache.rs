//! Regressions for concurrent fixture publication, failed preparation and cache reuse.

/// Exercise the same verification and publication path used by the benchmark binaries.
#[path = "../competitive/yeahright.rs"]
mod fixture;

use std::{fs, io::Write, panic::catch_unwind, sync::Barrier};

/// SHA-256 of the three bytes abc, independent of the fixture loader.
const DIGEST: &str = "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad";

/// An unwinding producer, a wrong length and a same-length digest mismatch
/// must each leave only the previous file. Retry installs the verified bytes.
#[test]
fn refused_writers_leave_no_partial_files_and_can_retry() {
    let directory = tempfile::tempdir().unwrap();
    let path = directory.path().join("archive");
    fs::write(&path, b"old").unwrap();
    for (contents, abort_producer) in [
        (b"unfinished".as_slice(), true),
        (b"a", false),
        (b"abd", false),
    ] {
        let result = catch_unwind(|| {
            fixture::ensure_verified(&path, Some(3), DIGEST, |staged| {
                staged.write_all(contents).unwrap();
                assert!(!abort_producer, "simulated download failure");
            })
        });
        assert!(result.is_err());
        assert_eq!(fs::read(&path).unwrap(), b"old");
        assert_eq!(directory.path().read_dir().unwrap().count(), 1);
    }
    fixture::ensure_verified(&path, Some(3), DIGEST, |file| {
        file.write_all(b"abc").unwrap()
    });
    assert_eq!(fs::read(&path).unwrap(), b"abc");
    fixture::ensure_verified(&path, None, DIGEST, |_| {
        panic!("valid archive should be reused")
    });
}

/// Match the permissions that ordinary file creation grants under the current
/// umask so a shared cache remains readable by the same consumers.
#[cfg(unix)]
#[test]
fn published_fixture_preserves_normal_creation_permissions() {
    use std::os::unix::fs::PermissionsExt;
    let directory = tempfile::tempdir().unwrap();
    let reference = directory.path().join("reference");
    fs::write(&reference, b"abc").unwrap();
    let path = directory.path().join("fixture");
    fixture::ensure_verified(&path, Some(3), DIGEST, |file| {
        file.write_all(b"abc").unwrap()
    });
    assert_eq!(
        fs::metadata(path).unwrap().permissions().mode() & 0o777,
        fs::metadata(reference).unwrap().permissions().mode() & 0o777
    );
}

/// Hold two producers after writing to force simultaneous staging, then
/// require both to publish successfully and leave only the complete fixture.
#[test]
fn concurrent_writers_publish_the_same_verified_bytes() {
    let directory = tempfile::tempdir().unwrap();
    let path = directory.path().join("controlmesh.obj");
    let both_wrote = Barrier::new(2);
    std::thread::scope(|threads| {
        for _ in 0..2 {
            threads.spawn(|| {
                fixture::ensure_verified(&path, Some(3), DIGEST, |staged| {
                    staged.write_all(b"abc").unwrap();
                    both_wrote.wait();
                })
            });
        }
    });
    assert_eq!(fs::read(&path).unwrap(), b"abc");
    assert_eq!(directory.path().read_dir().unwrap().count(), 1);
}

/// Read the upstream OBJ through both entry points and check the independent
/// source vertex count. Requires the explicit external-corpus opt-in.
#[test]
#[ignore = "requires YEAHRIGHT_BENCH=1 and the external benchmark fixture"]
fn verified_control_obj_matches_pinned_source_size() {
    assert!(fixture::enabled());
    let path = fixture::control_mesh_path();
    let text = fixture::control_mesh_source();
    assert_eq!(fs::read(path).unwrap(), text.as_bytes());
    assert_eq!(text.len(), 615_279);
    assert_eq!(
        text.lines().filter(|line| line.starts_with("v ")).count(),
        5_687
    );
}
