//! Regression cases for manufacturing job discovery, file counts and
//! bounded text evidence. The bytes are small record samples, not PCB models.

use std::io::Write;
use std::path::Path;

use super::{explicit_package_inputs, manufacturing_handoff_diagnostics};
use crate::io::{self, IoAdapter, IoRole};
use crate::report::{Diagnostic, Severity};

/// Inspect the supplied handoff through the application dispatcher, including
/// attribution and the role-level package warning.
fn reports(path: &Path) -> Vec<Diagnostic> {
    let files = explicit_package_inputs(
        std::slice::from_ref(&path.to_owned()),
        IoAdapter::DirectFile,
        IoRole::ManufacturingHandoff,
    );
    let rows = manufacturing_handoff_diagnostics(&files);
    assert_eq!(
        rows[0].code, "manufacturing-handoff::odb-package",
        "{rows:?}"
    );
    for row in &rows {
        assert_eq!(row.source, path.display().to_string());
        assert_eq!(row.line, None);
        assert_eq!(row.severity, Severity::Warning);
    }
    rows
}

/// Select a single warning by its complete ODB++ code.
fn message<'a>(rows: &'a [Diagnostic], kind: &str) -> &'a str {
    let code = format!("manufacturing-handoff::odb-{kind}");
    let mut found = rows.iter().filter(|r| r.code == code);
    let first = found
        .next()
        .unwrap_or_else(|| panic!("missing {code} in {rows:?}"));
    assert!(found.next().is_none(), "{rows:?}");
    &first.message
}

/// Write an explicit directory entry for names ending in slash.
fn zip_job(path: &Path, entries: &[(&str, &[u8])]) {
    let mut writer = zip::ZipWriter::new(std::fs::File::create(path).unwrap());
    let options = zip::write::SimpleFileOptions::default();
    for &(name, data) in entries {
        if name.ends_with('/') {
            writer.add_directory(name, options).unwrap();
        } else {
            writer.start_file(name, options).unwrap();
            writer.write_all(data).unwrap();
        }
    }
    writer.finish().unwrap();
}

/// Wrap the same directory and two files in a TAR stream.
fn tar_job() -> Vec<u8> {
    let mut writer = tar::Builder::new(Vec::new());
    for (name, data) in JOB {
        let mut header = tar::Header::new_gnu();
        if name.ends_with('/') {
            header.set_entry_type(tar::EntryType::Directory);
        }
        header.set_size(data.len() as u64);
        header.set_cksum();
        writer.append_data(&mut header, name, data).unwrap();
    }
    writer.into_inner().unwrap()
}

/// Compress an arbitrary slice so a TAR stream can span gzip members.
fn gzip(bytes: &[u8]) -> Vec<u8> {
    let mut writer = flate2::write::GzEncoder::new(Vec::new(), flate2::Compression::fast());
    writer.write_all(bytes).unwrap();
    writer.finish().unwrap()
}

/// One directory named like a payload, plus mixed case and commented text.
const JOB: [(&str, &[u8]); 3] = [
    ("steps/empty/layers/l/features/", b""),
    ("matrix/matrix", b" # first\r\nL 1\r\n; skip\nL 2"),
    ("steps/pcb/LAYERS/l/FEATURES", b"P 0 0\n"),
];

/// Pin the independent file and noncomment line totals for the shared sample.
fn check_job(path: &Path) {
    let rows = reports(path);
    let tree = message(&rows, "summary");
    assert!(
        tree.contains("entries=2 matrix=true steps=1 layer-files=1 feature-files=1 "),
        "{tree}"
    );
    let content = message(&rows, "content-summary");
    assert!(
        content.contains("matrix-records=2 feature-records=1 "),
        "{content}"
    );
    assert_eq!(rows.len(), 3, "{rows:?}");
}

/// ZIP directory markers cannot contribute files or steps.
#[test]
fn odb_evidence_zip_tree() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("job_odb.zip");
    zip_job(&path, &JOB);
    check_job(&path);
}

/// TAR directory markers cannot contribute files or steps.
#[test]
fn odb_evidence_tar_tree() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("job_odb.tar");
    std::fs::write(&path, tar_job()).unwrap();
    check_job(&path);
}

/// The short gzip suffix accepted by discovery denotes a compressed TAR.
#[test]
fn odb_evidence_gzip() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("odb.GZ");
    std::fs::write(&path, gzip(&tar_job())).unwrap();
    check_job(&path);
}

/// A gzip member boundary can fall between two TAR entries.
#[test]
fn odb_evidence_gzip_members() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("odb.tar.gz");
    let tar = tar_job();
    std::fs::write(&path, [gzip(&tar[..1536]), gzip(&tar[1536..])].concat()).unwrap();
    check_job(&path);
}

/// A bad gzip trailer must not yield a successful tree summary.
#[test]
fn odb_evidence_gzip_trailer() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("odb.tgz");
    let mut bytes = gzip(&tar_job());
    *bytes.last_mut().unwrap() ^= 1;
    std::fs::write(&path, bytes).unwrap();
    let rows = reports(&path);
    message(&rows, "unreadable");
    assert_eq!(rows.len(), 2);
}

/// Normalize ZIP separators for both tree and text. Step identity includes
/// the job prefix and preserves the spelling of the step directory.
#[test]
fn odb_evidence_paths() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("odb.zip");
    zip_job(
        &path,
        &[
            ("one\\matrix\\matrix", b"M"),
            ("one\\steps\\A\\layers\\front\\features", b"P"),
            ("one/steps/a/profile", b"OB"),
            ("two/steps/a/eda/data", b"CMP"),
            ("two/steps/a/misc/data", b"not a component"),
        ],
    );
    let rows = reports(&path);
    let tree = message(&rows, "summary");
    assert!(
        tree.contains("entries=5 matrix=true steps=3 layer-files=1 feature-files=1 "),
        "{tree}"
    );
    let text = message(&rows, "content-summary");
    assert!(text.contains("matrix-records=1 feature-records=1 profile-records=1 netlist-records=0 component-records=1 "),"{text}");
}

/// Check both sides of the 64 KiB limit. Count only whole lines in the
/// prefix and keep a complete final line when EOF lands exactly on the limit.
#[test]
fn odb_evidence_payload_limit() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("odb.zip");
    let mut payload = b"one\n".to_vec();
    payload.resize(65536, b'x');
    zip_job(&path, &[("matrix/matrix", &payload)]);
    let rows = reports(&path);
    assert!(message(&rows, "content-summary").contains("matrix-records=2 "));
    assert_eq!(rows.len(), 3);
    payload.extend_from_slice(b" more\nthree\n");
    zip_job(&path, &[("matrix/matrix", &payload)]);
    let rows = reports(&path);
    let warning = message(&rows, "content-truncated");
    assert!(
        warning.contains("matrix/matrix") && warning.contains("65536"),
        "{warning}"
    );
    assert!(message(&rows, "content-partial").contains("matrix-records=1 "));
    assert_eq!(rows.len(), 4);
}

/// Splitting a UTF-8 code point at the byte budget is a truncation.
#[test]
fn odb_evidence_partial_utf8() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("odb.zip");
    let mut payload = vec![b' '; 65534];
    payload[0] = b'M';
    payload[1] = b'\n';
    payload.extend_from_slice("€\n".as_bytes());
    zip_job(&path, &[("matrix/matrix", &payload)]);
    let rows = reports(&path);
    message(&rows, "content-truncated");
    assert!(message(&rows, "content-partial").contains("matrix-records=1 "));
    assert_eq!(rows.len(), 4);
}

/// Retain the tree and subsequent readable files on a text error without
/// presenting the available counts as a complete payload inventory.
#[test]
fn odb_evidence_unreadable_payload() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("odb.zip");
    zip_job(
        &path,
        &[
            ("steps/A/profile", b"\xff"),
            ("steps/A/eda/data", b"CMP\nPKG"),
        ],
    );
    let rows = reports(&path);
    assert!(message(&rows, "summary").contains("profile-files=1 "));
    assert!(message(&rows, "content-unreadable").contains("steps/A/profile"));
    assert!(message(&rows, "content-partial").contains("component-records=2 "));
    assert_eq!(rows.len(), 4);
}

/// Inspection, artwork and IPC hints inside job archive names must not
/// select other readers. Keep plain artwork in the same directory.
#[test]
fn odb_evidence_routing() {
    let dir = tempfile::tempdir().unwrap();
    for name in [
        "copper_odb.zip",
        "odb_ipc356.tar",
        "carbon_odb.tgz",
        "ipc2581_odb.zip",
        "gencad_odb.zip",
    ] {
        std::fs::write(dir.path().join(name), b"bad").unwrap();
    }
    std::fs::write(dir.path().join("copper.gtl"), b"art").unwrap();
    let files = io::discover_package_sidecars(&[dir.path().to_owned()]).unwrap();
    assert_eq!(io::discover_gerber_dir(dir.path()).unwrap().len(), 1);
    assert!(files.ipc356_files.is_empty());
    assert_eq!(files.manufacturing_handoff_files.len(), 5);
    for file in files.manufacturing_handoff_files {
        message(&reports(&file.path), "unreadable");
    }
}

/// A nested unpacked job has one provenance record on all three discovery
/// routes. Its internal artwork and table names stay inside the job.
#[test]
fn odb_evidence_unpacked() {
    let dir = tempfile::tempdir().unwrap();
    let root = dir.path().to_owned();
    let job = root.join("carbon_odb");
    for (name, data) in JOB {
        let path = job.join(name);
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        if !name.ends_with('/') {
            std::fs::write(path, data).unwrap();
        }
    }
    check_job(&job);
    let origin = root.join("source");
    let pair = [(origin.clone(), root.clone())];
    std::fs::write(job.join("steps/pcb/copper.gtl"), b"G04 internal*").unwrap();
    std::fs::write(job.join("steps/pcb/bom.csv"), b"internal").unwrap();
    std::fs::write(root.join("top.gtl"), b"G04 external*").unwrap();
    for (files, adapter, expected) in [
        (
            io::discover_package_sidecars(std::slice::from_ref(&root)).unwrap(),
            IoAdapter::GerberDirectory,
            &root,
        ),
        (
            io::discover_package_sidecars_from_archives(&pair).unwrap(),
            IoAdapter::PackageArchive,
            &origin,
        ),
        (
            io::discover_package_sidecars_from_conversions(&pair).unwrap(),
            IoAdapter::Conversion,
            &origin,
        ),
    ] {
        assert!(files.bom_files.is_empty());
        assert_eq!(files.manufacturing_handoff_files.len(), 1);
        let file = &files.manufacturing_handoff_files[0];
        assert_eq!(file.path, job);
        assert_eq!(file.source.adapter, adapter);
        assert_eq!(file.source.origin.as_deref(), expected.to_str());
        assert_eq!(file.source.role, IoRole::ManufacturingHandoff);
    }
    let layers = io::discover_gerber_tree_from_archive(&root, &origin).unwrap();
    assert_eq!(layers.len(), 1);
    assert_eq!(layers[0].path, root.join("top.gtl"));
}

/// Directory markers identify a job even if the supplier used a board
/// name. The selected root may contain separate release artwork.
#[test]
fn odb_evidence_root() {
    let dir = tempfile::tempdir().unwrap();
    let root = dir.path().join("board");
    std::fs::create_dir_all(root.join("matrix")).unwrap();
    std::fs::create_dir_all(root.join("steps/panel")).unwrap();
    std::fs::write(root.join("matrix/matrix"), b"M\n").unwrap();
    std::fs::write(root.join("steps/panel/copper.gtl"), b"internal").unwrap();
    std::fs::write(root.join("front.gtl"), b"external").unwrap();
    let packages = [(root.with_extension("zip"), root.clone())];
    for files in [
        io::discover_package_sidecars(std::slice::from_ref(&root)).unwrap(),
        io::discover_package_sidecars_from_archives(&packages).unwrap(),
    ] {
        assert_eq!(files.manufacturing_handoff_files.len(), 1);
        assert_eq!(files.manufacturing_handoff_files[0].path, root);
        assert!(message(&reports(&root), "content-summary").contains("matrix-records=1 "));
    }
    let layers = io::discover_gerber_tree_from_archive(&root, &packages[0].0).unwrap();
    assert_eq!(layers.len(), 1);
    assert_eq!(layers[0].path, root.join("front.gtl"));
}

/// A file immediately under steps is not a step directory. Only EDA
/// data supplies component records and a UTF-8 signature precedes comments.
#[test]
fn odb_evidence_path_roles() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("odb.zip");
    zip_job(
        &path,
        &[
            ("steps/readme", b"not a job"),
            ("steps/a/eda/data", b"\xef\xbb\xbf# intro\nCMP\n"),
            ("steps/a/misc/data", b"nothing\n"),
            ("steps/a/layers/l/features", b" \n# comment\n; comment\n"),
        ],
    );
    let rows = reports(&path);
    let counts = message(&rows, "content-summary");
    assert!(counts.contains("component-records=1 "), "{counts}");
    assert!(counts.contains("feature-records=0 "), "{counts}");
    assert!(message(&rows, "summary").contains("steps=1 "));
}

/// A complete empty record inventory is different from an unreadable one.
#[test]
fn odb_evidence_no_records() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("odb.zip");
    zip_job(&path, &[("matrix/matrix", b"# blank\n ; ignored\n")]);
    let rows = reports(&path);
    assert!(message(&rows, "content-summary").contains("matrix-records=0 "));
    zip_job(&path, &[("matrix/matrix", b"\xff")]);
    let rows = reports(&path);
    message(&rows, "content-unreadable");
    assert!(rows.iter().all(|r| !r.code.ends_with("content-summary")));
}

/// Directory traversal must not report external files as package records.
#[cfg(unix)]
#[test]
fn odb_evidence_directory_link() {
    let dir = tempfile::tempdir().unwrap();
    let job = dir.path().join("odb");
    std::fs::create_dir_all(job.join("matrix")).unwrap();
    std::fs::write(job.join("matrix/matrix"), b"one").unwrap();
    let external = dir.path().join("external");
    std::fs::write(&external, b"outside").unwrap();
    std::os::unix::fs::symlink(external, job.join("features")).unwrap();
    let rows = reports(&job);
    assert!(message(&rows, "summary").contains("entries=1 "));
    assert!(message(&rows, "content-summary").contains("feature-records=0 "));
}

/// A link named like a payload is not a ZIP data file.
#[test]
fn odb_evidence_zip_link() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("odb.zip");
    let mut writer = zip::ZipWriter::new(std::fs::File::create(&path).unwrap());
    writer
        .add_symlink(
            "features",
            "other",
            zip::write::SimpleFileOptions::default(),
        )
        .unwrap();
    writer.finish().unwrap();
    let rows = reports(&path);
    assert!(message(&rows, "summary").contains("entries=0 "));
    assert_eq!(rows.len(), 2);
}

/// A name list supplies tree evidence only. Preserve the lightweight input.
#[test]
fn odb_evidence_list() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("odb.list");
    std::fs::write(
        &path,
        b"\r\nsteps/b/layers/l/\r\nmatrix\\matrix\r\nsteps/b/profile\n",
    )
    .unwrap();
    let rows = reports(&path);
    assert!(message(&rows, "summary").contains("entries=2 matrix=true steps=1 layer-files=0 "));
    assert_eq!(rows.len(), 2);
}
