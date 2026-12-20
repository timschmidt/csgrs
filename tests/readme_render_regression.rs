//! Decode the README catalog and optionally compare a fresh rendering byte for byte.
//! Neither check establishes geometric fidelity. The expensive comparison invokes
//! Cargo and renders into a temporary directory owned by the test.

#![cfg(all(
    feature = "curve",
    feature = "image-io",
    feature = "truetype-text",
    feature = "metaballs",
    feature = "sdf",
    feature = "offset"
))]

use std::collections::BTreeSet;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

#[test]
/// Require a nonempty set of references and a decodable 768-square PNG for each.
/// Every catalog image includes both a visible drawing and transparent background.
fn readme_referenced_png_baselines_exist() {
    let repo = repo_root();
    let referenced = readme_png_references(&repo);

    assert!(
        !referenced.is_empty(),
        "README should reference checked-in docs/*.png images"
    );

    let missing = referenced
        .iter()
        .filter(|name| !repo.join("docs").join(name).exists())
        .cloned()
        .collect::<Vec<_>>();

    assert!(
        missing.is_empty(),
        "README references PNGs missing from docs/: {missing:#?}"
    );

    for name in referenced {
        let bytes = fs::read(repo.join("docs").join(&name))
            .unwrap_or_else(|err| panic!("read {name}: {err}"));
        let image = image::load_from_memory_with_format(&bytes, image::ImageFormat::Png)
            .unwrap_or_else(|err| panic!("decode {name}: {err}"))
            .into_rgba8();
        assert_eq!(image.dimensions(), (768, 768), "canvas size of {name}");
        assert!(
            image.pixels().any(|p| p[3] != 0),
            "invisible drawing in {name}"
        );
        assert!(
            image.pixels().any(|p| p[3] == 0),
            "no transparent background in {name}"
        );
    }
}

#[test]
#[ignore = "expensive byte-for-byte README render regression; run with `cargo test --all-features --test readme_render_regression -- --ignored`"]
/// Runs the renderer in a fresh output directory, then compares every generated PNG byte-for-byte.
/// Requires all referenced names to be generated and every generated name to have a baseline;
/// unrelated extra baseline files are allowed. Does not decode images or verify geometry.
/// Run with default features plus the complete renderer set. Ignore an inherited
/// text-only override. Check cleanup on success and rely on drop during unwinding.
/// The child process has no timeout.
fn generated_readme_pngs_match_checked_in_baselines() {
    let repo = repo_root();
    let output = tempfile::tempdir().expect("create README render regression directory");
    let output_dir = output.path();

    let status = Command::new(std::env::var("CARGO").unwrap_or_else(|_| "cargo".to_owned()))
        .current_dir(&repo)
        .args([
            "run",
            "--quiet",
            "--locked",
            "--example",
            "readme_renders",
            "--features",
            "curve,image-io,truetype-text,hershey-text,metaballs,sdf,offset",
        ])
        .env_remove("README_RENDER_TEXT_ONLY")
        .env("README_RENDER_OUTPUT_DIR", output_dir)
        .status()
        .expect("run readme_renders example");

    assert!(
        status.success(),
        "readme_renders example failed with status {status}"
    );

    let generated = png_names_in(output_dir);
    assert!(
        !generated.is_empty(),
        "readme_renders did not generate any PNGs in {}",
        output_dir.display()
    );

    let referenced = readme_png_references(&repo);
    let missing_generated = referenced.difference(&generated).cloned().collect::<Vec<_>>();
    assert!(
        missing_generated.is_empty(),
        "README references PNGs that readme_renders did not generate: {missing_generated:#?}"
    );

    let missing_baselines = generated
        .iter()
        .filter(|name| !repo.join("docs").join(name).exists())
        .cloned()
        .collect::<Vec<_>>();
    assert!(
        missing_baselines.is_empty(),
        "readme_renders generated PNGs missing checked-in docs baselines: {missing_baselines:#?}"
    );

    let changed = generated
        .iter()
        .filter_map(|name| {
            let baseline_path = repo.join("docs").join(name);
            let generated_path = output_dir.join(name);
            let baseline = fs::read(&baseline_path).expect("read baseline README PNG");
            let generated = fs::read(&generated_path).expect("read generated README PNG");
            (baseline != generated).then(|| {
                format!(
                    "{name}: baseline={} bytes, generated={} bytes",
                    baseline.len(),
                    generated.len()
                )
            })
        })
        .collect::<Vec<_>>();

    assert!(
        changed.is_empty(),
        "generated README PNGs differ from checked-in baselines:\n{}",
        changed.join("\n")
    );
    output
        .close()
        .expect("remove README render regression directory");
}

/// Uses the compile-time package manifest directory as the repository root.
fn repo_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
}

/// Collects immediate entry names with exactly lowercase `png` extensions in sorted order.
/// Does not require regular files; lossy Unicode conversion can merge distinct names.
/// Directory/entry errors panic.
fn png_names_in(dir: &Path) -> BTreeSet<String> {
    fs::read_dir(dir)
        .unwrap_or_else(|err| panic!("read PNG directory {}: {err}", dir.display()))
        .map(|entry| entry.expect("read PNG directory entry").path())
        .filter(|path| path.extension().is_some_and(|extension| extension == "png"))
        .map(|path| {
            path.file_name()
                .expect("PNG path has file name")
                .to_string_lossy()
                .into_owned()
        })
        .collect()
}

/// Scans each README line for `docs/` tokens ending in `.png` before selected delimiters.
/// Deduplicates lexically; this is not Markdown/HTML parsing, URL decoding or path validation.
/// Reading/UTF-8 errors panic; references in prose or code are also considered.
fn readme_png_references(repo: &Path) -> BTreeSet<String> {
    let readme = fs::read_to_string(repo.join("readme.md")).expect("read readme.md");
    let mut references = BTreeSet::new();

    for line in readme.lines() {
        let mut rest = line;
        while let Some(start) = rest.find("docs/") {
            let tail = &rest[start + "docs/".len()..];
            let end = tail
                .find(['"', '\'', ')', '>', '<', ' ', '\t'])
                .unwrap_or(tail.len());
            let name = &tail[..end];
            if name.ends_with(".png") {
                references.insert(name.to_owned());
            }
            rest = &tail[end..];
        }
    }

    references
}
