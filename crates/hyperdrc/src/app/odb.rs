//! ODB++ handoff evidence for review. Count regular files, name hints
//! and noncomment text lines. These observations establish no geometry,
//! stackup, connectivity or format conformance.
//!
//! Inspect one file at a time. The text limit applies per selected file.
//! Directory walks, TAR and gzip traversal, ZIP metadata, distinct step
//! paths and retained warnings have no package-wide budget.

use std::collections::BTreeSet;
use std::fs::{self, File};
use std::io::{self, BufRead, BufReader, Read};
use std::path::Path;

use super::handoff_warning;
use crate::report::Diagnostic;
use anyhow::{Context, Result};

/// Maximum prefix used for text evidence. Read one more byte to
/// distinguish truncation from a final line ending exactly at the limit.
const TEXT_LIMIT: usize = 64 * 1024;

/// Emit tree evidence only after a successful walk. Distinguish a
/// complete count, a qualified subtotal and a list with no payloads.
/// Report each affected path in deterministic order.
pub(super) fn diagnostics(path: &Path, source: &str, extension: &str) -> Vec<Diagnostic> {
    let warning = |code, message| handoff_warning(source, code, None, message);
    let mut rows = vec![warning(
        "odb-package",
        "ODB++ manufacturing handoff selected for provenance review only.".into(),
    )];
    let mut inventory = Inventory::default();
    if let Err(error) = inventory.inspect(path, extension) {
        rows.push(warning(
            "odb-unreadable",
            format!("ODB++ package tree could not be inspected: {error:#}"),
        ));
        return rows;
    }
    rows.push(warning("odb-summary", inventory.tree.summary()));
    let partial = !inventory.issues.is_empty();
    inventory.issues.sort();
    for (_, code, message) in inventory.issues {
        rows.push(warning(code, message));
    }
    if inventory.selected {
        let code = if partial {
            "odb-content-partial"
        } else {
            "odb-content-summary"
        };
        rows.push(warning(code, inventory.lines.summary(partial)));
    }
    rows
}

/// File occurrences exposed by the input reader. ZIP uses the names
/// indexed by the ZIP library. TAR counts repeated regular entries.
#[derive(Default)]
struct Tree {
    /// Number of files or nonempty file names in a supplied list.
    files: u64,
    /// Whether any path ends with the two components matrix/matrix.
    matrix: bool,
    /// Distinct case-sensitive paths through a step's directory name.
    steps: BTreeSet<String>,
    /// Files beneath a layers component at any depth.
    layers: u64,
    /// Files with the basename features.
    features: u64,
    /// Files with the basename profile.
    profiles: u64,
    /// Files with netlist, net or nets path hints.
    netlists: u64,
    /// Files with component, EDA or BOM path hints.
    components: u64,
    /// Files with drill, tools or holes in the path.
    drills: u64,
}

impl Tree {
    /// Fold ASCII case only for matching. Retain the job prefix and step
    /// spelling for identity. A step must itself contain a file.
    fn record(&mut self, name: &str, lower: &str) {
        self.files += 1;
        self.matrix |= lower == "matrix/matrix" || lower.ends_with("/matrix/matrix");
        // ASCII folding preserves the byte positions in the supplied spelling.
        let rest = lower
            .strip_prefix("steps/")
            .or_else(|| lower.split_once("/steps/").map(|(_, suffix)| suffix));
        if let Some((step, child)) = rest.and_then(|path| path.split_once('/'))
            && !step.is_empty()
            && !child.is_empty()
        {
            self.steps
                .insert(name[..name.len() - child.len() - 1].to_owned());
        }
        let leaf = lower.rsplit('/').next().unwrap_or_default();
        self.layers += u64::from(lower.starts_with("layers/") || lower.contains("/layers/"));
        self.features += u64::from(leaf == "features");
        self.profiles += u64::from(leaf == "profile");
        self.netlists += u64::from(
            lower.contains("netlist")
                || lower.contains("/nets")
                || lower.starts_with("nets")
                || lower.contains("/net/")
                || lower.starts_with("net/"),
        );
        self.components += u64::from(
            lower.contains("component")
                || lower.contains("/eda/")
                || lower.starts_with("eda/")
                || lower.contains("/bom")
                || lower.starts_with("bom"),
        );
        self.drills += u64::from(
            lower.contains("drill") || lower.contains("tools") || lower.contains("holes"),
        );
    }

    /// Keep the report's path counters distinct from text line counts.
    fn summary(&self) -> String {
        format!(
            "ODB++ file evidence: entries={} matrix={} steps={} layer-files={} feature-files={} \
            profile-files={} netlist-like={} component-like={} drill-tool-like={}. Names are hints only.",
            self.files,
            self.matrix,
            self.steps.len(),
            self.layers,
            self.features,
            self.profiles,
            self.netlists,
            self.components,
            self.drills
        )
    }
}

/// Counts of nonblank lines after whitespace and comment filtering.
/// A record here is a physical line, without semantic field validation.
/// Each file contributes at most TEXT_LIMIT lines. A u128 sum can
/// accommodate that contribution for every file in a u64 inventory.
#[derive(Default)]
struct Lines {
    /// Lines from matrix/matrix.
    matrix: u128,
    /// Lines from files named features.
    features: u128,
    /// Lines from files named profile.
    profiles: u128,
    /// Lines from files named netlist.
    netlists: u128,
    /// Lines from eda/data, including non-component EDA records.
    components: u128,
    /// Lines from files named tools.
    drills: u128,
}

impl Lines {
    /// Select one text family by basename or paired path components.
    /// In particular an unrelated data file supplies no EDA evidence.
    fn counter(&mut self, lower: &str) -> Option<&mut u128> {
        let mut parts = lower.rsplit('/');
        match parts.next()? {
            "matrix" if parts.next() == Some("matrix") => Some(&mut self.matrix),
            "features" => Some(&mut self.features),
            "profile" => Some(&mut self.profiles),
            "netlist" => Some(&mut self.netlists),
            "data" if parts.next() == Some("eda") => Some(&mut self.components),
            "tools" => Some(&mut self.drills),
            _ => None,
        }
    }

    /// Qualify incomplete counts even when all available totals are zero.
    fn summary(&self, partial: bool) -> String {
        let scope = if partial { "partial" } else { "complete" };
        format!(
            "ODB++ {scope} text line counts: matrix-records={} feature-records={} profile-records={} \
            netlist-records={} component-records={} drill-tool-records={}. EDA lines include other record kinds.",
            self.matrix, self.features, self.profiles, self.netlists, self.components, self.drills
        )
    }
}

/// Accumulate one package. Tree failure discards the working inventory.
/// Individual text failures leave other readable files available.
#[derive(Default)]
struct Inventory {
    /// Path evidence independent of text decoding.
    tree: Tree,
    /// Counts from available, complete text lines.
    lines: Lines,
    /// Whether the job contained any files selected for a text read.
    selected: bool,
    /// Affected path, warning code and diagnostic text for each problem.
    issues: Vec<(String, &'static str, String)>,
}

impl Inventory {
    /// Dispatch by container. For gzip, drain the decoder after the TAR
    /// end marker to check the final trailer. The fallback is a UTF-8
    /// list of names only, with blank lines and directory markers omitted.
    fn inspect(&mut self, path: &Path, extension: &str) -> Result<()> {
        if path.is_dir() {
            return self.directory(path);
        }
        let file = File::open(path)?;
        match extension {
            "zip" => self.zip(file),
            "tar" => self.tar(file),
            "tgz" | "gz" => {
                let mut stream = flate2::read::MultiGzDecoder::new(file);
                self.tar(&mut stream)?;
                io::copy(&mut stream, &mut io::sink())?;
                Ok(())
            }
            _ => {
                for line in BufReader::new(file).lines() {
                    let name = line?.replace('\\', "/");
                    if name.trim().is_empty() || name.ends_with('/') {
                        continue;
                    }
                    self.tree.record(&name, &name.to_ascii_lowercase());
                }
                Ok(())
            }
        }
    }

    /// Traverse without following child links or recursing on the call
    /// stack. Reject undecodable paths instead of merging lossy names.
    fn directory(&mut self, root: &Path) -> Result<()> {
        let mut pending = vec![root.to_owned()];
        while let Some(dir) = pending.pop() {
            for entry in fs::read_dir(&dir).with_context(|| format!("reading {}", dir.display()))? {
                let entry = entry?;
                let kind = entry.file_type()?;
                let path = entry.path();
                if kind.is_dir() {
                    pending.push(path);
                } else if kind.is_file() {
                    let name = path
                        .strip_prefix(root)?
                        .to_str()
                        .context("non-UTF-8 job path")?;
                    self.file(name, || prefix(File::open(&path)?));
                }
            }
        }
        Ok(())
    }

    /// Inspect metadata first so only selected regular entries require
    /// decompression. Keep the file count even if a selected read fails.
    fn zip(&mut self, file: File) -> Result<()> {
        let mut archive = zip::ZipArchive::new(file)?;
        for index in 0..archive.len() {
            let entry = archive.by_index_raw(index)?;
            if !entry.is_file() {
                continue;
            }
            let name = entry.name().to_owned();
            drop(entry);
            self.file(&name, || prefix(archive.by_index(index)?));
        }
        Ok(())
    }

    /// Visit regular TAR members in stream order. Advancing to the
    /// next header consumes any remaining payload or propagates failure.
    fn tar(&mut self, reader: impl Read) -> Result<()> {
        let mut archive = tar::Archive::new(reader);
        for entry in archive.entries()? {
            let entry = entry?;
            if !entry.header().entry_type().is_file() {
                continue;
            }
            let name = entry.path_bytes().into_owned();
            self.file(std::str::from_utf8(&name)?, || prefix(entry));
        }
        Ok(())
    }

    /// Read selected files lazily. Keep original paths in warnings. Count only newline-terminated records
    /// in a truncated prefix, dropping any split UTF-8 sequence in its last
    /// fragment. Invalid UTF-8 in retained lines excludes the file.
    fn file(&mut self, name: &str, read: impl FnOnce() -> Result<Vec<u8>>) {
        let normalized = name.replace('\\', "/");
        let path = normalized.trim_matches('/');
        let lower = path.to_ascii_lowercase();
        self.tree.record(path, &lower);
        let Some(counter) = self.lines.counter(&lower) else {
            return;
        };
        self.selected = true;
        let result = read().and_then(|mut bytes| {
            if bytes.len() > TEXT_LIMIT {
                self.issues.push((
                    name.to_owned(),
                    "odb-content-truncated",
                    format!(
                        "ODB++ {name} exceeds {TEXT_LIMIT} bytes. \
                         Only complete lines within the prefix contribute."
                    ),
                ));
                let end = bytes[..TEXT_LIMIT]
                    .iter()
                    .rposition(|&b| b == b'\n')
                    .map_or(0, |index| index + 1);
                bytes.truncate(end);
            }
            let text = std::str::from_utf8(&bytes)?;
            let text = text.strip_prefix('\u{feff}').unwrap_or(text);
            *counter += text
                .lines()
                .map(str::trim)
                .filter(|line| !line.is_empty() && !line.starts_with(['#', ';']))
                .count() as u128;
            Ok(())
        });
        if let Err(error) = result {
            self.issues.push((
                name.to_owned(),
                "odb-content-unreadable",
                format!("ODB++ could not count lines in {name}: {error:#}"),
            ));
        }
    }
}

/// Retain at most the text budget and a single lookahead byte per file.
/// A failed read discards that file's prefix.
fn prefix(reader: impl Read) -> Result<Vec<u8>> {
    let mut bytes = Vec::new();
    reader
        .take((TEXT_LIMIT + 1) as u64)
        .read_to_end(&mut bytes)?;
    Ok(bytes)
}
