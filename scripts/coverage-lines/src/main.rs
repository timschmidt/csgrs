//! Summarize LLVM line counts in one crate's src tree. Exclude test-only
//! modules and functions by Rust syntax span. Source without a mapping has no
//! execution count. This tool does not measure documentation or branch coverage.
use std::{
    collections::{BTreeMap, BTreeSet},
    env, fs,
    io::{self, BufRead},
    path::{Path, PathBuf},
};

use syn::{punctuated::Punctuated, spanned::Spanned, visit::Visit, Attribute, Meta, Token};

/// Truth of a cfg condition outside test builds. Feature and target predicates
/// remain unknown. Only a proved false predicate permits removing source lines.
fn non_test_cfg(meta: &Meta) -> Option<bool> {
    if meta.path().is_ident("test") {
        return matches!(meta, Meta::Path(_)).then_some(false);
    }
    let Meta::List(list) = meta else { return None };
    let children = list
        .parse_args_with(Punctuated::<Meta, Token![,]>::parse_terminated)
        .ok()?;
    if list.path.is_ident("not") && children.len() == 1 {
        return non_test_cfg(&children[0]).map(|value| !value);
    }
    let all = list.path.is_ident("all");
    if !all && !list.path.is_ident("any") {
        return None;
    }
    let mut result = Some(all);
    for child in children {
        match non_test_cfg(&child) {
            Some(value) if value != all => return Some(value),
            None => result = None,
            _ => {},
        }
    }
    result
}

/// True for a Rust test function or an item proved absent outside cfg(test).
fn test_only(attributes: &[Attribute]) -> bool {
    attributes.iter().any(|attr| {
        attr.path().is_ident("test")
            || (attr.path().is_ident("cfg")
                && attr
                    .parse_args::<Meta>()
                    .is_ok_and(|m| non_test_cfg(&m) == Some(false)))
    })
}

/// Locate test definitions without dropping neighboring production statements,
/// even when both share a physical line. Unknown cfg expressions stay counted.
struct TestLines<'a> {
    /// Original source split at newlines for checking text outside the AST span.
    source: Vec<&'a str>,
    /// True only for lines wholly contained in a recognized test definition.
    excluded: Vec<bool>,
}

impl TestLines<'_> {
    /// Mark complete physical lines inside the span, including its boundaries
    /// when surrounding text contains only whitespace.
    fn mark(&mut self, span: proc_macro2::Span) {
        let (start, end) = (span.start(), span.end());
        for number in start.line..=end.line {
            let text = self.source[number - 1];
            if number == start.line
                && text.chars().take(start.column).any(|c| !c.is_whitespace())
            {
                continue;
            }
            if number == end.line && text.chars().skip(end.column).any(|c| !c.is_whitespace())
            {
                continue;
            }
            self.excluded[number - 1] = true;
        }
    }
}

impl<'ast> Visit<'ast> for TestLines<'_> {
    /// Exclude a test-only module as one span, or search its nested items.
    fn visit_item_mod(&mut self, item: &'ast syn::ItemMod) {
        if test_only(&item.attrs) {
            self.mark(item.span());
        } else {
            syn::visit::visit_item_mod(self, item);
        }
    }

    /// Exclude a test function or search its body for nested definitions.
    fn visit_item_fn(&mut self, item: &'ast syn::ItemFn) {
        if test_only(&item.attrs) {
            self.mark(item.span());
        } else {
            syn::visit::visit_item_fn(self, item);
        }
    }
}

/// One entry per physical line, absent for unmapped lines or excluded definitions.
struct FileCounts {
    /// Captured hit flags keyed by one-based line number, merged across listings.
    mapped: BTreeMap<usize, bool>,
    /// Test-only spans identified in this source file.
    excluded: Vec<bool>,
}

impl FileCounts {
    /// Parse a source file once. A syntax or read error invalidates the report.
    fn read(path: &Path) -> Result<Self, Box<dyn std::error::Error>> {
        let text = fs::read_to_string(path)?;
        // syn strips a leading BOM before assigning span columns.
        let text = text.strip_prefix('\u{feff}').unwrap_or(&text);
        let syntax = syn::parse_file(text).map_err(|e| format!("{}: {e}", path.display()))?;
        let source: Vec<_> = text.lines().collect();
        let mut tests = TestLines {
            excluded: vec![false; source.len()],
            source,
        };
        if test_only(&syntax.attrs) {
            tests.excluded.fill(true);
        } else {
            tests.visit_file(&syntax);
        }
        Ok(Self {
            mapped: BTreeMap::new(),
            excluded: tests.excluded,
        })
    }
}

/// Read the source-only make targets rustc emits after the dependency rules.
/// Resolve escaped spaces and relative paths against the workspace root.
/// Canonical names unite ordinary library configurations and LLVM path aliases.
/// An unresolved dependency keeps its spelling so a matching listing still
/// reports a source read failure.
fn library_sources(workspace: &Path, deps: &str) -> BTreeSet<PathBuf> {
    deps.lines()
        .filter_map(|line| {
            let name = line.strip_suffix(':')?;
            if !name.ends_with(".rs") {
                return None;
            }
            let path = workspace.join(name.replace("\\ ", " "));
            Some(path.canonicalize().unwrap_or(path))
        })
        .collect()
}

/// LLVM's named LCOV records or its human-readable annotated source listing.
enum Listing {
    /// Per-object export with SF source paths and DA line/count pairs.
    Lcov,
    /// Absolute file headings followed by line, count and text columns.
    Annotated,
}

impl Listing {
    /// Both formats accept unsigned decimal counts that fit in `u64`.
    /// Only annotated text can abbreviate a positive count as a decimal
    /// followed by a scale suffix. Reject signs and exponents before
    /// checking that the displayed coefficient parses as finite and
    /// positive in binary64. The original count cannot be recovered.
    fn executed(&self, count: &str) -> Result<bool, Box<dyn std::error::Error>> {
        let digits = |s: &str| !s.is_empty() && s.bytes().all(|b| b.is_ascii_digit());
        if digits(count) {
            if let Ok(value) = count.parse::<u64>() {
                return Ok(value != 0);
            }
        } else if matches!(self, Self::Annotated) {
            if let Some(number) = count.strip_suffix(['k', 'M', 'G', 'T', 'P', 'E']) {
                let valid = match number.split_once('.') {
                    Some((whole, fraction)) => digits(whole) && digits(fraction),
                    None => digits(number),
                };
                if valid && number.parse::<f64>().is_ok_and(|n| n.is_finite() && n > 0.0) {
                    return Ok(true);
                }
            }
        }
        Err(format!("invalid LLVM execution count: {count}").into())
    }

    /// Return a new source section even if it lies outside the eligible crate.
    fn source<'line>(&self, line: &'line str) -> Option<&'line Path> {
        match self {
            Self::Lcov => line.strip_prefix("SF:").map(Path::new),
            Self::Annotated => line
                .strip_suffix(':')
                .map(Path::new)
                .filter(|p| p.is_absolute()),
        }
    }

    /// Extract a mapped line and its hit flag. Blank count columns and
    /// unrelated record types carry no measurement. Invalid counts and
    /// mapped line numbers outside the host index range fail the report.
    fn measurement(
        &self,
        line: &str,
    ) -> Result<Option<(usize, bool)>, Box<dyn std::error::Error>> {
        match self {
            Self::Lcov => {
                let Some(record) = line.strip_prefix("DA:") else {
                    return Ok(None);
                };
                let (number, count) =
                    record.split_once(',').ok_or("missing LCOV line count")?;
                let count = count
                    .split_once(',')
                    .map_or(count, |(count, _checksum)| count);
                Ok(Some((number.parse()?, self.executed(count)?)))
            },
            Self::Annotated => {
                let mut fields = line.splitn(3, '|');
                let number = fields.next().unwrap_or_default().trim();
                let Some(count) = fields.next().map(str::trim).filter(|n| !n.is_empty())
                else {
                    return Ok(None);
                };
                // Ignore annotations without a numeric line column. Once a
                // line starts with a signed or unsigned number, parse errors
                // must invalidate the report instead of dropping a miss.
                let digits = number.strip_prefix(['+', '-']).unwrap_or(number);
                if !digits.starts_with(|c: char| c.is_ascii_digit()) {
                    return Ok(None);
                }
                let number = number
                    .parse::<usize>()
                    .map_err(|_| format!("invalid source line: {line}"))?;
                if fields.next().is_none() {
                    return Err(format!("invalid annotated source line: {line}").into());
                }
                Ok(Some((number, self.executed(count)?)))
            },
        }
    }
}

/// Union hits by physical source path and line. Foreign sections and
/// test-only lines do not enter the denominator. Resolve absolute names
/// before testing crate membership. Ignore relative section names.
/// Out-of-range lines in eligible files fail. In-range numbers alone
/// cannot establish that the listing and sources share a revision.
fn summarize(
    crate_dir: &Path,
    library: &BTreeSet<PathBuf>,
    input: impl BufRead,
    listing: Listing,
) -> Result<BTreeMap<PathBuf, FileCounts>, Box<dyn std::error::Error>> {
    let mut files = BTreeMap::new();
    let mut current: Option<&mut FileCounts> = None;
    for line in input.lines() {
        let line = line?;
        if let Some(path) = listing.source(&line) {
            current = None;
            if !path.is_absolute() {
                continue;
            }
            let canonical = path.canonicalize().unwrap_or_else(|_| path.to_owned());
            let Ok(relative) = canonical.strip_prefix(crate_dir) else {
                continue;
            };
            if relative.starts_with("src") && library.contains(&canonical) {
                current = Some(match files.entry(relative.to_owned()) {
                    std::collections::btree_map::Entry::Occupied(e) => e.into_mut(),
                    std::collections::btree_map::Entry::Vacant(e) => {
                        e.insert(FileCounts::read(&canonical)?)
                    },
                });
            }
            continue;
        }
        let Some(file) = current.as_deref_mut() else {
            continue;
        };
        if matches!(listing, Listing::Lcov) && line == "end_of_record" {
            current = None;
            continue;
        }
        let Some((number, hit)) = listing.measurement(&line)? else {
            continue;
        };
        if number == 0 || number > file.excluded.len() {
            return Err(format!("invalid source line: {line}").into());
        }
        if !file.excluded[number - 1] {
            *file.mapped.entry(number).or_default() |= hit;
        }
    }
    Ok(files)
}

/// Read stdin as annotated text, or as an LLVM export with `--lcov`. The
/// positional arguments select the crate, workspace, combined rustc depfile
/// and optional minimum percentage. Print per-file and aggregate counts,
/// then fail on an empty denominator or a binary64 percentage below
/// the minimum. The comparison precedes rounding for display.
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = env::args().skip(1).peekable();
    let listing = if args.next_if(|arg| arg == "--lcov").is_some() {
        Listing::Lcov
    } else {
        Listing::Annotated
    };
    let crate_dir = fs::canonicalize(args.next().ok_or("expected crate directory")?)?;
    let workspace = fs::canonicalize(args.next().ok_or("expected Cargo workspace root")?)?;
    let deps = fs::read_to_string(args.next().ok_or("expected rustc library depfile")?)?;
    let library = library_sources(&workspace, &deps);
    if !library.contains(&crate_dir.join("src/lib.rs").canonicalize()?) {
        return Err("ordinary library depfile does not contain this crate root".into());
    }
    let threshold = args.next().map(|arg| arg.parse::<f64>()).transpose()?;
    if args.next().is_some() || threshold.is_some_and(|n| !(0.0..=100.0).contains(&n)) {
        return Err("expected an optional percentage in [0,100]".into());
    }
    let files = summarize(&crate_dir, &library, io::stdin().lock(), listing)?;
    println!(
        "{:<52} {:>8} {:>8} {:>8} {:>9}",
        "Source", "Lines", "Hit", "Missed", "Coverage"
    );
    let (mut total, mut hits) = (0, 0);
    for (path, file) in files {
        let count = file.mapped.len();
        if count > 0 {
            let hit = file.mapped.values().filter(|&&hit| hit).count();
            println!(
                "{:<52} {count:8} {hit:8} {:8} {:8.2}%",
                path.display(),
                count - hit,
                100.0 * hit as f64 / count as f64
            );
            total += count;
            hits += hit;
        }
    }
    if total == 0 {
        return Err("no mapped executable source lines in coverage report".into());
    }
    let percent = 100.0 * hits as f64 / total as f64;
    println!(
        "{:<52} {total:8} {hits:8} {:8} {percent:8.2}%",
        "TOTAL",
        total - hits
    );
    if let Some(minimum) = threshold {
        if percent < minimum {
            return Err(format!(
                "production line coverage {percent:.4}% is below required {minimum:.4}%"
            )
            .into());
        }
    }
    Ok(())
}
