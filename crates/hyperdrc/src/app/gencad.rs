//! Count GenCAD declarations and compact fixture records without
//! interpreting placement, connectivity or route geometry. Retain the
//! UTF-8 file, one tokenized line and distinct names in memory. There
//! is no total file, identifier or time limit.

use super::handoff_warning;
use crate::report::Diagnostic;
use std::collections::BTreeSet;
use std::path::Path;

/// Publish counts only after reading the complete file. A malformed
/// declaration or section closer gets a one-based line instead of totals.
pub(super) fn diagnostics(path: &Path, source: &str) -> Vec<Diagnostic> {
    let text = match std::fs::read_to_string(path) {
        Ok(text) => text,
        Err(error) => {
            return vec![handoff_warning(
                source,
                "gencad-unreadable",
                None,
                format!("GenCAD handoff file could not be read: {error}"),
            )];
        }
    };
    let mut rows=vec![handoff_warning(source,"gencad-present",None,
        "GenCAD manufacturing/test handoff is present; HyperDRC records parser evidence but does not import full component, route, or fixture semantics yet".into())];
    match summarize(&text) {
        Err((line, why)) => rows.push(handoff_warning(
            source,
            "gencad-invalid-record",
            Some(line),
            format!("GenCAD totals unavailable: {why}"),
        )),
        Ok(summary) if summary.sections == 0 => rows.push(handoff_warning(
            source,
            "gencad-no-sections",
            None,
            "GenCAD handoff file contains no recognizable $SECTION headers".into(),
        )),
        Ok(summary) => rows.push(handoff_warning(
            source,
            "gencad-summary",
            None,
            summary.message(),
        )),
    }
    rows
}

/// Repeated declarations contribute to the record total even when
/// their decoded, case-sensitive identifiers coincide.
#[derive(Default)]
struct Group {
    /// Section openers for this role, including empty sections.
    sections: usize,
    /// Declarations plus compact rows before the first declaration.
    records: usize,
    /// Nonempty identifiers after removing quotes and decoding escapes.
    names: BTreeSet<String>,
}

/// Structural inventory. Section totals include unknown extensions.
#[derive(Default)]
struct Summary {
    /// All nonempty section openers.
    sections: usize,
    /// Board outline sections, regardless of their contents.
    boards: usize,
    /// Component reference declarations.
    components: Group,
    /// Part and package identifiers.
    parts: Group,
    /// Net and signal identifiers.
    signals: Group,
    /// Route and track sections.
    routes: usize,
    /// Route declarations and compact routing rows.
    route_records: usize,
    /// Fixture, probe and test-pin identifiers.
    tests: Group,
    /// Active data lines with at least two unquoted decimal tokens.
    coordinates: usize,
}

impl Summary {
    /// Associate each named section with its declaration commands and
    /// counters. Boards and routes have no distinct-name inventory.
    fn named_group(&mut self, section: &str) -> Option<(&mut Group, &'static [&'static str])> {
        match section {
            "COMPONENTS" | "COMPONENT" | "COMPS" | "COMP" => {
                Some((&mut self.components, &["COMPONENT", "COMP"]))
            }
            "PARTS" | "PART" | "PACKAGES" | "PACKAGE" => {
                Some((&mut self.parts, &["PART", "PACKAGE"]))
            }
            "SIGNALS" | "SIGNAL" | "NETS" | "NET" => Some((&mut self.signals, &["SIGNAL", "NET"])),
            "TEST" | "TESTS" | "TESTPINS" | "TESTPOINTS" | "PROBES" | "FIXTURE" | "FIXTURES" => {
                Some((
                    &mut self.tests,
                    &["TESTPIN", "TESTPOINT", "PROBE", "FIXTURE"],
                ))
            }
            _ => None,
        }
    }

    /// Preserve the diagnostic keys used by package report consumers.
    fn message(&self) -> String {
        format!(
            "GenCAD parser evidence: sections={}, board={}, components={}, parts={}, signals={}, routes={}, test={}, \
             component-records={}, part-records={}, signal-records={}, route-records={}, testpoint-records={}, \
             unique-components={}, unique-parts={}, unique-signals={}, unique-testpoints={}, coordinate-like-records={}; \
             review against Gerber/drill/BOM sidecars until full GenCAD import is implemented",
            self.sections,
            self.boards,
            self.components.sections,
            self.parts.sections,
            self.signals.sections,
            self.routes,
            self.tests.sections,
            self.components.records,
            self.parts.records,
            self.signals.records,
            self.route_records,
            self.tests.records,
            self.components.names.len(),
            self.parts.names.len(),
            self.signals.names.len(),
            self.tests.names.len(),
            self.coordinates
        )
    }
}

/// A quoted name can spell a keyword or contain literal separators.
struct Field {
    /// Unquoted spelling or decoded quoted content.
    value: String,
    /// Exclude quoted text from command and decimal recognition.
    quoted: bool,
}

/// Decode a single physical line. Whitespace and commas separate
/// fields. A semicolon or a hash at the start of a field introduces
/// a comment. A hash inside a net name stays part of that name.
/// A COMMENT record can contain free text with unbalanced quotes.
fn fields(line: &str) -> Result<Vec<Field>, &'static str> {
    let mut chars = line.char_indices().peekable();
    let mut fields = Vec::new();
    let separator = |ch: char| ch.is_whitespace() || matches!(ch, ',' | ';');
    while let Some((start, ch)) = chars.next() {
        if matches!(ch, ';' | '#') {
            break;
        }
        if separator(ch) {
            continue;
        }
        let quoted = ch == '"';
        let value = if quoted {
            let value =
                crate::sexp::read_string(&mut chars).map_err(|_| "unfinished quoted field")?;
            if chars.peek().is_some_and(|&(_, c)| !separator(c)) {
                return Err("missing field separator after closing quote");
            }
            value
        } else {
            while let Some(&(_, c)) = chars.peek() {
                if separator(c) {
                    break;
                }
                if c == '"' {
                    return Err("unexpected quote inside a field");
                }
                chars.next();
            }
            line[start..chars.peek().map_or(line.len(), |&(i, _)| i)].to_owned()
        };
        if fields.is_empty() && !quoted && value.eq_ignore_ascii_case("COMMENT") {
            break;
        }
        fields.push(Field { value, quoted });
    }
    Ok(fields)
}

/// Recognize a signed decimal with an optional signed decimal exponent.
/// Exponent length is unrestricted. No scalar or power of ten is built.
fn decimal(token: &str) -> bool {
    let unsigned = token.strip_prefix(['+', '-']).unwrap_or(token);
    let digits = |s: &str| s.bytes().all(|c| c.is_ascii_digit());
    let mantissa = if let Some((m, e)) = unsigned.split_once(['e', 'E']) {
        let e = e.strip_prefix(['+', '-']).unwrap_or(e);
        if e.is_empty() || !digits(e) {
            return false;
        }
        m
    } else {
        unsigned
    };
    let (a, b) = mantissa.split_once('.').unwrap_or((mantissa, ""));
    !(a.is_empty() && b.is_empty()) && digits(a) && digits(b)
}

/// Track one active section. A new opener, bare $END or EOF can end
/// a compact section. An explicit named closer must match its opener.
/// In a keyword block count declarations only. Child records such as
/// PLACE, NODE and VIA still contribute to numeric line evidence.
fn summarize(text: &str) -> Result<Summary, (usize, &'static str)> {
    let mut summary = Summary::default();
    let mut section = String::new();
    let mut block = false;
    let mut routing = false;
    for (index, line) in text.trim_start_matches('\u{feff}').lines().enumerate() {
        let number = index + 1;
        let line = line.trim();
        if let Some(rest) = line.strip_prefix('$') {
            let name = rest
                .split(|c: char| c.is_whitespace() || matches!(c, ',' | ';' | '#'))
                .next()
                .unwrap_or_default()
                .to_ascii_uppercase();
            if let Some(end) = name.strip_prefix("END") {
                if !end.is_empty() && end != section {
                    return Err((number, "section closer does not match the active section"));
                }
                section.clear();
                continue;
            }
            if name.is_empty() {
                return Err((number, "empty section header"));
            }
            section = name;
            block = false;
            summary.sections += 1;
            routing = matches!(section.as_str(), "ROUTES" | "ROUTE" | "TRACKS" | "TRACK");
            if routing {
                summary.routes += 1;
            } else if section == "BOARD" {
                summary.boards += 1;
            } else if let Some((group, _)) = summary.named_group(&section) {
                group.sections += 1;
            }
            continue;
        }
        if section.is_empty() {
            continue;
        }
        let row = fields(line).map_err(|why| (number, why))?;
        let Some(first) = row.first() else { continue };
        let key = if first.quoted {
            String::new()
        } else {
            first.value.to_ascii_uppercase()
        };
        if matches!(
            key.as_str(),
            "USER" | "UNITS" | "UNIT" | "VERSION" | "GENERATED"
        ) {
            continue;
        }
        if row
            .iter()
            .filter(|f| !f.quoted && decimal(&f.value))
            .take(2)
            .count()
            == 2
        {
            summary.coordinates += 1;
        }
        if routing {
            if key == "ROUTE" {
                block = true;
            } else if block {
                continue;
            }
            summary.route_records += 1;
            continue;
        }
        let Some((group, commands)) = summary.named_group(&section) else {
            continue;
        };
        let keyword = commands.contains(&key.as_str());
        if block && !keyword {
            continue;
        }
        block |= keyword;
        let name = row
            .into_iter()
            .nth(usize::from(keyword))
            .filter(|field| !field.value.trim().is_empty())
            .ok_or((number, "missing record identifier"))?;
        group.records += 1;
        group.names.insert(name.value);
    }
    Ok(summary)
}
