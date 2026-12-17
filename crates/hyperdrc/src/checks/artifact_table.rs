//! Share delimiter detection and cell decoding with inspection reports.
//! BOM, placement and netlist checks read one physical line per record.
//! Quoted fields may contain separators and doubled quotes. This lightweight
//! reader leaves quote validation and multiline assembly to its caller.
//! Coordinates stay as text until the numeric checks parse them.

/// Decoded header cells and nonempty rows in source order.
pub(super) struct Table {
    /// Column identities in the order exported, including duplicates.
    pub(super) headers: Vec<Header>,
    /// One-based lines in the supplied text paired with trimmed, unescaped cells.
    /// For a converted workbook the lines refer to the generated table.
    pub(super) rows: Vec<(usize, Box<[String]>)>,
}

/// Keep standalone coordinate words before normalization removes separators.
pub(super) struct Header {
    /// Lowercase ASCII letters and digits used for aliases and duplicate detection.
    pub(super) key: Box<str>,
    /// A single named axis, if any. A combined X/Y label cannot establish either.
    axis: Option<char>,
}

impl Header {
    /// Preserve the axis in "Placement X" and compact forms such as "Ymm".
    fn parse(text: &str) -> Self {
        let key = normalize_header(text);
        let axis = match (
            super::has_ascii_token(text, &["x", "X"]),
            super::has_ascii_token(text, &["y", "Y"]),
        ) {
            (true, false) => Some('x'),
            (false, true) => Some('y'),
            (true, true) => None,
            (false, false) => {
                let mut chars = key.chars();
                let first = chars.next();
                match chars.as_str() {
                    "mm" | "cm" | "um" | "in" | "inch" | "inches" | "mil" | "mils"
                    | "coordinate" | "coord" => first.filter(|&c| c == 'x' || c == 'y'),
                    _ => None,
                }
            }
        };
        Self {
            key: key.into_boxed_str(),
            axis,
        }
    }
}

/// One separator convention applies to both header and data.
#[derive(Copy, Clone)]
pub(crate) enum TableDelimiter {
    /// Separate CSV fields, preserving empty cells.
    Comma,
    /// Keep leading and trailing empty fields in tabular exports.
    Tab,
    /// Allow commas inside semicolon-separated values.
    Semicolon,
    /// Collapse runs of ASCII spacing in a simple column listing.
    Whitespace,
}

/// Ignore blank lines and hash comments without renumbering later records.
/// Return no table without a header. A header alone produces an empty table
/// so callers can distinguish missing data from an absent table.
pub(super) fn parse_table(text: &str) -> Option<Table> {
    let mut lines = text.lines().enumerate().filter(|(_, line)| {
        let trimmed = line.trim_start();
        !trimmed.is_empty() && !trimmed.starts_with('#')
    });
    let (_, header) = lines.next()?;
    let delimiter = detect_table_delimiter(header);
    let headers = split_row(header, delimiter)
        .into_iter()
        .map(|header| Header::parse(&header))
        .collect();
    let rows = lines
        .filter_map(|(index, line)| {
            let row = split_row(line, delimiter);
            row.iter()
                .any(|cell| !cell.is_empty())
                .then(|| (index + 1, row.into_boxed_slice()))
        })
        .collect();
    Some(Table { headers, rows })
}

/// Try whole normalized aliases in the caller’s priority order, then
/// partial matches in file order. Require a distinct axis for single-letter
/// names so "Index" and "Layer" cannot supply placement coordinates.
pub(super) fn find_column(headers: &[Header], candidates: &[&str]) -> Option<usize> {
    let mut partial = None;
    for candidate in candidates {
        let key = normalize_header(candidate);
        if let Some(index) = headers.iter().position(|header| header.key.as_ref() == key) {
            return Some(index);
        }
        let limit = partial.unwrap_or(headers.len());
        if let Some(index) = headers[..limit]
            .iter()
            .position(|header| match key.as_str() {
                "x" => header.axis == Some('x'),
                "y" => header.axis == Some('y'),
                _ => header.key.contains(&key),
            })
        {
            partial = Some(index);
        }
    }
    partial
}

/// Treat an absent cell in a short row as empty for field validation.
/// The parser diagnostic separately reports the width mismatch.
pub(super) fn cell(row: &[String], column: usize) -> &str {
    row.get(column).map(String::as_str).unwrap_or("")
}

/// Prefer tabs, then commas, then semicolons outside quoted header fields.
/// Each quote toggles the state, so doubled quotes have no net effect.
pub(crate) fn detect_table_delimiter(header: &str) -> TableDelimiter {
    let mut delimiter = TableDelimiter::Whitespace;
    for field in header.split('"').step_by(2) {
        if field.contains('\t') {
            return TableDelimiter::Tab;
        }
        if field.contains(',') {
            delimiter = TableDelimiter::Comma;
        } else if matches!(delimiter, TableDelimiter::Whitespace) && field.contains(';') {
            delimiter = TableDelimiter::Semicolon;
        }
    }
    delimiter
}

/// Decode one record, trimming cell padding after splitting. Only the
/// whitespace fallback may discard separators at the ends of a line.
pub(crate) fn split_row(line: &str, delimiter: TableDelimiter) -> Vec<String> {
    let line = match delimiter {
        TableDelimiter::Whitespace => line.trim(),
        _ => line,
    };
    let mut cells = Vec::new();
    let mut current = String::new();
    let mut in_quotes = false;
    let mut chars = line.chars().peekable();

    while let Some(ch) = chars.next() {
        if ch == '"' {
            if in_quotes && chars.peek() == Some(&'"') {
                current.push('"');
                chars.next();
            } else {
                in_quotes = !in_quotes;
            }
        } else if delimiter.matches(ch) && !in_quotes {
            cells.push(current.trim().to_string());
            current.clear();
            if matches!(delimiter, TableDelimiter::Whitespace) {
                while chars.peek().is_some_and(|next| next.is_ascii_whitespace()) {
                    chars.next();
                }
            }
        } else {
            current.push(ch);
        }
    }
    cells.push(current.trim().to_string());

    cells
}

impl TableDelimiter {
    /// Test a single character outside quotes before collapsing any whitespace run.
    pub(crate) fn matches(self, ch: char) -> bool {
        match self {
            TableDelimiter::Comma => ch == ',',
            TableDelimiter::Tab => ch == '\t',
            TableDelimiter::Semicolon => ch == ';',
            TableDelimiter::Whitespace => ch.is_ascii_whitespace(),
        }
    }
}

/// Ignore punctuation, case and spacing so "Mid X" and "mid-x" share a key.
fn normalize_header(header: &str) -> String {
    header
        .trim_matches('"')
        .chars()
        .filter(|ch| ch.is_ascii_alphanumeric())
        .map(|ch| ch.to_ascii_lowercase())
        .collect()
}
