//! Project a JSON sidecar into the same physical rows as a workbook.
//!
//! Preserve numeric spellings for the downstream exact parser, including
//! exponents beyond its construction budget. Decoding a generic JSON
//! number first can round distinct placements together. Decoded keys must
//! be unique and flattening must not silently choose between two values.

use std::collections::BTreeMap;

use anyhow::{Result, bail, ensure};
use serde::de::{Deserializer, Error, MapAccess, Visitor};
use serde_json::value::RawValue;

use super::{format_table_text_with_comments, sanitize_spreadsheet_cell};

/// Search these keys in priority order before checking unnamed wrappers.
const TABLE_KEYS: &[&str] = &[
    "bom",
    "bill_of_materials",
    "components",
    "parts",
    "centroid",
    "placements",
    "positions",
    "netlist",
    "nets",
    "records",
    "rows",
    "items",
    "data",
    "results",
];

/// Object members with unique decoded names in deterministic lexical order.
pub(super) type Object<'a> = BTreeMap<String, Value<'a>>;

/// Retain the original token for each scalar and for objects used as
/// indivisible cells. Only strings need unescaping at the table boundary.
pub(super) enum Value<'a> {
    /// Ordered cells, rows or a list within a single cell.
    Array(
        /// Elements in source order, including null cells.
        Vec<Value<'a>>,
    ),
    /// A wrapper, row or nested field set.
    Object {
        /// Verbatim text when this object is itself a matrix cell.
        raw: &'a str,
        /// Children used for table selection and dotted column names.
        fields: Object<'a>,
    },
    /// A validated JSON scalar, including its sign, exponent or quotes.
    Scalar(
        /// Original UTF-8 token borrowed from the file buffer.
        &'a str,
    ),
}

/// Read one level of object members before descending into their values.
/// Collecting directly into a map would overwrite duplicate decoded keys.
struct Members;

impl<'de> Visitor<'de> for Members {
    /// Borrow the original value tokens while owning unescaped names.
    type Value = BTreeMap<String, &'de RawValue>;

    /// Describe the uniqueness constraint in deserialization errors.
    fn expecting(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("a JSON object with distinct keys")
    }

    /// Reject a second spelling of an existing name, including Unicode escapes.
    fn visit_map<A: MapAccess<'de>>(self, mut map: A) -> Result<Self::Value, A::Error> {
        let mut fields = BTreeMap::new();
        while let Some(key) = map.next_key::<String>()? {
            if fields.contains_key(&key) {
                return Err(A::Error::custom(format!("duplicate JSON key {key:?}")));
            }
            fields.insert(key, map.next_value()?);
        }
        Ok(fields)
    }
}

impl<'a> Value<'a> {
    /// Parse one complete JSON document with unique object names and at
    /// most 127 nested containers for table, mechanical and KiCad diagnostics.
    /// Require valid Unicode even for strings outside the selected fields.
    pub(super) fn parse(bytes: &'a [u8]) -> Result<Self> {
        Self::read(serde_json::from_slice(bytes)?, 127)
    }

    /// Decode containers without interpreting numbers. Raw tokens can
    /// bypass the ordinary JSON depth counter, so carry the remaining
    /// container depth explicitly. The file and its tree reside in memory.
    fn read(token: &'a RawValue, remaining: usize) -> Result<Self> {
        let raw = token.get();
        if raw.starts_with('{') {
            ensure!(remaining > 0, "JSON nesting limit exceeded");
            let members = serde_json::Deserializer::from_str(raw).deserialize_map(Members)?;
            let mut fields = Object::new();
            for (name, child) in members {
                fields.insert(name, Self::read(child, remaining - 1)?);
            }
            Ok(Self::Object { raw, fields })
        } else if raw.starts_with('[') {
            ensure!(remaining > 0, "JSON nesting limit exceeded");
            let elements: Vec<&RawValue> = serde_json::from_str(raw)?;
            let mut values = Vec::with_capacity(elements.len());
            for element in elements {
                values.push(Self::read(element, remaining - 1)?);
            }
            Ok(Self::Array(values))
        } else {
            // RawValue checks escape syntax but can retain an unpaired
            // surrogate. Decode only tokens that can contain such escapes.
            if raw.starts_with('"') && raw.contains("\\u") {
                serde_json::from_str::<String>(raw)?;
            }
            Ok(Self::Scalar(raw))
        }
    }

    /// Use blank cells for null, preserve literal numbers and Booleans,
    /// and join nonempty list elements with spaces as a single field.
    fn cell(&self) -> Result<String> {
        match self {
            Self::Scalar("null") => Ok(String::new()),
            Self::Scalar(raw) if raw.starts_with('"') => Ok(sanitize_spreadsheet_cell(
                &serde_json::from_str::<String>(raw)?,
            )),
            Self::Scalar(raw) => Ok((*raw).to_owned()),
            Self::Object { raw, .. } => Ok(sanitize_spreadsheet_cell(raw)),
            Self::Array(values) => {
                let mut cells = Vec::new();
                for value in values {
                    let text = value.cell()?;
                    if !text.is_empty() {
                        cells.push(text);
                    }
                }
                Ok(cells.join(" "))
            }
        }
    }
}

/// Read exactly one object, array of objects or matrix. A standalone
/// object without a named table supplies one row. Reject mixed rows,
/// ambiguous headers and more than 127 nested containers.
pub(super) fn load_json_table_text(bytes: &[u8]) -> Result<String> {
    let root = Value::parse(bytes)?;
    let rows = match &root {
        Value::Array(rows) => rows.as_slice(),
        Value::Object { fields, .. } => find_table(fields).unwrap_or(std::slice::from_ref(&root)),
        _ => bail!("JSON sidecar is not table-shaped"),
    };
    let table = if rows.iter().all(|row| matches!(row, Value::Array(_))) {
        let mut table = Vec::new();
        for row in rows {
            if let Value::Array(cells) = row {
                table.push(cells.iter().map(Value::cell).collect::<Result<_>>()?);
            }
        }
        table
    } else {
        object_rows(rows)?
    };
    Ok(format_table_text_with_comments(table, &[]))
}

/// Descend through each wrapper at most once. Leave scalar lists as
/// ordinary cells. Once an array contains a row, validate the entire
/// selection instead of skipping a malformed table in favor of another.
fn find_table<'a>(fields: &'a Object<'a>) -> Option<&'a [Value<'a>]> {
    for key in TABLE_KEYS {
        match fields.get(*key) {
            Some(Value::Array(rows))
                if rows.is_empty() || rows.iter().any(|v| !matches!(v, Value::Scalar(_))) =>
            {
                return Some(rows);
            }
            Some(Value::Object { fields, .. }) => {
                if let Some(rows) = find_table(fields) {
                    return Some(rows);
                }
            }
            _ => {}
        }
    }
    for (key, value) in fields {
        if !TABLE_KEYS.contains(&key.as_str())
            && let Value::Object { fields, .. } = value
            && let Some(rows) = find_table(fields)
        {
            return Some(rows);
        }
    }
    None
}

/// Union columns in first appearance order and leave absent values
/// blank. A row without a populated cell contributes headers only.
fn object_rows(rows: &[Value<'_>]) -> Result<Vec<Vec<String>>> {
    let mut headers = Vec::new();
    let mut positions = BTreeMap::new();
    let mut table = Vec::new();
    for row in rows {
        let Value::Object { fields, .. } = row else {
            bail!("JSON table requires all object rows or all array rows");
        };
        let mut cells = Vec::new();
        flatten(fields, None, &mut cells)?;
        let mut values = BTreeMap::new();
        for (name, text) in cells {
            let index = *positions.entry(name.clone()).or_insert_with(|| {
                headers.push(name.clone());
                headers.len() - 1
            });
            ensure!(
                values.insert(index, text).is_none(),
                "ambiguous JSON column {name:?}"
            );
        }
        if values.values().any(|v| !v.is_empty()) {
            table.push(values);
        }
    }
    ensure!(!headers.is_empty(), "JSON table has no columns");
    let width = headers.len();
    let mut result = vec![headers];
    for row in table {
        let mut cells = vec![String::new(); width];
        for (index, value) in row {
            cells[index] = value;
        }
        result.push(cells);
    }
    Ok(result)
}

/// Join nested object names with dots and preserve empty objects as
/// empty cells. Normalize embedded line breaks and tabs in headers too.
fn flatten(
    fields: &Object<'_>,
    prefix: Option<&str>,
    cells: &mut Vec<(String, String)>,
) -> Result<()> {
    for (key, value) in fields {
        let name = match prefix {
            Some(parent) => format!("{parent}.{key}"),
            None => key.clone(),
        };
        let text = match value {
            Value::Object { fields, .. } if !fields.is_empty() => {
                flatten(fields, Some(&name), cells)?;
                continue;
            }
            Value::Object { .. } => String::new(),
            _ => value.cell()?,
        };
        cells.push((sanitize_spreadsheet_cell(&name), text));
    }
    Ok(())
}
