//! Read JSON trees with distinct decoded keys. Native documents and editor
//! histories consume ordinary values. Decimal adapters can reserve specific
//! fields for exact scalar parsing before any binary floating conversion.

use serde::de::{DeserializeSeed, Deserializer, Error, MapAccess, SeqAccess, Visitor};
use serde_json::{Map, Number, Value, value::RawValue};

/// One protocol object whose values must remain unparsed until the consumer
/// knows their roles. Check decoded keys at this level only. Unlike a full
/// tree read, this also leaves numbers in ignored metadata outside binary64.
pub(crate) struct RawFields<'a> {
    /// Unique unescaped keys and the corresponding complete JSON tokens.
    fields: std::collections::BTreeMap<String, &'a RawValue>,
}

impl<'a> RawFields<'a> {
    /// Borrow the original token, including any quotes around a string.
    pub(crate) fn get(&self, key: &str) -> Option<&'a str> {
        self.fields.get(key).map(|value| value.get())
    }
}

impl<'de> serde::Deserialize<'de> for RawFields<'de> {
    /// Require an object so a sequence of pairs cannot bypass key validation.
    fn deserialize<D: Deserializer<'de>>(input: D) -> Result<Self, D::Error> {
        input.deserialize_map(Self {
            fields: Default::default(),
        })
    }
}

impl<'de> Visitor<'de> for RawFields<'de> {
    /// A checked object borrowing its input text.
    type Value = Self;

    /// State the object contract on a shape mismatch.
    fn expecting(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.write_str("a JSON object with unique keys")
    }

    /// Reject aliases such as x and its Unicode escape before replacing a value.
    fn visit_map<A: MapAccess<'de>>(mut self, mut input: A) -> Result<Self, A::Error> {
        use std::collections::btree_map::Entry;
        while let Some(key) = input.next_key::<String>()? {
            match self.fields.entry(key) {
                Entry::Occupied(entry) => {
                    return Err(A::Error::custom(format!(
                        "duplicate JSON key {:?}",
                        entry.key()
                    )));
                }
                Entry::Vacant(entry) => {
                    entry.insert(input.next_value()?);
                }
            }
        }
        Ok(self)
    }
}

/// Parse a complete document with the ordinary JSON nesting limit.
/// Equivalent Unicode escapes in object keys cannot replace earlier evidence.
#[cfg(feature = "interchange")]
pub(crate) fn parse(text: &str) -> serde_json::Result<Value> {
    parse_with_tokens(text, &[], &[])
}

/// Read the native header before interpreting version-specific fields.
/// Borrow the schema and reject non-integer or out-of-range revisions.
/// The containing document or history supplies its diagnostic label.
#[cfg(feature = "interchange")]
pub(crate) fn schema_version<'a>(value: &'a Value, label: &str) -> Result<(&'a str, u32), String> {
    let schema = value
        .get("schema")
        .and_then(Value::as_str)
        .ok_or_else(|| format!("{label} schema must be a string"))?;
    let version = value
        .get("version")
        .and_then(Value::as_u64)
        .and_then(|version| u32::try_from(version).ok())
        .ok_or_else(|| format!("{label} version must be an unsigned 32-bit integer"))?;
    Ok((schema, version))
}

/// Preserve the complete JSON spelling of selected fields under an object
/// path, traversing arrays without consuming a path component. These leaves
/// become strings containing the original token, including quotes around
/// authored strings. The caller must check token kind before conversion.
/// All other fields retain ordinary JSON semantics. Reject trailing input.
pub(crate) fn parse_with_tokens(
    text: &str,
    path: &[&str],
    fields: &[&str],
) -> serde_json::Result<Value> {
    ReadNode {
        path,
        fields,
        recursive: false,
    }
    .parse(text)
}

/// Preserve selected field tokens at any object depth in an editor record.
/// Keep checking the surrounding objects for duplicate decoded keys, even
/// when their dimensions are too large for a JSON floating-point value.
#[cfg(feature = "lceda")]
pub(crate) fn parse_with_nested_tokens(text: &str, fields: &[&str]) -> serde_json::Result<Value> {
    ReadNode {
        path: &[],
        fields,
        recursive: true,
    }
    .parse(text)
}

/// Carry the remaining key path through one traversal of the source tree.
#[derive(Clone, Copy, Default)]
struct ReadNode<'a> {
    /// Object keys still needed before matching a leaf name.
    path: &'a [&'a str],
    /// Names reserved for raw tokens, empty outside the selected subtree.
    fields: &'a [&'a str],
    /// Keep matching field names inside unselected child objects.
    recursive: bool,
}

impl ReadNode<'_> {
    /// Parse exactly one complete JSON tree with this selection policy.
    fn parse(self, text: &str) -> serde_json::Result<Value> {
        let mut input = serde_json::Deserializer::from_str(text);
        let value = self.deserialize(&mut input)?;
        input.end()?;
        Ok(value)
    }
}

impl<'de> DeserializeSeed<'de> for ReadNode<'_> {
    /// Tree with selected token spellings and unique object members.
    type Value = Value;

    /// Dispatch on the original JSON kind, preserving signed and unsigned integers.
    fn deserialize<D: Deserializer<'de>>(self, deserializer: D) -> Result<Value, D::Error> {
        deserializer.deserialize_any(self)
    }
}

impl<'de> Visitor<'de> for ReadNode<'_> {
    /// JSON scalar or complete subtree.
    type Value = Value;

    /// Describe the constraint in shape errors from the deserializer.
    fn expecting(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.write_str("a JSON value with unique object keys")
    }

    /// Preserve explicit nulls for optional fields.
    fn visit_unit<E>(self) -> Result<Value, E> {
        Ok(Value::Null)
    }

    /// Preserve a Boolean without accepting integer substitutes.
    fn visit_bool<E>(self, value: bool) -> Result<Value, E> {
        Ok(Value::Bool(value))
    }

    /// Keep negative integer fields in the signed JSON representation.
    fn visit_i64<E>(self, value: i64) -> Result<Value, E> {
        Ok(value.into())
    }

    /// Retain the entire unsigned range for revisions and event counters.
    fn visit_u64<E>(self, value: u64) -> Result<Value, E> {
        Ok(value.into())
    }

    /// Preserve finite JSON floats as such. Exact scalars use their own wire records.
    fn visit_f64<E: Error>(self, value: f64) -> Result<Value, E> {
        Number::from_f64(value)
            .map(Value::Number)
            .ok_or_else(|| E::custom("non-finite JSON number"))
    }

    /// Own the decoded text without normalizing retained identifiers.
    fn visit_str<E>(self, value: &str) -> Result<Value, E> {
        Ok(Value::String(value.to_owned()))
    }

    /// Preserve input order while checking objects at every array depth.
    fn visit_seq<A: SeqAccess<'de>>(self, mut input: A) -> Result<Value, A::Error> {
        let mut values = Vec::new();
        while let Some(value) = input.next_element_seed(self)? {
            values.push(value);
        }
        Ok(Value::Array(values))
    }

    /// Refuse a repeated decoded key even when the two values would agree.
    fn visit_map<A: MapAccess<'de>>(self, mut input: A) -> Result<Value, A::Error> {
        use serde_json::map::Entry;
        let mut fields = Map::new();
        while let Some(key) = input.next_key::<String>()? {
            match fields.entry(key) {
                Entry::Occupied(entry) => {
                    return Err(A::Error::custom(format!(
                        "duplicate JSON key {:?}",
                        entry.key()
                    )));
                }
                Entry::Vacant(entry) => {
                    let key = entry.key().as_str();
                    let value = match self.path {
                        [] if self.fields.contains(&key) => {
                            let raw = input.next_value::<&RawValue>()?;
                            Value::String(raw.get().to_owned())
                        }
                        [next, path @ ..] if key == *next => {
                            input.next_value_seed(ReadNode { path, ..self })?
                        }
                        _ if self.recursive => input.next_value_seed(self)?,
                        _ => input.next_value_seed(ReadNode::default())?,
                    };
                    entry.insert(value);
                }
            }
        }
        Ok(Value::Object(fields))
    }
}
