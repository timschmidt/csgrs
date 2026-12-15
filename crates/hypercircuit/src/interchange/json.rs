//! Read a migration tree without allowing later object keys to replace evidence.
//! Semantic documents and their enclosing editor histories use the same decoder.

use serde::de::{Deserialize, Deserializer, Error, MapAccess, SeqAccess, Visitor};
use serde_json::{Map, Number, Value};

/// Parse one complete JSON value under the ordinary serde_json nesting limit.
/// Compare decoded keys exactly, including those written with Unicode escapes.
pub(crate) fn parse(text: &str) -> serde_json::Result<Value> {
    serde_json::from_str::<Node>(text).map(|node| node.0)
}

/// Recursively apply the unique-key rule before handing a tree to migrations.
struct Node(
    /// Parsed scalar, array or object with distinct member names.
    Value,
);

impl<'de> Deserialize<'de> for Node {
    /// Dispatch by JSON type so integer identifiers never pass through binary64.
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        deserializer.deserialize_any(ReadNode)
    }
}

/// Build a JSON value in one pass, checking the destination map at insertion.
struct ReadNode;

impl<'de> Visitor<'de> for ReadNode {
    /// Wrapper that also selects this visitor for child values.
    type Value = Node;

    /// Describe the constraint in shape errors from the deserializer.
    fn expecting(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.write_str("a JSON value with unique object keys")
    }

    /// Preserve a null for optional fields and explicit migration defaults.
    fn visit_unit<E>(self) -> Result<Node, E> {
        Ok(Node(Value::Null))
    }

    /// Preserve a Boolean without accepting integer substitutes.
    fn visit_bool<E>(self, value: bool) -> Result<Node, E> {
        Ok(Node(Value::Bool(value)))
    }

    /// Keep negative integer fields in the signed JSON representation.
    fn visit_i64<E>(self, value: i64) -> Result<Node, E> {
        Ok(Node(value.into()))
    }

    /// Retain the entire unsigned range for revisions and event counters.
    fn visit_u64<E>(self, value: u64) -> Result<Node, E> {
        Ok(Node(value.into()))
    }

    /// Preserve finite JSON floats as such. Exact scalars use their own wire records.
    fn visit_f64<E: Error>(self, value: f64) -> Result<Node, E> {
        Number::from_f64(value)
            .map(|number| Node(Value::Number(number)))
            .ok_or_else(|| E::custom("non-finite JSON number"))
    }

    /// Own the decoded text without normalizing retained identifiers.
    fn visit_str<E>(self, value: &str) -> Result<Node, E> {
        Ok(Node(Value::String(value.to_owned())))
    }

    /// Preserve input order while checking objects at every array depth.
    fn visit_seq<A: SeqAccess<'de>>(self, mut input: A) -> Result<Node, A::Error> {
        let mut values = Vec::new();
        while let Some(Node(value)) = input.next_element()? {
            values.push(value);
        }
        Ok(Node(Value::Array(values)))
    }

    /// Refuse a repeated decoded key even when the two values would agree.
    fn visit_map<A: MapAccess<'de>>(self, mut input: A) -> Result<Node, A::Error> {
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
                    entry.insert(input.next_value::<Node>()?.0);
                }
            }
        }
        Ok(Node(Value::Object(fields)))
    }
}
