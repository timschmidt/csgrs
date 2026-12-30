//! Resolve planar point and chord references in the native selection graph so
//! archive checks and corruption tests reach the stored definitions.
use serde_json::Value;

/// Follow planar-point and chord references to their definitions. The parameter
/// table length bounds the walk. Missing definitions and cycles panic in the harness.
fn follow(raw: &Value, mut path: String) -> String {
    for _ in 0..=raw["selection"]["parameters"]
        .as_array()
        .map_or(0, Vec::len)
    {
        let value = raw.pointer(&path).expect("existing fixture definition");
        if let Some(index) = value.get("Reference").and_then(Value::as_u64) {
            path = format!("/selection/parameters/{index}/PlanarPoint");
        } else if let Some(index) = value.get("ChordReference").and_then(Value::as_u64) {
            path = format!("/selection/parameters/{index}");
        } else {
            return path;
        }
    }
    panic!("cyclic fixture reference");
}
/// Resolve a fixture JSON pointer across references. On arrays the named
/// endpoints `start` and `end` select entries zero and one.
fn path(raw: &Value, requested: &str) -> String {
    let mut path = String::new();
    for token in requested.split('/').skip(1) {
        path = follow(raw, path);
        let token = if raw.pointer(&path).unwrap().is_array() {
            match token {
                "start" => "0",
                "end" => "1",
                other => other,
            }
        } else {
            token
        };
        path.push('/');
        path.push_str(token);
    }
    follow(raw, path)
}
#[allow(dead_code)]
/// Borrow a referenced fixture value, requiring the resolved pointer to exist.
pub fn at<'a>(raw: &'a Value, requested: &str) -> &'a Value {
    raw.pointer(&path(raw, requested)).unwrap()
}
/// Borrow the resolved definition mutably so a corruption test edits the actual payload.
pub fn at_mut<'a>(raw: &'a mut Value, requested: &str) -> &'a mut Value {
    let path = path(raw, requested);
    raw.pointer_mut(&path).unwrap()
}
