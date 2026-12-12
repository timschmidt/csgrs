//! Transport JSON editor records in an unpadded base64url XZ stream. Loading
//! a record rebuilds the editable scene from those values.

use std::io::Read;
#[cfg(any(target_arch = "wasm32", test))]
use std::io::Write;

use base64::Engine;
use base64::engine::general_purpose::URL_SAFE_NO_PAD;
use lzma_rust2::XzReader;
#[cfg(any(target_arch = "wasm32", test))]
use lzma_rust2::{EncodeMode, LzmaOptions, MfType, XzOptions, XzWriter};
#[cfg(any(target_arch = "wasm32", test))]
use serde::Serialize;
use serde::de::DeserializeOwned;

/// Literal query key used to store a scene.
#[cfg(any(target_arch = "wasm32", test))]
const STATE_PARAM: &str = "state";
/// UI encoder profile. Level 11 selects deeper BT4 matching.
#[cfg(any(target_arch = "wasm32", test))]
const LZMA_COMPRESSION_LEVEL: u32 = 11;
/// XZ preset supplying the base dictionary and stream options.
#[cfg(any(target_arch = "wasm32", test))]
const LZMA_BASE_PRESET: u32 = 9;
/// Maximum match-search depth for the UI encoder profile.
#[cfg(any(target_arch = "wasm32", test))]
const LZMA_ULTRA_DEPTH_LIMIT: i32 = 4096;
/// Largest accepted base64url payload in ASCII bytes.
const MAX_ENCODED_STATE_CHARS: usize = 1_048_576;
/// Largest accepted serialized JSON payload, measured in UTF-8 bytes.
const MAX_DECOMPRESSED_STATE_BYTES: usize = 2 * 1024 * 1024;

/// Serialize application state into base64url-encoded LZMA-compressed JSON.
///
/// The payload uses an XZ/LZMA2 stream at preset 9, then RFC 4648 section 5's
/// URL-safe base64 alphabet without padding. The state remains structured JSON
/// before compression, while repeated field names and coordinate arrays shrink
/// in share links. Both the plain JSON and encoded payload must fit the decoder limits.
#[cfg(any(target_arch = "wasm32", test))]
pub fn encode_state<T: Serialize>(state: &T) -> Result<String, String> {
    let json = serde_json::to_string(state)
        .map_err(|error| format!("failed to serialize state: {error}"))?;
    check_json_length(json.len())?;
    encode_compressed_state(&compress_json(json.as_bytes())?)
}

/// Apply the decoder's URL-size limit before allocating the base64 output.
#[cfg(any(target_arch = "wasm32", test))]
fn encode_compressed_state(compressed: &[u8]) -> Result<String, String> {
    let length =
        base64::encoded_len(compressed.len(), false).ok_or("state encoding length overflow")?;
    check_encoded_length(length)?;
    Ok(URL_SAFE_NO_PAD.encode(compressed))
}

/// Enforce the same JSON byte limit before compression and after expansion.
fn check_json_length(length: usize) -> Result<(), String> {
    if length > MAX_DECOMPRESSED_STATE_BYTES {
        return Err(format!(
            "state expands beyond {MAX_DECOMPRESSED_STATE_BYTES} bytes"
        ));
    }
    Ok(())
}

/// Enforce the same transport limit for incoming and outgoing URL payloads.
fn check_encoded_length(length: usize) -> Result<(), String> {
    if length > MAX_ENCODED_STATE_CHARS {
        return Err(format!(
            "state is too large; encoded state is limited to {MAX_ENCODED_STATE_CHARS} characters"
        ));
    }
    Ok(())
}

/// Decode a bounded base64url payload and parse its expanded UTF-8 JSON as
/// the requested scene type. The demo manifests enable binary64 round-trip parsing.
/// Encoded length and expanded bytes bound the payload. The XZ codec also allocates
/// compression or decoding state according to its stream settings.
pub fn decode_state<T: DeserializeOwned>(encoded: &str) -> Result<T, String> {
    check_encoded_length(encoded.len())?;
    let compressed = URL_SAFE_NO_PAD
        .decode(encoded)
        .map_err(|error| format!("state was not URL-safe base64: {error}"))?;
    let bytes = decompress_json(&compressed)?;
    let json = String::from_utf8(bytes).map_err(|error| format!("state was not UTF-8: {error}"))?;
    serde_json::from_str(&json).map_err(|error| format!("failed to parse state: {error}"))
}

/// Load the optional `state` query parameter from the current browser URL.
#[cfg(target_arch = "wasm32")]
pub fn load_from_location<T: DeserializeOwned>() -> Result<Option<T>, String> {
    let href = current_href().ok_or("browser location is unavailable")?;
    let Some(encoded) = extract_state_param(&href) else {
        return Ok(None);
    };
    decode_state(encoded).map(Some)
}

/// Build a copyable URL for the current browser location and serialized state.
#[cfg(target_arch = "wasm32")]
pub fn share_url<T: Serialize>(state: &T) -> Result<String, String> {
    let href = current_href().ok_or("browser location is unavailable")?;
    Ok(set_state_param(&href, &encode_state(state)?))
}

/// Read the full browser URL if the window and its location are accessible.
#[cfg(target_arch = "wasm32")]
fn current_href() -> Option<String> {
    web_sys::window()?.location().href().ok()
}

/// Borrow the first literal state value from the query before the fragment.
#[cfg(any(target_arch = "wasm32", test))]
fn extract_state_param(href: &str) -> Option<&str> {
    let before_hash = href.split_once('#').map_or(href, |(before, _)| before);
    let query = before_hash.split_once('?')?.1;
    query.split('&').find_map(|pair| {
        let (key, value) = pair.split_once('=').unwrap_or((pair, ""));
        (key == STATE_PARAM).then_some(value)
    })
}

/// Replace all literal state entries, retaining other nonempty query entries and the nonempty fragment.
#[cfg(any(target_arch = "wasm32", test))]
fn set_state_param(href: &str, encoded_state: &str) -> String {
    let (before_hash, hash) = href
        .split_once('#')
        .map_or((href, ""), |(before, hash)| (before, hash));
    let (base, query) = before_hash
        .split_once('?')
        .map_or((before_hash, ""), |(base, query)| (base, query));
    let mut params: Vec<String> = query
        .split('&')
        .filter(|pair| {
            if pair.is_empty() {
                return false;
            }
            let (key, _) = pair.split_once('=').unwrap_or((*pair, ""));
            key != STATE_PARAM
        })
        .map(str::to_owned)
        .collect();
    params.push(format!("{STATE_PARAM}={encoded_state}"));

    let mut url = String::from(base);
    url.push('?');
    url.push_str(&params.join("&"));
    if !hash.is_empty() {
        url.push('#');
        url.push_str(hash);
    }
    url
}

/// Finish one in-memory XZ stream or report the failed compression stage.
#[cfg(any(target_arch = "wasm32", test))]
fn compress_json(json: &[u8]) -> Result<Vec<u8>, String> {
    let mut writer = XzWriter::new(Vec::new(), xz_options())
        .map_err(|error| format!("failed to start LZMA compressor: {error}"))?;
    writer
        .write_all(json)
        .map_err(|error| format!("failed to compress state: {error}"))?;
    writer
        .finish()
        .map_err(|error| format!("failed to finish compressed state: {error}"))
}

/// Read at most one byte beyond the JSON limit so oversized outputs can be rejected.
fn decompress_json(compressed: &[u8]) -> Result<Vec<u8>, String> {
    let reader = XzReader::new(compressed, false);
    let mut limited = reader.take(MAX_DECOMPRESSED_STATE_BYTES as u64 + 1);
    let mut decompressed = Vec::new();
    limited
        .read_to_end(&mut decompressed)
        .map_err(|error| format!("failed to decompress state: {error}"))?;
    check_json_length(decompressed.len())?;
    Ok(decompressed)
}

/// Build the preset-9 stream options and apply the level-11 match finder settings.
#[cfg(any(target_arch = "wasm32", test))]
fn xz_options() -> XzOptions {
    let mut options = XzOptions::with_preset(LZMA_BASE_PRESET);
    if LZMA_COMPRESSION_LEVEL >= 11 {
        // `lzma-rust2` follows the LZMA preset table and clamps presets above 9.
        // Level 11 is therefore a UI-specific ultra profile: keep preset 9's
        // 64 MiB dictionary, then maximize match length and search deeper with
        // the slower BT4 matcher.
        options.lzma_options = LzmaOptions::new(
            options.lzma_options.dict_size,
            LzmaOptions::LC_DEFAULT,
            LzmaOptions::LP_DEFAULT,
            LzmaOptions::PB_DEFAULT,
            EncodeMode::Normal,
            LzmaOptions::NICE_LEN_MAX,
            MfType::Bt4,
            LZMA_ULTRA_DEPTH_LIMIT,
        );
    }
    options
}

/// Transport and URL-boundary regression tests.
#[cfg(test)]
mod tests {
    use serde::{Deserialize, Serialize};

    use super::*;

    /// Small serde record with a label and ordered integer data.
    #[derive(Debug, Eq, PartialEq, Serialize, Deserialize)]
    struct RoundTrip {
        /// Text containing characters that need protection in a URL.
        label: String,
        /// Sequence whose elements and order must survive decoding.
        values: Vec<i32>,
    }

    /// Round-trip a record and check the payload for delimiters and padding.
    #[test]
    fn state_round_trips_through_url_safe_encoding() {
        let state = RoundTrip {
            label: "curves & holes".to_owned(),
            values: vec![1, 2, 3],
        };
        let encoded = encode_state(&state).unwrap();
        assert!(!encoded.contains('&'));
        assert!(!encoded.contains('#'));
        assert!(!encoded.contains('%'));
        assert!(!encoded.contains('='));
        assert_eq!(decode_state::<RoundTrip>(&encoded).unwrap(), state);
    }

    /// A successful link must reopen even when its editor coordinates lie one ULP apart.
    #[test]
    fn link_preserves_adjacent_binary_coordinates() {
        let x = 51.248178375505404_f64;
        let points = [
            x,
            x.next_up(),
            x.next_down(),
            -0.0,
            f64::from_bits(1),
            f64::MAX,
        ];
        let encoded = encode_state(&points).unwrap();
        let decoded: [f64; 6] = decode_state(&encoded).unwrap();
        assert_eq!(decoded.map(f64::to_bits), points.map(f64::to_bits));
    }

    /// Serialization adds two JSON quotes. A share link must accept exactly
    /// the decoder's maximum plain JSON size and refuse the next byte.
    #[test]
    fn encoder_honors_decoded_json_size_limit() {
        let mut value = "a".repeat(MAX_DECOMPRESSED_STATE_BYTES - 2);
        let encoded = encode_state(&value).unwrap();
        assert_eq!(decode_state::<String>(&encoded).unwrap(), value);
        value.push('a');
        assert!(encode_state(&value).is_err());
    }

    /// The last complete base64 quantum fits. One more compressed byte exceeds
    /// the link limit independently of how much the original JSON compressed.
    #[test]
    fn encoder_honors_url_size_limit() {
        let mut compressed = vec![0; MAX_ENCODED_STATE_CHARS / 4 * 3];
        assert_eq!(
            encode_compressed_state(&compressed).unwrap().len(),
            MAX_ENCODED_STATE_CHARS
        );
        compressed.push(0);
        assert!(encode_compressed_state(&compressed).is_err());
    }

    /// Reject characters from the standard base64 alphabet that are illegal in base64url.
    #[test]
    fn invalid_base64_state_is_rejected() {
        assert!(decode_state::<RoundTrip>("not+url/safe").is_err());
    }

    /// Keep the unrelated query and fragment while replacing the previous state.
    #[test]
    fn share_url_replaces_existing_state_and_keeps_hash() {
        let encoded = encode_state(&RoundTrip {
            label: "new".to_owned(),
            values: vec![9],
        })
        .unwrap();
        let url = set_state_param("https://example.test/demo?x=1&state=old#plot", &encoded);
        assert!(url.starts_with("https://example.test/demo?x=1&state="));
        assert!(url.ends_with("#plot"));
        assert_eq!(extract_state_param(&url), Some(encoded.as_str()));
    }
}
