//! Select one field layout per electrical test record.
//!
//! A unit declaration applies to the file. Never fall back from a
//! damaged column or numeric field to a search through identifiers.

use super::{
    Ipc356AccessSide, Ipc356FeatureType, Ipc356IssueKind, Ipc356Point, Ipc356RecordCode,
    Ipc356Soldermask, Scalar,
};
use crate::scalar::parse_source_scalar;

/// Interpretation of the numeric fields in one input file.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(super) enum Units {
    /// Headerless sidecar spelling with explicit or implied millimetres.
    Legacy,
    /// KiCad's fixed CUST 0 fields use tenths of a mil in file axes.
    Decimils,
    /// Unknown or conflicting declarations forbid guessing a scale.
    Unsupported,
}

impl Units {
    /// Inspect every unit declaration before admitting any point, so a
    /// late conflict cannot leave earlier points at an unverified scale.
    pub(super) fn read(text: &str) -> Self {
        let mut units = Self::Legacy;
        for line in text
            .lines()
            .map(str::trim_start)
            .filter(|s| s.starts_with('P'))
        {
            let mut fields = line.split_whitespace();
            if fields.next() == Some("P") && fields.next() == Some("UNITS") {
                if !fields.eq(["CUST", "0"]) {
                    return Self::Unsupported;
                }
                units = Self::Decimils;
            }
        }
        units
    }

    /// Parse a recognized record. Fixed headers require fixed columns.
    /// Without a header, retain explicit access columns and compact
    /// code-plus-net forms in addition to separated loose records.
    pub(super) fn point(self, line: &str) -> Result<Ipc356Point, Ipc356IssueKind> {
        match self {
            Self::Unsupported => return Err(Ipc356IssueKind::UnsupportedUnits),
            Self::Decimils => fixed(line, self),
            Self::Legacy if line.get(17..20) == Some("   ") && line.get(38..39) == Some("A") => {
                fixed(line, self)
            }
            Self::Legacy => loose(line.get(3..).ok_or(Ipc356IssueKind::MalformedTestRecord)?),
        }
        .ok_or(Ipc356IssueKind::MalformedTestRecord)
    }

    /// Convert a signed fixed-width integer exactly. CUST 0 has
    /// 0.00254 mm per count for both coordinates and hole diameters.
    fn field(self, text: &str) -> Option<Scalar> {
        let digits = text.strip_prefix(['+', '-']).unwrap_or(text);
        if digits.is_empty() || !digits.as_bytes().iter().all(u8::is_ascii_digit) {
            return None;
        }
        match self {
            Self::Decimils => {
                Some(Scalar::from(text.parse::<i32>().ok()?) * crate::scalar::scalar("0.00254"))
            }
            Self::Legacy => number(text),
            Self::Unsupported => None,
        }
    }
}

/// Recognize the first three bytes after line trimming. An incomplete
/// row with a known code still contributes to that code's count.
pub(super) fn code(line: &str) -> Option<Ipc356RecordCode> {
    match line.get(..3)? {
        "317" => Some(Ipc356RecordCode::Code317),
        "327" => Some(Ipc356RecordCode::Code327),
        "367" => Some(Ipc356RecordCode::Code367),
        _ => None,
    }
}

/// Read the KiCad fixed layout by byte position. The first XY pair
/// describes location and the later XY pair describes pad size.
/// The access number and mask bit field are not loose side hints.
/// Keep the CUST 0 label, including any leading slash. KiCad's
/// `N/C` marker cannot establish a net identity.
fn fixed(line: &str, units: Units) -> Option<Ipc356Point> {
    let net = line.get(3..17)?.trim();
    let reference = line.get(20..26)?.trim();
    let pin = line.get(27..31)?.trim();
    // Reject a shifted identifier, an invalid midpoint marker or
    // overflow past the Y field before attaching a net to the location.
    let tail = line.get(57..)?;
    if units == Units::Decimils
        && (line.get(17..20)? != "   "
            || line.get(26..27)? != if pin.is_empty() { " " } else { "-" }
            || !matches!(line.get(31..32)?, " " | "M")
            || !(tail.is_empty() || tail.starts_with('X') || tail.starts_with(char::is_whitespace)))
    {
        return None;
    }
    let hole = line.get(32..38)?;
    let diameter = if hole.trim().is_empty() {
        None
    } else {
        let digits = hole.strip_prefix('D')?.get(..4)?;
        if !digits.as_bytes().iter().all(u8::is_ascii_digit) || !hole.ends_with(['P', 'U', ' ']) {
            return None;
        }
        Some(units.field(digits)?)
    };
    let access = line.get(38..41)?.strip_prefix('A')?;
    if !access.as_bytes().iter().all(u8::is_ascii_digit) {
        return None;
    }
    let x = line.get(41..49)?.strip_prefix('X')?;
    let y = line.get(49..57)?.strip_prefix('Y')?;
    if units == Units::Decimils && (!x.starts_with(['+', '-']) || !y.starts_with(['+', '-'])) {
        return None;
    }
    let metadata = parse_metadata(tail.split_whitespace());
    Some(Ipc356Point {
        net: if units == Units::Decimils && net == "N/C" {
            String::new()
        } else if units == Units::Legacy {
            decode_net_token(net.strip_prefix('/').unwrap_or(net))
        } else {
            net.to_owned()
        },
        reference: (!reference.is_empty()).then(|| reference.to_owned()),
        pin: (!pin.is_empty()).then(|| pin.to_owned()),
        location: [units.field(x)?, units.field(y)?],
        diameter,
        access_side: metadata.access_side,
        feature_type: metadata.feature_type,
        soldermask: metadata.soldermask,
    })
}

/// Parse one net, up to two identifiers, an XY token, optional diameter
/// and trailing hints. A leading slash delimits the net. Numeric fields
/// cannot supply a missing reference or pin. An invalid supplied diameter
/// rejects the row even when coordinates were usable.
fn loose(body: &str) -> Option<Ipc356Point> {
    let mut fields = body.split_whitespace();
    let net = fields.next()?;
    let net = decode_net_token(net.strip_prefix('/').unwrap_or(net));
    let mut ids = [None, None];
    let mut token = fields.next()?;
    for slot in &mut ids {
        if token.starts_with('X') && token.contains('Y') {
            break;
        }
        *slot = Some(token.to_owned());
        token = fields.next()?;
    }
    let [reference, pin] = ids;
    let (x, rest) = token.strip_prefix('X')?.split_once('Y')?;
    let (y, mut diameter) = match rest.split_once('D') {
        Some((y, d)) => (y, Some(number(d)?)),
        None => (rest, None),
    };
    let location = [number(x)?, number(y)?];
    for field in fields.clone() {
        if let Some(value) = field.strip_prefix('D') {
            if diameter.is_some() {
                return None;
            }
            diameter = Some(number(value)?);
        } else if field.starts_with('X') && field.contains('Y') {
            return None;
        }
    }
    let metadata = parse_metadata(fields);
    Some(Ipc356Point {
        net,
        reference,
        pin,
        location,
        diameter,
        access_side: metadata.access_side,
        feature_type: metadata.feature_type,
        soldermask: metadata.soldermask,
    })
}

/// Preserve the historical sidecar scale. A decimal point makes the
/// value explicit. One to four digits denote thousandths, longer
/// integers denote ten-thousandths. The sign does not count as a digit.
fn number(value: &str) -> Option<Scalar> {
    if value.contains('.') {
        return parse_source_scalar(value);
    }
    let digits = value.strip_prefix(['+', '-']).unwrap_or(value);
    if digits.is_empty() || !digits.as_bytes().iter().all(u8::is_ascii_digit) {
        return None;
    }
    let places = if digits.len() <= 4 { 3 } else { 4 };
    let mut normalized = String::with_capacity(value.len() + 4);
    if value.starts_with('-') {
        normalized.push('-');
    }
    if digits.len() <= places {
        normalized.push_str("0.");
        normalized.extend(std::iter::repeat_n('0', places - digits.len()));
        normalized.push_str(digits);
    } else {
        let (whole, fraction) = digits.split_at(digits.len() - places);
        normalized.push_str(whole);
        normalized.push('.');
        normalized.push_str(fraction);
    }
    parse_source_scalar(&normalized)
}

/// Decode one Hypercircuit UTF-8 hex escape. Odd, nonhex or invalid UTF-8
/// payloads remain literal labels. Decoded prefixes are never reinterpreted.
fn decode_net_token(token: &str) -> String {
    let Some(hex) = token.strip_prefix(super::ESCAPE_PREFIX) else {
        return token.to_owned();
    };
    if hex.len() % 2 != 0 || !hex.bytes().all(|byte| byte.is_ascii_hexdigit()) {
        return token.to_owned();
    }
    let bytes = (0..hex.len())
        .step_by(2)
        .map(|index| u8::from_str_radix(&hex[index..index + 2], 16))
        .collect::<Result<Vec<_>, _>>();
    bytes
        .ok()
        .and_then(|bytes| String::from_utf8(bytes).ok())
        .unwrap_or_else(|| token.to_owned())
}

/// Optional hints collected independently from the trailing tokens.
#[derive(Copy, Clone, Debug, Default)]
struct Ipc356Metadata {
    /// Last recognized side, including explicit two-sided access.
    access_side: Option<Ipc356AccessSide>,
    /// Last recognized feature class.
    feature_type: Option<Ipc356FeatureType>,
    /// Last recognized mask state, including explicit unknown.
    soldermask: Option<Ipc356Soldermask>,
}

/// Accept bare or keyed ASCII hints with optional list punctuation.
/// Ignore unrecognized tokens without undoing an earlier valid hint.
fn parse_metadata<'a>(parts: impl IntoIterator<Item = &'a str>) -> Ipc356Metadata {
    let mut metadata = Ipc356Metadata::default();
    for part in parts {
        let normalized = part
            .trim_matches(|ch: char| ch == ',' || ch == ';')
            .to_ascii_uppercase();
        let value = normalized
            .strip_prefix("ACCESS=")
            .or_else(|| normalized.strip_prefix("SIDE="))
            .or_else(|| normalized.strip_prefix("A="));
        if let Some(value) = value {
            metadata.access_side = parse_access_side(value).or(metadata.access_side);
            continue;
        }

        let value = normalized
            .strip_prefix("FEATURE=")
            .or_else(|| normalized.strip_prefix("TYPE="))
            .or_else(|| normalized.strip_prefix("F="));
        if let Some(value) = value {
            metadata.feature_type = parse_feature_type(value).or(metadata.feature_type);
            continue;
        }

        let value = normalized
            .strip_prefix("MASK=")
            .or_else(|| normalized.strip_prefix("SOLDERMASK="))
            .or_else(|| normalized.strip_prefix("SM="));
        if let Some(value) = value {
            metadata.soldermask = parse_soldermask(value).or(metadata.soldermask);
            continue;
        }

        metadata.access_side = parse_access_side(&normalized).or(metadata.access_side);
        metadata.feature_type = parse_feature_type(&normalized).or(metadata.feature_type);
        metadata.soldermask = parse_soldermask(&normalized).or(metadata.soldermask);
    }
    metadata
}

/// Map normalized side aliases without inferring access from the record code.
fn parse_access_side(value: &str) -> Option<Ipc356AccessSide> {
    match value {
        "T" | "TOP" | "FRONT" | "COMPONENT" | "PRIMARY" => Some(Ipc356AccessSide::Top),
        "B" | "BOT" | "BOTTOM" | "BACK" | "SOLDER" | "SECONDARY" => Some(Ipc356AccessSide::Bottom),
        "BOTH" | "EITHER" | "ANY" => Some(Ipc356AccessSide::Both),
        _ => None,
    }
}

/// Map normalized feature aliases, keeping an explicit OTHER separate from absence.
fn parse_feature_type(value: &str) -> Option<Ipc356FeatureType> {
    match value {
        "TH" | "THT" | "PTH" | "THROUGH" | "THROUGHHOLE" | "THROUGH-HOLE" => {
            Some(Ipc356FeatureType::ThroughHole)
        }
        "SMD" | "SMT" | "PAD" | "SURFACE" => Some(Ipc356FeatureType::Smd),
        "VIA" | "V" => Some(Ipc356FeatureType::Via),
        "TOOL" | "TOOLING" | "FID" | "FIDUCIAL" => Some(Ipc356FeatureType::Tooling),
        "CONN" | "CONNECTOR" | "EDGE" => Some(Ipc356FeatureType::Connector),
        "OTHER" => Some(Ipc356FeatureType::Other),
        _ => None,
    }
}

/// Map normalized mask aliases. Preserve an explicit unknown as evidence.
fn parse_soldermask(value: &str) -> Option<Ipc356Soldermask> {
    match value {
        "OPEN" | "UNMASKED" | "EXPOSED" | "CLEAR" | "WINDOW" => Some(Ipc356Soldermask::Open),
        "COVERED" | "MASKED" | "TENTED" | "CLOSED" => Some(Ipc356Soldermask::Covered),
        "UNKNOWN" | "NA" | "N/A" => Some(Ipc356Soldermask::Unknown),
        _ => None,
    }
}
