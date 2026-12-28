//! Recover one exported finding under an independently supplied context.
//! Keep unchecked fields private until the total and durable key agree.

use super::{
    EvidenceContext, FindingSubject, Violation, ViolationPolygon, finding_area, violation_id,
};
use serde::{Deserialize, Deserializer, de::Error};
use serde_json::value::RawValue;

/// A finite board coordinate or area, rounded once from its JSON token.
struct Measurement(
    /// The same binary64 value that the report writer quantized for identity.
    f64,
);

impl<'de> Deserialize<'de> for Measurement {
    /// Parsing via a generic JSON value can move a coordinate across a
    /// half-millionth boundary before the evidence digest is recomputed.
    fn deserialize<D: Deserializer<'de>>(input: D) -> Result<Self, D::Error> {
        <&RawValue>::deserialize(input)?
            .get()
            .parse::<f64>()
            .ok()
            .filter(|x| x.is_finite())
            .map(Self)
            .ok_or_else(|| D::Error::custom("expected a finite report number"))
    }
}

/// Unwrap each pair without changing ring traversal or marker order.
fn points(values: Vec<[Measurement; 2]>) -> Vec<[f64; 2]> {
    values.into_iter().map(|[x, y]| [x.0, y.0]).collect()
}

/// Retain the reported area separately from the vertices. Some checks
/// supply a measurement of the source rather than the displayed chords.
#[derive(Deserialize)]
struct Polygon {
    /// Square millimeters as supplied by the check.
    area: Measurement,
    /// Ordered exterior in millimeters.
    exterior: Vec<[Measurement; 2]>,
    /// Ordered rings, preserving even repeated holes.
    holes: Vec<Vec<[Measurement; 2]>>,
}

/// Wire fields before validating the derived values. A general-purpose
/// Deserialize implementation on Violation would lack the expected context.
#[derive(Deserialize)]
struct RecordedFinding {
    /// Toolchain-dependent display key. Recompute it for the current reader.
    id: String,
    /// Claimed portable evidence key.
    evidence_id: String,
    /// Check label, including specialized and uncertainty labels.
    check: String,
    /// Require the string form even for unit variants.
    severity: String,
    /// Source layers in display order.
    layers: Vec<String>,
    /// Index of the selected island, when present.
    island_index: Option<usize>,
    /// Claimed sum of the polygon areas.
    total_area: Measurement,
    /// Raw polygon records in display order.
    polygons: Vec<Polygon>,
    /// Isolated markers, omitted when empty.
    #[serde(default)]
    locations: Vec<[Measurement; 2]>,
    /// Native subjects and optional ranges, omitted when empty.
    #[serde(default)]
    subjects: Vec<FindingSubject>,
    /// Optional diagnostic outside the evidence digest.
    message: Option<String>,
}

impl Violation {
    /// Read one JSON finding and check its area total and [durable key](Self::evidence_id)
    /// against the expected context. Supply the original JSON text so each
    /// coordinate and area rounds directly to binary64. Malformed records,
    /// nonfinite numbers, inconsistent totals and stale evidence return errors.
    ///
    /// The display [key](Self::id) is regenerated locally because Rust's
    /// default hash can change. The digest covers quantized observations.
    /// It cannot authenticate the producer, prove exact geometry or validate
    /// a severity decision or message. Bound input size before reading
    /// untrusted data. Replay materializes the geometry and sorts digest inputs.
    pub fn from_json(text: &str, context: &EvidenceContext) -> serde_json::Result<Self> {
        if !text.trim_start().starts_with('{') {
            return Err(serde_json::Error::custom("expected a finding object"));
        }
        let row: RecordedFinding = serde_json::from_str(text)?;
        if row.id.len() != 16 || !row.id.bytes().all(|b| b.is_ascii_hexdigit()) {
            return Err(serde_json::Error::custom("invalid finding display key"));
        }
        let polygons: Vec<_> = row
            .polygons
            .into_iter()
            .map(|p| ViolationPolygon {
                area: p.area.0,
                exterior: points(p.exterior),
                holes: p.holes.into_iter().map(points).collect(),
            })
            .collect();
        let total_area = finding_area(&polygons);
        if total_area != row.total_area.0 {
            return Err(serde_json::Error::custom("inconsistent finding area total"));
        }
        let locations = points(row.locations);
        let id = violation_id(
            &row.check,
            &row.layers,
            row.island_index,
            &polygons,
            &locations,
            &row.subjects,
        );
        let finding = Self {
            id,
            evidence_id: row.evidence_id,
            check: row.check,
            severity: serde_json::from_value(row.severity.into())?,
            layers: row.layers,
            island_index: row.island_index,
            total_area,
            polygons,
            locations,
            subjects: row.subjects,
            message: row.message,
        };
        if !finding.matches_evidence_context(context) {
            return Err(serde_json::Error::custom(
                "finding evidence digest mismatch",
            ));
        }
        Ok(finding)
    }
}

#[cfg(test)]
mod tests {
    //! Exercise JSON round trips and refusals at the evidence boundary.

    use super::*;
    use crate::report::{
        FindingSourcePosition, FindingSourceSpan, Severity, review_fixture, review_fixture_finding,
    };

    /// The default JSON value decoder once moved this coordinate down one
    /// ULP, changing its nearest millionth and invalidating honest evidence.
    #[test]
    fn preserve_binary64_and_native_sources() {
        let x = f64::from_bits(0x41cd_cd65_0000_0015);
        assert_eq!(x, 1_000_000_000.000_002_5);
        let context = EvidenceContext {
            release_digest: Some("release".into()),
            policy_digest: Some("profile".into()),
        };
        let row = review_fixture_finding(
            "measured",
            vec![ViolationPolygon {
                area: x,
                exterior: vec![[0., 0.], [x, 0.], [0., 20.]],
                holes: vec![vec![[2., 1.], [2., 3.], [x / 2., 1.]]],
            }],
            vec![[x, -0.0]],
        )
        .with_subjects(vec![FindingSubject {
            kind: "net".into(),
            id: "VCC".into(),
            source: Some(FindingSourceSpan {
                uri: "src/board".into(),
                start: FindingSourcePosition {
                    byte: 0,
                    line: 1,
                    column: 1,
                },
                end: FindingSourcePosition {
                    byte: 3,
                    line: 1,
                    column: 4,
                },
            }),
        }])
        .with_evidence_context(&context);
        let text = serde_json::to_string(&row).unwrap();
        let replay = Violation::from_json(&text, &context).unwrap();
        assert_eq!(serde_json::to_string(&replay).unwrap(), text);
        assert_eq!(replay.locations()[0][0].to_bits(), x.to_bits());
        assert_eq!(replay.locations()[0][1].to_bits(), (-0.0_f64).to_bits());
        assert_eq!(replay.total_area(), x);
        assert_eq!(replay.subjects(), row.subjects());
        assert_eq!(replay.polygons()[0].holes, row.polygons()[0].holes);
        for (old, new) in [
            ("VCC", "GND"),
            ("src/board", "src/edit"),
            ("[2.0,3.0]", "[2.0,4.0]"),
            ("1000000000.0000025", "1000000000.0000024"),
        ] {
            assert!(text.contains(old));
            assert!(Violation::from_json(&text.replace(old, new), &context).is_err());
        }
        assert!(Violation::from_json(&text, &EvidenceContext::default()).is_err());
    }

    /// Imported display hashes can come from a different toolchain. They
    /// cannot override local waiver identity or authenticate a message.
    #[test]
    fn replay_derives_local_identity_and_preserves_policy_edits() {
        let mut row = review_fixture()
            .into_parts()
            .waived_violations
            .pop()
            .unwrap();
        let context = EvidenceContext::default();
        let text = serde_json::to_string(&row).unwrap();
        let foreign = text.replace(row.id(), "0000000000000000");
        let mut replay = Violation::from_json(&foreign, &context).unwrap();
        assert_eq!(replay.id(), row.id());
        assert_eq!(replay.severity(), Severity::Warning);
        assert!(replay.promote_to_error());
        assert!(replay.matches_evidence_context(&context));
        assert_eq!(replay.evidence_id(), row.evidence_id());
        row.bind_evidence_context(&EvidenceContext {
            policy_digest: Some("other".into()),
            ..context.clone()
        });
        assert!(!row.matches_evidence_context(&context));
        for bad in ["1e999", "null", r#""1.0""#] {
            assert!(Violation::from_json(&text.replace("1.0", bad), &context).is_err());
        }
        assert!(
            Violation::from_json(
                &text.replace(r#""check":"#, r#""check":"x","check":"#),
                &context
            )
            .is_err()
        );
    }
}
