//! Native JSON replay of a pending circuit event and a seeded draw with retained provenance.
#![cfg(feature = "interchange")]

use hypercircuit::{
    CircuitEventAgenda, CircuitEventCause, CircuitEventKind, CircuitEventPhase,
    CircuitEventRequest, CircuitEventTarget, CircuitId, Real, StochasticStream,
};

/// Preserve a topology event, its authored cause and agenda fingerprint across replay.
/// The one-draw stream must also pass its own provenance verification after decoding.
#[test]
fn agenda_and_stochastic_provenance_round_trip_without_fingerprint_drift() {
    let mut agenda = CircuitEventAgenda::new(Real::zero());
    agenda
        .schedule(CircuitEventRequest {
            time: Real::one(),
            phase: CircuitEventPhase::Topology,
            source: Some(CircuitEventTarget::External("trace".into())),
            target: CircuitEventTarget::Circuit(CircuitId::new("root").unwrap()),
            kind: CircuitEventKind::ProtectionState { active: true },
            cause: CircuitEventCause::Authored {
                provenance: "round-trip-test".into(),
            },
        })
        .unwrap();
    let fingerprint = agenda.fingerprint();
    let encoded = serde_json::to_string(&agenda).unwrap();
    let decoded: CircuitEventAgenda = serde_json::from_str(&encoded).unwrap();
    assert_eq!(decoded, agenda);
    assert_eq!(decoded.fingerprint(), fingerprint);

    let mut stream = StochasticStream::new(17);
    stream.draw_unit("threshold-noise").unwrap();
    let encoded = serde_json::to_string(&stream).unwrap();
    let decoded: StochasticStream = serde_json::from_str(&encoded).unwrap();
    assert_eq!(decoded, stream);
    assert!(decoded.verify().is_ok());
}

/// Invalid state must not produce the next draw before the consumer
/// checks replay. Preserve the seed-zero mapping and the exact dyadic.
#[test]
fn restored_stream_replays_before_accepting_new_draws() {
    let mut stream = StochasticStream::new(0);
    let first = stream.draw_unit("first").unwrap();
    assert_eq!(first.raw, 0x0d83_b3e2_9a21_487a);
    assert_eq!(
        first.value,
        (Real::from(0x0d83_b3e2_u64) / Real::from(1_u64 << 32)).unwrap()
    );
    let saved = serde_json::to_value(&stream).unwrap();
    for (key, bad) in [("state", 0), ("draw_index", 0), ("seed", 1)] {
        let mut altered = saved.clone();
        altered[key] = serde_json::json!(bad);
        assert!(
            serde_json::from_value::<StochasticStream>(altered).is_err(),
            "accepted {key}"
        );
    }
    let mut altered = saved.clone();
    altered["samples"][0]["raw"] = serde_json::json!(1);
    assert!(serde_json::from_value::<StochasticStream>(altered).is_err());
    let mut restored = serde_json::from_value::<StochasticStream>(saved).unwrap();
    assert_eq!(
        restored.draw_unit("second").unwrap(),
        stream.draw_unit("second").unwrap()
    );
    restored.verify().unwrap();
}
