//! Process-boundary source replay followed by exact width reconstruction and selection.
//!
//! The parent sends JSON source vectors to a child running this same test. Width arrays
//! are then serialized/reloaded within the child; they are not the process payload.
//! A readable preexisting marker selects child assertions directly. The harness captures
//! child output and requires success and a receipt for each original source.

#![cfg(all(feature = "fixed", feature = "serde"))]
#[cfg(feature = "float-enclosure")]
#[path = "support/ieee.rs"]
mod ieee;
#[path = "support/replay.rs"]
mod replay;
use hyperlattice_interval::{
    IntervalVector,
    hyperinterval::{FixedInterval, FixedWidth, IntervalError},
};
/// Signed 64-bit endpoints at 63 fractional bits for the process payload.
type I = FixedInterval<i64, 63>;
#[test]
/// Launch a child when the marker is absent, otherwise validate the supplied source JSON.
/// The fixed source must re-encode identically and select its full-range second lane;
/// reloaded unsigned widths preserve order and fail signed projection when too large.
/// With float-enclosure, a second environment payload supplies f64 endpoint definitions:
/// exact widths remain ordered even though their rounded enclosures are equal.
/// An unqualified receiver must reject those same finite endpoint encodings.
/// The parent reports captured output on failure;
/// external environment setup determines whether a new process is actually launched.
fn fresh_process_replay_preserves_exact_widths_and_selection() {
    /// Fully qualified child test filter used in the completion receipt.
    const CASE: &str = "fresh_process_replay_preserves_exact_widths_and_selection";
    /// Environment marker and exact fixed-vector payload selecting the child branch.
    const KEY: &str = "HYPERLATTICE_WIDTH_REPLAY";
    if let Ok(payload) = std::env::var(KEY) {
        let source: IntervalVector<I, 2> = serde_json::from_str(&payload).unwrap();
        assert_eq!(serde_json::to_string(&source).unwrap(), payload);
        assert_eq!(source.widest_axis(&mut ()).unwrap(), Some(1));
        let widths = source.widths(&mut ()).unwrap().unwrap();
        let text = serde_json::to_string(&widths).unwrap();
        let replay: [FixedWidth<63>; 2] = serde_json::from_str(&text).unwrap();
        assert_eq!(replay, widths);
        assert_eq!(replay[1].numerator(), u64::MAX);
        assert!(replay[1] > replay[0]);
        assert_eq!(replay[1].to_interval(), Err(IntervalError::Overflow));
        #[cfg(feature = "float-enclosure")]
        {
            use hyperlattice_interval::hyperinterval::{F64Enclosure as F, F64Width};
            let payload = std::env::var("HYPERLATTICE_FLOAT_WIDTH_REPLAY").unwrap();
            assert_eq!(
                serde_json::from_str::<[(u64, u64); 2]>(&payload).unwrap(),
                [(2, 1_f64.to_bits()), (1, 1_f64.to_bits())]
            );
            let replay = serde_json::from_str::<IntervalVector<F, 2>>(&payload);
            if ieee::qualified() {
                let replay = replay.unwrap();
                assert_eq!(replay.widest_axis(&mut ()).unwrap(), Some(1));
                let text =
                    serde_json::to_string(&replay.widths(&mut ()).unwrap().unwrap()).unwrap();
                let widths: [F64Width; 2] = serde_json::from_str(&text).unwrap();
                assert!(widths[1] > widths[0]);
                assert_eq!(
                    widths[0].enclosure().unwrap(),
                    widths[1].enclosure().unwrap()
                );
            } else {
                assert!(
                    replay
                        .unwrap_err()
                        .to_string()
                        .contains(&IntervalError::UnqualifiedEnvironment.to_string())
                );
            }
            replay::confirm(CASE, "HYPERLATTICE_FLOAT_WIDTH_REPLAY", &payload);
        }
        replay::confirm(CASE, KEY, &payload);
        return;
    }
    let source =
        IntervalVector::new([I::new(-1, 1).unwrap(), I::new(i64::MIN, i64::MAX).unwrap()]).unwrap();
    replay::run(
        CASE,
        &[
            (KEY, serde_json::to_string(&source).unwrap()),
            #[cfg(feature = "float-enclosure")]
            ("HYPERLATTICE_FLOAT_WIDTH_REPLAY", {
                use hyperlattice_interval::hyperinterval::F64Enclosure as F;
                if ieee::qualified() {
                    let source = IntervalVector::new([
                        F::new(f64::from_bits(2), 1.).unwrap(),
                        F::new(f64::from_bits(1), 1.).unwrap(),
                    ])
                    .unwrap();
                    serde_json::to_string(&source).unwrap()
                } else {
                    serde_json::to_string(&[(2_u64, 1_f64.to_bits()), (1, 1_f64.to_bits())])
                        .unwrap()
                }
            }),
        ],
    );
}
