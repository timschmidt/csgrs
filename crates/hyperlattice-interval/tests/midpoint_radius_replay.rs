//! Fresh-process replay of retained interval bounds whose half projections have limits.
//!
//! The parent sends fixed, optional IEEE and optional dyadic source definitions as
//! JSON environment payloads. A readable preexisting marker selects child checks
//! directly, so environment setup controls whether a new process is launched.
//! The parent captures output and requires successful exit and a receipt for each original
//! payload. Projection errors do not replace retained sources.

#![cfg(all(feature = "fixed", feature = "serde"))]
#[cfg(feature = "float-enclosure")]
#[path = "support/ieee.rs"]
mod ieee;
#[path = "support/replay.rs"]
mod replay;
use hyperlattice_interval::{
    IntervalLatticeError, IntervalVector, MidpointRadiusVector,
    hyperinterval::{FixedInterval, IntervalError},
};
/// Signed 64-bit endpoint grid used by the mandatory fixed-vector payload.
type I = FixedInterval<i64, 63>;

/// Binary64 endpoint encodings of the least positive subnormal interval and the full finite range.
#[cfg(feature = "float-enclosure")]
const FLOAT_BOUNDS: [[(u64, u64); 2]; 1] = [[(0, 1), (f64::MIN.to_bits(), f64::MAX.to_bits())]];

/// Validate the original wire endpoints before exercising the receiving backend.
#[cfg(feature = "float-enclosure")]
fn check_float_replay(payload: &str) {
    use hyperlattice_interval::{
        IntervalMatrix, MidpointRadiusMatrix, hyperinterval::F64Enclosure as F,
    };
    assert_eq!(
        serde_json::from_str::<[[(u64, u64); 2]; 1]>(payload).unwrap(),
        FLOAT_BOUNDS
    );
    let form = serde_json::from_str::<MidpointRadiusMatrix<F, 1, 2>>(payload);
    if !ieee::qualified() {
        assert!(
            form.unwrap_err()
                .to_string()
                .contains(&IntervalError::UnqualifiedEnvironment.to_string())
        );
        return;
    }
    let form = form.unwrap();
    assert_eq!(serde_json::to_string(&form).unwrap(), payload);
    let tiny = F::new(0., f64::from_bits(1)).unwrap();
    assert_eq!(
        form.radius_enclosure(&mut ()).unwrap().rows().unwrap()[0],
        [tiny, F::point(f64::MAX).unwrap()]
    );
    let source = form.into_intervals();
    assert_eq!(
        source.rows().unwrap()[0],
        [tiny, F::new(-f64::MAX, f64::MAX).unwrap()]
    );
    let restored: IntervalMatrix<F, 1, 2> =
        serde_json::from_str(&serde_json::to_string(&source).unwrap()).unwrap();
    assert_eq!(restored.intersection(&source, &mut ()).unwrap(), source);
    assert_eq!(
        restored
            .midpoint_radius()
            .midpoint_enclosure(&mut ())
            .unwrap()
            .rows()
            .unwrap()[0],
        [tiny, F::point(0.).unwrap()]
    );
}

/// Replay the portable finite endpoint payload on receivers with and without the IEEE opt-in.
#[cfg(feature = "float-enclosure")]
#[test]
fn binary64_replay_checks_the_receiving_environment() {
    check_float_replay(&serde_json::to_string(&FLOAT_BOUNDS).unwrap());
}

#[test]
/// Spawn the same exact-filtered test, or validate payloads in its child branch.
/// Fixed replay checks identical encoding, an off-grid midpoint, typed radius overflow
/// and subsequent exact width selection. Optional f64 matrix replay checks identical
/// encoding, a maximal finite radius, reconstructed-source intersection and a
/// nonsingleton midpoint enclosure on a qualified receiver. An unqualified receiver
/// must reject the same finite endpoint bytes. Optional minimum-exponent dyadic replay checks
/// identical encoding, outward midpoint neighbors and an exact source width.
/// No materialized half coordinates or live projection caches cross the process boundary.
fn retained_halves_replay_in_a_fresh_process() {
    /// Fully qualified child test filter used in the completion receipt.
    const CASE: &str = "retained_halves_replay_in_a_fresh_process";
    /// Mandatory fixed-source payload; a readable value selects the child validation branch.
    const KEY: &str = "HYPERLATTICE_MIDPOINT_RADIUS_REPLAY";
    if let Ok(payload) = std::env::var(KEY) {
        let form: MidpointRadiusVector<I, 2> = serde_json::from_str(&payload).unwrap();
        assert_eq!(serde_json::to_string(&form).unwrap(), payload);
        assert_eq!(
            form.midpoint_enclosure(&mut ()).unwrap().lanes().unwrap(),
            &[I::new(0, 1).unwrap(), I::new(-1, 0).unwrap()]
        );
        assert_eq!(
            form.radius_enclosure(&mut ()),
            Err(IntervalLatticeError::Scalar(IntervalError::Overflow))
        );
        let source = form.into_intervals();
        assert_eq!(
            source.lanes().unwrap(),
            &[I::new(0, 1).unwrap(), I::new(i64::MIN, i64::MAX).unwrap()]
        );
        assert_eq!(source.widest_axis(&mut ()).unwrap(), Some(1));
        assert_eq!(
            source.widths(&mut ()).unwrap().unwrap()[1].numerator(),
            u64::MAX
        );
        #[cfg(feature = "float-enclosure")]
        {
            let payload = std::env::var("HYPERLATTICE_MIDPOINT_RADIUS_FLOAT").unwrap();
            check_float_replay(&payload);
            replay::confirm(CASE, "HYPERLATTICE_MIDPOINT_RADIUS_FLOAT", &payload);
        }
        #[cfg(feature = "dyadic")]
        {
            use hyperlattice_interval::hyperinterval::{DyadicBudget, DyadicInterval as D};
            let payload = std::env::var("HYPERLATTICE_MIDPOINT_RADIUS_DYADIC").unwrap();
            let form: MidpointRadiusVector<D, 1> = serde_json::from_str(&payload).unwrap();
            assert_eq!(serde_json::to_string(&form).unwrap(), payload);
            let midpoint = form
                .midpoint_enclosure(&mut DyadicBudget::new(32, 1000))
                .unwrap();
            let source = form.into_intervals();
            assert_eq!(
                source.lanes().unwrap(),
                &[D::new(1.into(), 2.into(), i32::MIN).unwrap()]
            );
            assert_eq!(midpoint, source);
            assert_eq!(
                source
                    .widths(&mut DyadicBudget::new(32, 1000))
                    .unwrap()
                    .unwrap()[0],
                D::point(1.into(), i32::MIN).unwrap()
            );
            replay::confirm(CASE, "HYPERLATTICE_MIDPOINT_RADIUS_DYADIC", &payload);
        }
        replay::confirm(CASE, KEY, &payload);
        return;
    }
    let form = IntervalVector::new([I::new(0, 1).unwrap(), I::new(i64::MIN, i64::MAX).unwrap()])
        .unwrap()
        .midpoint_radius();
    replay::run(
        CASE,
        &[
            (KEY, serde_json::to_string(&form).unwrap()),
            #[cfg(feature = "float-enclosure")]
            ("HYPERLATTICE_MIDPOINT_RADIUS_FLOAT", {
                use hyperlattice_interval::{IntervalMatrix, hyperinterval::F64Enclosure as F};
                if ieee::qualified() {
                    let form = IntervalMatrix::new([[
                        F::new(0., f64::from_bits(1)).unwrap(),
                        F::new(-f64::MAX, f64::MAX).unwrap(),
                    ]])
                    .unwrap()
                    .midpoint_radius();
                    serde_json::to_string(&form).unwrap()
                } else {
                    serde_json::to_string(&FLOAT_BOUNDS).unwrap()
                }
            }),
            #[cfg(feature = "dyadic")]
            ("HYPERLATTICE_MIDPOINT_RADIUS_DYADIC", {
                use hyperlattice_interval::hyperinterval::DyadicInterval as D;
                let form = IntervalVector::new([D::new(1.into(), 2.into(), i32::MIN).unwrap()])
                    .unwrap()
                    .midpoint_radius();
                serde_json::to_string(&form).unwrap()
            }),
        ],
    );
}
