//! The original second-chamfer scalar replays without coordinate projection.
/// Decode the checked-in graph of native and selected field definitions.
#[path = "support/selected_polynomial_replay.rs"]
#[allow(dead_code)]
mod codec;
/// Supply exact ratio controls and count policy-authorized approximations.
#[path = "support/recursive_quadratic.rs"]
#[allow(dead_code)]
mod support;
use hyperreal::{Real, RealSign};
use hypersolve::classification::Classification;
use hypersolve::work_budget::{WorkBudget, with_budget};

/// Extract a completed sign, bound or replay while retaining diagnostics on failure.
fn decided<T: std::fmt::Debug>(value: Classification<T>) -> T {
    match value {
        Classification::Decided(value) => value,
        other => panic!("expected exact completion: {other:?}"),
    }
}

/// Replay the second chamfer in a fresh authority, exhaust its first enclosure and
/// retry against independent dyadic bounds. The native parent checks a receipt
/// printed by the child only after all original graph and sign checks pass.
#[test]
fn second_chamfer_scalar_enclosure_keeps_its_selected_graph() {
    let graph = codec::decode(include_str!("fixtures/selected_chamfer_enclosure.json"));
    let policy = support::TestContext::approximate();
    let values = decided(graph.replay(10000, &policy).unwrap());
    assert_eq!(values.len(), 1);
    let value = &values[0];
    let refused = with_budget(WorkBudget::ZERO, || value.enclosed(&policy).unwrap());
    assert_eq!(
        refused.result.unwrap_err().kind(),
        hypersolve::work_budget::WorkKind::RootRefinement
    );
    let retry = with_budget(
        WorkBudget {
            refinements: 10000,
            promotions: 0,
        },
        || {
            let enclosure = decided(value.enclosed(&policy).unwrap());
            assert_eq!(enclosure.interval().lower, Real::from(-1));
            assert_eq!(enclosure.interval().upper, Real::zero());
            let refined = decided(enclosure.refined(4, &policy).unwrap());
            // An independent exact rational interval replay of the original
            // native cubic and selected degrees 2/6/6 places this value here.
            assert_eq!(refined.interval().lower, support::fraction(-15, 16));
            assert_eq!(refined.interval().upper, support::fraction(-7, 8));
            assert!(refined.value().field().shares_authority(value.field()));
            assert_eq!(decided(value.sign(&policy).unwrap()), RealSign::Negative);
            assert_eq!(
                decided(
                    value
                        .add(&value.field().constant(Real::one()).unwrap())
                        .unwrap()
                        .sign(&policy)
                        .unwrap()
                ),
                RealSign::Positive
            );
        },
    );
    assert!(retry.result.is_ok());
    assert_eq!(policy.approximations(), 0);
    /// Prevent recursive spawning inside the replay child.
    const CHILD: &str = "HYPERSOLVE_CHAMFER_ENCLOSURE_CHILD";
    /// Libtest filter for the replayed source and expected receipt.
    const CASE: &str = "second_chamfer_scalar_enclosure_keeps_its_selected_graph";
    /// Emitted after strict replay of the sign, enclosure, refinement and shared field.
    const RECEIPT: &str = "second chamfer replayed in [-15/16, -7/8]";
    if std::env::var_os(CHILD).is_some() {
        println!("{RECEIPT}");
    } else {
        let child = std::process::Command::new(replay_binary::path().unwrap())
            .args(["--exact", CASE, "--nocapture"])
            .env(CHILD, "1")
            .output()
            .unwrap();
        let stdout = String::from_utf8_lossy(&child.stdout);
        assert!(
            child.status.success()
                && replay_record::unique(&stdout, CASE, RECEIPT) == Some(RECEIPT),
            "missing successful chamfer replay\n{stdout}\n{}",
            String::from_utf8_lossy(&child.stderr)
        );
    }
}

/// Resolve the executable used for the independent replay.
#[path = "support/replay_binary.rs"]
mod replay_binary;

/// Read the single completion record from either libtest output layout.
#[path = "support/replay_record.rs"]
mod replay_record;
