//! Dense MNA replay cannot publish an acceptance without storage for the proof.

#[path = "../../hypermesh/src/test_allocation.rs"]
mod test_allocation;

use hypercircuit::{CircuitError, LinearMnaSystem, NetId, Real};
use std::alloc::Layout;

/// Ordered names avoid duplicate-check scratch. Deny the exact residual
/// slots and the sign table separately, then check the original equations.
#[test]
fn replay_storage_and_retry() {
    use hypersolve::residual_replay::DenseResidualReplayRow;
    let names = (0..7)
        .map(|i| NetId::new(format!("v{i}")).unwrap())
        .collect();
    let mut system = LinearMnaSystem::from_stamps(names, &[]).unwrap();
    for i in 0..7 {
        system.matrix[i][i] = Real::one();
        system.rhs[i] = Real::from(i as i32);
    }
    let replay = || system.replay_candidate(&system.rhs);
    for layout in [
        Layout::array::<Real>(7),
        Layout::array::<DenseResidualReplayRow>(7),
    ] {
        assert_eq!(
            test_allocation::refuse(Some(layout.unwrap()), 0, replay),
            Err(CircuitError::ReplayStorageUnavailable)
        );
    }
    let retry = replay().unwrap();
    assert!(retry.accepted);
    assert_eq!(retry.residuals, vec![Real::zero(); 7]);
}
