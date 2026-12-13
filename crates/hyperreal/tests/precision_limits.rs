//! Isolate cold and warm pi/tau precision boundaries from the process-wide constant caches.

use hyperreal::Computable;
use num::{BigInt, Zero};

/// Run each constant in a fresh process so neither starts with cached digits.
#[test]
fn shared_constants_answer_cold_maximum_precision() {
    /// Select the child constant without affecting any other test process.
    const CHILD: &str = "HYPERREAL_PRECISION_BOUNDARY_CHILD";
    if let Ok(constant) = std::env::var(CHILD) {
        let value = match constant.as_str() {
            "pi" => Computable::pi(),
            "tau" => Computable::tau(),
            _ => panic!("unexpected precision probe constant"),
        };
        assert!((BigInt::zero()..=BigInt::from(1)).contains(&value.approx(i32::MAX)));
        return;
    }

    // Other tests can warm the process-wide caches and hide a cold lookup
    // overflow. Each constant therefore runs in its own fresh test process.
    for constant in ["pi", "tau"] {
        let status = std::process::Command::new(std::env::current_exe().unwrap())
            .args([
                "--exact",
                "shared_constants_answer_cold_maximum_precision",
                "--test-threads=1",
            ])
            .env(CHILD, constant)
            .status()
            .expect("run the cold precision probe");
        assert!(status.success(), "cold {constant} approximation failed");
    }
}

/// Demanding tau below the finest pi grid must leave its shared cache usable at ordinary precision.
#[test]
fn tau_finest_demand_cannot_publish_wrapped_pi_digits() {
    /// Select a fresh child process and its pi cache state.
    const CHILD: &str = "HYPERREAL_FINEST_TAU_CHILD";
    if let Ok(state) = std::env::var(CHILD) {
        if state == "warm" {
            let _ = Computable::pi().approx(-64);
        }
        let tau = Computable::tau();
        assert!(std::panic::catch_unwind(|| tau.approx(i32::MIN)).is_err());
        // 6.28318 < tau < 6.28319. At grid 1/256 only these samples are within one unit.
        let sample = tau.approx(-8);
        assert!(sample == 1608.into() || sample == 1609.into());
        return;
    }
    for state in ["cold", "warm"] {
        let status = std::process::Command::new(std::env::current_exe().unwrap())
            .args([
                "--exact",
                "tau_finest_demand_cannot_publish_wrapped_pi_digits",
            ])
            .env(CHILD, state)
            .status()
            .unwrap();
        assert!(status.success(), "{state} pi cache");
    }
}
