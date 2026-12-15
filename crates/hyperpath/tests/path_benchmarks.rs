//! Exercise benchmark acceptance checks under the ordinary integration harness.

#[path = "../benches/path_predicates/mod.rs"]
mod workloads;

use std::collections::BTreeSet;

/// Collect labels so a repeated registration cannot hide a lost workload.
struct Replay {
    /// Names seen in this traversal of the benchmark fixtures.
    names: BTreeSet<&'static str>,
}

/// Run every case once, without Criterion filters or sampling.
impl workloads::Cases for Replay {
    /// Evaluate the same closure as Criterion and check its unmodified output.
    fn case<T>(&mut self, name: &'static str, run: impl Fn() -> T, check: impl FnOnce(&T)) {
        assert!(self.names.insert(name), "duplicate benchmark {name}");
        eprintln!("checking {name}");
        check(&run());
    }
}

/// Cover the original 194 inputs and both acceptance counterparts. In
/// particular, a valid report on the wrong PH endpoint or a disallowed
/// blind via must never qualify as a successfully certified construction.
#[test]
fn every_path_workload_checks_its_advertised_outcome() {
    let mut replay = Replay {
        names: BTreeSet::new(),
    };
    workloads::register(&mut replay);
    assert_eq!(replay.names.len(), 196);
}
