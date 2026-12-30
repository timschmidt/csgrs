//! Check fresh-process replay failures with real libtest output and exit status.
#![cfg(not(target_arch = "wasm32"))]

#[path = "support/child.rs"]
mod child;

/// Emit controlled confirmations in each receiver. The parent must reject
/// missing, wrong, repeated or conflicting receipts and late failure.
#[test]
fn receiver_must_complete_exactly_once() {
    /// Choose a worker response without affecting any other test process.
    const MODE: &str = "HYPERCURVE_REPLAY_RECEIPT_TEST";
    /// Only this entire line identifies the requested input.
    const EXPECTED: &str = "verified replay target";
    if let Ok(mode) = std::env::var(MODE) {
        match mode.as_str() {
            "wrong" => println!("\nverified replay other"),
            "suffix" => println!("\nwrong {EXPECTED}"),
            "duplicate" => println!("\n{EXPECTED}\n{EXPECTED}"),
            "conflict" => println!("\n{EXPECTED}\nverified replay other"),
            "success" => println!("\n{EXPECTED}"),
            "late" => {
                println!("\n{EXPECTED}");
                panic!("failed after confirmation");
            }
            _ => unreachable!(),
        }
        return;
    }

    let run = |mode| {
        let test = if mode == "missing" {
            "absent_receiver"
        } else {
            "receiver_must_complete_exactly_once"
        };
        let output = child::command(test).env(MODE, mode).output().unwrap();
        assert_eq!(output.status.success(), mode != "late");
        std::panic::catch_unwind(|| child::require(output, EXPECTED))
    };
    for (mode, reason) in [
        ("missing", "missing child replay receipt"),
        ("wrong", "missing child replay receipt"),
        ("suffix", "missing child replay receipt"),
        ("duplicate", "ambiguous child replay receipt"),
        ("conflict", "ambiguous child replay receipt"),
        ("late", "failed after confirmation"),
    ] {
        let failure = run(mode).expect_err(mode);
        assert!(
            failure.downcast_ref::<String>().unwrap().contains(reason),
            "{mode}"
        );
    }
    run("success").unwrap();
}
