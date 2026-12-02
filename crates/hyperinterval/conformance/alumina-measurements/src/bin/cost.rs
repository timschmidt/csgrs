//! Time repeated construction and destruction of exact unit-bearing measurements.

use alumina_interface_core::{BoundedMeasurement, Millimetres};
use interval_measurement_conformance::sample;
use std::{hint::black_box, time::Instant};
#[path = "../../../../../hyperlattice-interval/conformance/allocations.rs"]
mod allocations;

/// Run 32 warmups per fixture and report 20 samples of 512 calls, including
/// rejected calls for the negative radius. The clock includes counter setup and
/// reads. Input clones and result drops are counted, while fixture creation and
/// printing are outside each timed scope. Allocation bytes are cumulative requests.
fn main() {
    println!("fixture,sample,completed,elapsed_ns,allocation_calls,allocated_bytes");
    for index in 0..8 {
        let (n, u) = sample(index);
        for _ in 0..32 {
            let _ = black_box(BoundedMeasurement::<Millimetres>::from_nominal_uncertainty(
                n.clone(),
                u.clone(),
            ));
        }
        for iteration in 0..20 {
            let start = Instant::now();
            let (_, calls, bytes) = allocations::measure(|| {
                for _ in 0..512 {
                    let result = BoundedMeasurement::<Millimetres>::from_nominal_uncertainty(
                        black_box(n.clone()),
                        black_box(u.clone()),
                    );
                    let _ = black_box(result);
                }
            });
            println!(
                "{index},{iteration},512,{},{calls},{bytes}",
                start.elapsed().as_nanos()
            );
        }
    }
}
