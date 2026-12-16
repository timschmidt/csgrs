//! Measure full drill spacing on a sparse board with a small cluster.
//! Each call includes drill copying, index construction, candidate selection
//! and any surviving pair checks. The timer excludes fixture construction.

use std::hint::black_box;
use std::time::Instant;

use hyperdrc::checks::drill_spacing;
use hyperdrc::kicad::DrillFeature;
use hyperdrc::scalar::scalar;

/// Check 10,003 drills with 0.2 mm clearance once with debug assertions and
/// 200 times otherwise. Sum all findings across iterations. Even the closest
/// centers are 1 mm apart, so the minimum edge gap is 0.6 mm.
fn main() {
    let mut drills = (0..10_000)
        .map(|index| {
            let x = (index % 100) as i64 * 10;
            let y = (index / 100) as i64 * 10;
            drill(x, y)
        })
        .collect::<Vec<_>>();

    // The three closer drills remain outside the clearance even along one axis.
    drills.extend([
        drill(2_000, 2_000),
        drill(2_000, 2_001),
        drill(2_001, 2_000),
    ]);

    let clearance = scalar("0.2");
    let iterations = if cfg!(debug_assertions) { 1 } else { 200 };
    let started = Instant::now();
    let mut finding_count = 0_usize;
    for _ in 0..iterations {
        finding_count += black_box(drill_spacing(
            black_box(&drills),
            black_box(&[]),
            black_box(&clearance),
        ))
        .len();
    }

    println!(
        "drill_spacing_10k iterations={iterations} findings={finding_count} ms={:.3}",
        started.elapsed().as_secs_f64() * 1_000.0
    );
    assert_eq!(finding_count, 0, "all drill pairs clear the spacing rule");
}

/// Place a plated 0.4 mm drill without a net at integer millimeter coordinates.
fn drill(x_millimeters: i64, y_millimeters: i64) -> DrillFeature {
    DrillFeature {
        location: [
            scalar(&x_millimeters.to_string()),
            scalar(&y_millimeters.to_string()),
        ],
        diameter: scalar("0.4"),
        net: None,
        plated: true,
    }
}
