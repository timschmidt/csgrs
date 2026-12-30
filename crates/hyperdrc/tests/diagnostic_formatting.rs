//! Exercise scalar diagnostics on public checks with logging enabled and disabled.

use hyperdrc::{Scalar, kicad::BoardModel};
use std::sync::{Arc, Mutex, atomic::AtomicBool};

/// In-memory trace sink. Its lock separates messages across level changes.
struct Logger(
    /// Formatted messages in the order received since the last reset.
    Mutex<Vec<String>>,
);
impl log::Log for Logger {
    /// Accept any metadata allowed by the process level filter.
    fn enabled(&self, _: &log::Metadata<'_>) -> bool {
        true
    }
    /// Format immediately to exercise scalar rendering while the check runs.
    fn log(&self, record: &log::Record<'_>) {
        self.0.lock().unwrap().push(format!("{}", record.args()));
    }
    /// Every record is already in memory.
    fn flush(&self) {}
}
/// One sink installed once by the only test in this integration binary.
static LOGGER: Logger = Logger(Mutex::new(Vec::new()));

/// An exact zero that no retained scalar relation proves. The scalar layer
/// now proves sin(a)^2 + cos(a)^2 = 1, so use the angle-addition identity.
fn unresolved_zero() -> Scalar {
    (Scalar::e() + Scalar::one()).sin()
        - Scalar::e().sin() * Scalar::one().cos()
        - Scalar::e().cos() * Scalar::one().sin()
}

/// Check cold and prepared unknown, cancelled and tiny positive values.
/// Every empty-board screen should stay clear at both log levels. Only
/// trace mode may emit the expected scalar value or refusal label.
#[test]
fn tracing_preserves_readiness_results_and_exposes_unavailable_values() {
    log::set_logger(&LOGGER).unwrap();
    let board = BoardModel {
        source: "diagnostic-control".to_owned(),
        copper: Vec::new(),
        drills: Vec::new(),
        board_outline: None,
        panel_features: None,
    };
    let layers = ["F.Cu".to_owned()];
    let ordinary: Scalar = "0.15".parse().unwrap();
    let mut aborted = Scalar::pi();
    aborted.abort(Arc::new(AtomicBool::new(true)));
    for (value, expected) in [
        (unresolved_zero(), "[UnknownZero]"),
        (aborted, "[Cancelled]"),
        ("1e-40".parse().unwrap(), "1.000000"),
    ] {
        for prepared in [false, true] {
            if prepared {
                let _ = value.certified_rational_interval(-512);
            }
            for operation in 0..9 {
                for level in [log::LevelFilter::Off, log::LevelFilter::Trace] {
                    LOGGER.0.lock().unwrap().clear();
                    log::set_max_level(level);
                    let findings = match operation {
                        0 => hyperdrc::checks::switch_node_keepout_readiness(
                            &board,
                            &layers,
                            value.clone(),
                            &ordinary,
                        ),
                        1 => hyperdrc::checks::inductor_copper_keepout_readiness(
                            &board,
                            &layers,
                            value.clone(),
                            &ordinary,
                        ),
                        2 => hyperdrc::checks::via_in_pad_readiness(&board, &layers, &value),
                        3 => hyperdrc::checks::component_spacing_readiness(
                            &board, &layers, &value, &ordinary,
                        ),
                        4 => hyperdrc::checks::connector_rework_clearance_readiness(
                            &board, &layers, &value, &ordinary,
                        ),
                        5 => hyperdrc::checks::pad_pair_asymmetry_readiness(
                            &board, &layers, &value, &ordinary, &ordinary,
                        ),
                        6 => hyperdrc::checks::fiducial_readiness(&board, &layers, &value),
                        7 => hyperdrc::checks::fiducial_keepout_readiness(
                            &board, &layers, &value, &ordinary,
                        ),
                        _ => hyperdrc::checks::conformal_coating_keepout_readiness(
                            &board, &layers, &value, &ordinary,
                        ),
                    };
                    assert!(findings.is_empty(), "{findings:?}");
                    let logs = LOGGER.0.lock().unwrap();
                    if level == log::LevelFilter::Off {
                        assert!(logs.is_empty());
                    } else {
                        assert!(logs.iter().any(|line| line.contains(expected)), "{logs:?}");
                    }
                }
            }
        }
    }
    log::set_max_level(log::LevelFilter::Off);
}
