//! Verify the JSON diagnostics for callback-defined qualifications in sweep and fuzz
//! samples. The labels identify the inspected call and its nested outcome. They
//! are fixtures for reporting and do not certify any numerical result.
use perf_atlas::{Atlas, Config, CountingAllocator, Outcome, Shaped};

/// Enable heap observations in this isolated test process.
#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

/// A completed result with a caller-defined success qualification.
struct Receipt(
    /// Stable label emitted for this observation.
    &'static str,
);

impl Outcome for Receipt {
    /// The qualification describes a completed operation.
    fn succeeded(&self) -> bool {
        true
    }

    /// Preserve the caller's observation verbatim in the point record.
    fn success_note(&self) -> Option<String> {
        Some(self.0.to_owned())
    }
}

/// A tuple, vector and shape adapter preserve both notes in order. Timing inspects
/// the first probe while resource measurement inspects the call after warm-up.
#[test]
fn successful_points_retain_composed_notes_in_both_modes() {
    for resources in [false, true] {
        let path = std::env::temp_dir().join(format!(
            "atlas-note-{}-{resources}.json",
            std::process::id()
        ));
        let mut atlas = Atlas::new(
            "notes",
            Config {
                resources,
                fuzz_per_magnitude: 1,
                stack_reserve: 1 << 20,
                ..Config::quick()
            },
            Some(path.to_str().unwrap().to_owned()),
        );
        atlas.operation("test", "compose", "items", "one call with two receipts");
        for fuzz in [false, true] {
            let mut calls = 0;
            let run = |_: &()| {
                calls += 1;
                let current = if calls == 1 { "first" } else { "later" };
                Shaped::new((Receipt(current), vec![Receipt("approximate")]), |_| None)
            };
            if fuzz {
                atlas.fuzz("receipts", &[1.], |_, _| (), run);
            } else {
                atlas.sweep("receipts", &[1.], |_, _| (), run);
            }
        }
        atlas.finish();
        let bytes = std::fs::read(&path).unwrap();
        std::fs::remove_file(path).unwrap();
        let json: serde_json::Value = serde_json::from_slice(&bytes).unwrap();
        for method in ["series", "fuzz"] {
            let points = json["operations"][0][method][0]["points"]
                .as_array()
                .unwrap();
            assert_eq!(points.len(), 1);
            let point = &points[0];
            assert!(matches!(point[5].as_str(), Some("ok" | "single")));
            assert_eq!(
                point[6],
                if resources {
                    "later, approximate"
                } else {
                    "first, approximate"
                }
            );
            if resources {
                assert_eq!(point[7]["succeeded"], true);
            }
        }
    }
}
