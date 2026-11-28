//! Isolate process-wide allocation counts while exercising the public JSON report.
use perf_atlas::{Atlas, Config, CountingAllocator, Outcome};
use std::{cell::RefCell, rc::Rc};

/// Count requested heap bytes for this single-test executable.
#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

/// Keep the input cache alive until the measured result is destroyed.
struct FailedCall(
    /// Shared allocation slot owned by the input across result destruction.
    Rc<RefCell<Vec<u8>>>,
);

/// Report an ordinary failure with a heap-allocated explanation.
impl Outcome for FailedCall {
    /// Request a diagnostic so its allocation spans destruction of the result.
    fn succeeded(&self) -> bool {
        false
    }

    /// Supply a heap-backed message with a known size for the report writer.
    fn reason(&self) -> Option<String> {
        Some("x".repeat(8192))
    }
}

/// Charge allocation performed during result destruction to the operation.
impl Drop for FailedCall {
    /// Install an independently sized allocation that survives in the input.
    fn drop(&mut self) {
        *self.0.borrow_mut() = vec![0; 4096];
    }
}

/// Account for bytes released by the callback and installed by its destructor.
/// Reason text and diagnostic counter storage belong to the report itself.
#[test]
fn residue_combines_callback_and_drop_deltas_before_clamping() {
    let path = std::env::temp_dir().join(format!("atlas-windows-{}.json", std::process::id()));
    let mut atlas = Atlas::new(
        "residue",
        Config {
            resources: true,
            stack_reserve: 1 << 20,
            ..Config::quick()
        },
        Some(path.to_str().unwrap().to_owned()),
    );
    atlas.counter("constant", || 7);
    atlas.operation(
        "heap",
        "replace",
        "bytes",
        "replace input buffer during drop",
    );
    atlas.sweep(
        "sizes",
        &[0., 2048., 8192.],
        |n, _| Rc::new(RefCell::new(vec![0; n as usize])),
        |cache| {
            drop(cache.take());
            FailedCall(Rc::clone(cache))
        },
    );
    atlas.finish();
    let json = std::fs::read_to_string(&path).unwrap();
    std::fs::remove_file(path).unwrap();
    let residues: Vec<u64> = json
        .split("\"residue\":")
        .skip(1)
        .map(|tail| tail.split_once(',').unwrap().0.parse().unwrap())
        .collect();
    assert_eq!(residues, [4096, 2048, 0]);
}
