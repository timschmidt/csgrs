//! Isolated allocator instrumentation for every comparable operation plus
//! retained-geometry size sweeps on Linux. The parent starts a fresh process
//! per library and configuration. Each child samples construction, repeated
//! execution and teardown separately. Requested payload bytes omit allocator
//! overhead. Process memory includes runtime and instrumentation costs.
//!
//! Scaling rows check every generated answer. Catalog rows measure the
//! individual runner contracts, which vary in the evidence they check.
//! The TSV checksum is local to its runner and cannot certify agreement.
//! Counters assume traffic fits u64 and snapshots are taken at quiescent
//! phase boundaries. There is no whole-process memory or time budget.

use std::alloc::{GlobalAlloc, Layout, System};
use std::env;
use std::ffi::c_int;
use std::fmt::Write as _;
use std::fs;
use std::hint::black_box;
use std::path::{Path, PathBuf};
use std::process::{Command, ExitCode};
use std::ptr::NonNull;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};

use exactcore_hyper_comparison::{
    COMPARABLE_OPERATION_IDS, HyperMemoryOperation, PreparedBenchmark,
};
use hyperlimit::{
    Certainty, LineSide, Point2, Point3, PredicateOutcome, PredicatePolicy, Triangle3Location,
    TriangleTriangleIntersection, classify_point_line, classify_point_triangle3,
    classify_triangle_triangle3,
};
use hyperreal::Real;

/// Permit the −512 terminal during scaling queries. Only certified outcomes pass validation.
const POLICY: PredicatePolicy = PredicatePolicy::APPROXIMATE_512;
/// Tag each Rust allocation so teardown can detect an inconsistent header.
const ALLOCATION_MAGIC: u64 = 0x4859_5045_524d_454d;
/// Relative report destination when the parent receives no output override.
const DEFAULT_OUTPUT: &str = "target/memory-sweep/results.tsv";

/// Admit new Rust allocation events in the active phase. Previously counted blocks retain their
/// live-byte contribution while tracking is paused.
static TRACKING_ENABLED: AtomicBool = AtomicBool::new(false);
/// Successful fresh Rust payload allocations in this phase, including zero-filled blocks.
static ALLOCATION_COUNT: AtomicU64 = AtomicU64::new(0);
/// Successful resize requests issued while tracking was enabled.
static REALLOCATION_COUNT: AtomicU64 = AtomicU64::new(0);
/// Releases of counted blocks during this phase, including blocks from earlier phases.
static DEALLOCATION_COUNT: AtomicU64 = AtomicU64::new(0);
/// Sum of requested fresh payload sizes, excluding headers and alignment gaps.
static ALLOCATED_BYTES: AtomicU64 = AtomicU64::new(0);
/// Sum of new payload sizes on tracked resizes, including shrinking requests.
static REALLOCATED_BYTES: AtomicU64 = AtomicU64::new(0);
/// Sum of the last requested sizes of counted blocks freed in this phase.
static DEALLOCATED_BYTES: AtomicU64 = AtomicU64::new(0);
/// Bytes in all outstanding counted Rust payloads across phase boundaries.
static LIVE_BYTES: AtomicU64 = AtomicU64::new(0);
/// Largest observed live total since reset, initially the carried live total.
static PEAK_LIVE_BYTES: AtomicU64 = AtomicU64::new(0);

/// Metadata stored at the system allocation base, before the aligned Rust payload.
#[repr(C, align(16))]
#[derive(Clone, Copy)]
struct AllocationHeader {
    /// Last successful payload size, checked against the caller layout.
    requested_size: usize,
    /// Allocator tag checked before freeing or resizing a block.
    magic: u64,
    /// True once a tracked allocation or resize admitted this block to the live total.
    counted: bool,
}

/// Forward to System with a private header. Accounting uses atomics and performs no additional
/// heap allocations inside allocator callbacks.
struct TrackingAllocator;

/// Combine header and payload, returning the padded system layout and aligned payload offset.
/// Reject size or padding overflow.
fn allocation_layout(layout: Layout) -> Option<(Layout, usize)> {
    let (combined, offset) = Layout::new::<AllocationHeader>().extend(layout).ok()?;
    Some((combined.pad_to_align(), offset))
}

/// Publish a larger live total using a relaxed compare-and-swap loop. A competing larger
/// observation wins.
fn update_peak(candidate: u64) {
    let mut peak = PEAK_LIVE_BYTES.load(Ordering::Relaxed);
    while candidate > peak {
        match PEAK_LIVE_BYTES.compare_exchange_weak(
            peak,
            candidate,
            Ordering::Relaxed,
            Ordering::Relaxed,
        ) {
            Ok(_) => break,
            Err(observed) => peak = observed,
        }
    }
}

/// Charge a newly counted payload to both phase traffic and live storage.
fn record_allocation(size: usize) {
    ALLOCATION_COUNT.fetch_add(1, Ordering::Relaxed);
    ALLOCATED_BYTES.fetch_add(size as u64, Ordering::Relaxed);
    let live = LIVE_BYTES.fetch_add(size as u64, Ordering::Relaxed) + size as u64;
    update_peak(live);
}

/// Charge the whole new request to resize traffic. Adjust an existing contribution by the size
/// change or admit the entire resized block.
fn record_reallocation(old_size: usize, new_size: usize, was_counted: bool) {
    REALLOCATION_COUNT.fetch_add(1, Ordering::Relaxed);
    REALLOCATED_BYTES.fetch_add(new_size as u64, Ordering::Relaxed);
    if was_counted {
        resize_live_bytes(old_size, new_size);
    } else {
        let live = LIVE_BYTES.fetch_add(new_size as u64, Ordering::Relaxed) + new_size as u64;
        update_peak(live);
    }
}

/// Adjust live storage for a counted resize even when event tracking is off. Only growth can
/// raise the peak.
fn resize_live_bytes(old_size: usize, new_size: usize) {
    if new_size >= old_size {
        let added = (new_size - old_size) as u64;
        let live = LIVE_BYTES.fetch_add(added, Ordering::Relaxed) + added;
        update_peak(live);
    } else {
        LIVE_BYTES.fetch_sub((old_size - new_size) as u64, Ordering::Relaxed);
    }
}

/// Remove a counted block from live storage. Record release traffic only inside a measured
/// phase.
fn record_deallocation(size: usize, count_event: bool) {
    LIVE_BYTES.fetch_sub(size as u64, Ordering::Relaxed);
    if count_event {
        DEALLOCATION_COUNT.fetch_add(1, Ordering::Relaxed);
        DEALLOCATED_BYTES.fetch_add(size as u64, Ordering::Relaxed);
    }
}

// SAFETY: every returned pointer comes from `System` with a layout extended by
// a private header. Deallocation and reallocation reconstruct exactly that
// layout from the caller-supplied original layout.
unsafe impl GlobalAlloc for TrackingAllocator {
    /// Reserve header and payload, charge only enabled allocations and return the aligned payload.
    /// A layout or system allocation failure returns null.
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        let Some((combined, offset)) = allocation_layout(layout) else {
            return std::ptr::null_mut();
        };
        // SAFETY: `combined` is a valid layout.
        let base = unsafe { System.alloc(combined) };
        if base.is_null() {
            return base;
        }
        let counted = TRACKING_ENABLED.load(Ordering::Relaxed);
        let header = AllocationHeader {
            requested_size: layout.size(),
            magic: ALLOCATION_MAGIC,
            counted,
        };
        // SAFETY: `base` has room and alignment for the header and payload.
        unsafe { base.cast::<AllocationHeader>().write(header) };
        if counted {
            record_allocation(layout.size());
        }
        // SAFETY: `offset` is the payload offset returned by `Layout::extend`.
        unsafe { base.add(offset) }
    }

    /// Request zeroed system storage and initialize only the header before returning the aligned
    /// zeroed payload. Failure returns null.
    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        let Some((combined, offset)) = allocation_layout(layout) else {
            return std::ptr::null_mut();
        };
        // SAFETY: `combined` is a valid layout.
        let base = unsafe { System.alloc_zeroed(combined) };
        if base.is_null() {
            return base;
        }
        let counted = TRACKING_ENABLED.load(Ordering::Relaxed);
        let header = AllocationHeader {
            requested_size: layout.size(),
            magic: ALLOCATION_MAGIC,
            counted,
        };
        // SAFETY: `base` has room and alignment for the header and payload.
        unsafe { base.cast::<AllocationHeader>().write(header) };
        if counted {
            record_allocation(layout.size());
        }
        // SAFETY: `offset` is the payload offset returned by `Layout::extend`.
        unsafe { base.add(offset) }
    }

    /// Recover the base from the original layout, abort on inconsistent header metadata and retire
    /// counted bytes before returning storage to System.
    unsafe fn dealloc(&self, pointer: *mut u8, layout: Layout) {
        let Some((combined, offset)) = allocation_layout(layout) else {
            std::process::abort();
        };
        // SAFETY: the pointer was returned at this deterministic offset.
        let base = unsafe { pointer.sub(offset) };
        // SAFETY: the header was initialized by this allocator.
        let header = unsafe { base.cast::<AllocationHeader>().read() };
        if header.magic != ALLOCATION_MAGIC || header.requested_size != layout.size() {
            std::process::abort();
        }
        if header.counted {
            record_deallocation(
                header.requested_size,
                TRACKING_ENABLED.load(Ordering::Relaxed),
            );
        }
        // SAFETY: `base` and `combined` match the allocation call.
        unsafe { System.dealloc(base, combined) };
    }

    /// Resize the combined block at unchanged alignment. Failure returns null and leaves the
    /// original allocation valid. Success preserves tracking membership across phase changes.
    unsafe fn realloc(&self, pointer: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        let Some((old_combined, old_offset)) = allocation_layout(layout) else {
            return std::ptr::null_mut();
        };
        let Ok(new_payload) = Layout::from_size_align(new_size, layout.align()) else {
            return std::ptr::null_mut();
        };
        let Some((new_combined, new_offset)) = allocation_layout(new_payload) else {
            return std::ptr::null_mut();
        };
        if old_offset != new_offset || old_combined.align() != new_combined.align() {
            return std::ptr::null_mut();
        }
        // SAFETY: the pointer was returned at `old_offset` by this allocator.
        let base = unsafe { pointer.sub(old_offset) };
        // SAFETY: the existing header remains initialized until realloc succeeds.
        let old_header = unsafe { base.cast::<AllocationHeader>().read() };
        if old_header.magic != ALLOCATION_MAGIC || old_header.requested_size != layout.size() {
            std::process::abort();
        }
        // SAFETY: `base` and `old_combined` identify the old allocation; the
        // new combined layout has the same alignment.
        let new_base = unsafe { System.realloc(base, old_combined, new_combined.size()) };
        if new_base.is_null() {
            // Restore the header because `read` moved it logically.
            // SAFETY: failed realloc leaves the old allocation valid.
            unsafe { base.cast::<AllocationHeader>().write(old_header) };
            return new_base;
        }
        let enabled = TRACKING_ENABLED.load(Ordering::Relaxed);
        let counted = old_header.counted || enabled;
        let new_header = AllocationHeader {
            requested_size: new_size,
            magic: ALLOCATION_MAGIC,
            counted,
        };
        // SAFETY: successful realloc returned space for the new header.
        unsafe { new_base.cast::<AllocationHeader>().write(new_header) };
        if enabled {
            record_reallocation(old_header.requested_size, new_size, old_header.counted);
        } else if old_header.counted {
            resize_live_bytes(old_header.requested_size, new_size);
        }
        // SAFETY: `new_offset` is the extended payload offset.
        unsafe { new_base.add(new_offset) }
    }
}

/// Install the header-aware allocator for all Rust allocations in this binary, including the
/// parent and unmeasured setup.
#[global_allocator]
static GLOBAL_ALLOCATOR: TrackingAllocator = TrackingAllocator;

/// One C-compatible snapshot shared by both measurement paths. Values count requested bytes,
/// excluding tracking metadata and allocator rounding.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
struct AllocationStats {
    /// Number of fresh allocations recorded in this phase.
    allocation_count: u64,
    /// Number of successful resize events recorded in this phase.
    reallocation_count: u64,
    /// Number of recorded frees of counted blocks.
    deallocation_count: u64,
    /// Total payload requested through new allocations in this phase.
    allocated_bytes: u64,
    /// Total destination sizes of resizes, including bytes carried forward.
    reallocated_bytes: u64,
    /// Total payload sizes released by recorded free events.
    deallocated_bytes: u64,
    /// Outstanding counted payload across all phases at snapshot time.
    live_bytes: u64,
    /// Maximum outstanding payload since reset including the starting baseline.
    peak_live_bytes: u64,
}

impl AllocationStats {
    /// Read the Rust atomics after a phase. Concurrent updates could make the individual readings
    /// inconsistent.
    fn rust_snapshot() -> Self {
        Self {
            allocation_count: ALLOCATION_COUNT.load(Ordering::Relaxed),
            reallocation_count: REALLOCATION_COUNT.load(Ordering::Relaxed),
            deallocation_count: DEALLOCATION_COUNT.load(Ordering::Relaxed),
            allocated_bytes: ALLOCATED_BYTES.load(Ordering::Relaxed),
            reallocated_bytes: REALLOCATED_BYTES.load(Ordering::Relaxed),
            deallocated_bytes: DEALLOCATED_BYTES.load(Ordering::Relaxed),
            live_bytes: LIVE_BYTES.load(Ordering::Relaxed),
            peak_live_bytes: PEAK_LIVE_BYTES.load(Ordering::Relaxed),
        }
    }
}

/// Start a fresh traffic interval while carrying outstanding bytes into the new peak baseline.
/// Requires a quiescent allocator.
fn rust_tracking_reset() {
    ALLOCATION_COUNT.store(0, Ordering::Relaxed);
    REALLOCATION_COUNT.store(0, Ordering::Relaxed);
    DEALLOCATION_COUNT.store(0, Ordering::Relaxed);
    ALLOCATED_BYTES.store(0, Ordering::Relaxed);
    REALLOCATED_BYTES.store(0, Ordering::Relaxed);
    DEALLOCATED_BYTES.store(0, Ordering::Relaxed);
    PEAK_LIVE_BYTES.store(LIVE_BYTES.load(Ordering::Relaxed), Ordering::Relaxed);
}

/// Toggle Rust event collection around a worker phase. This leaves existing headers and totals
/// intact.
fn rust_tracking_enable(enabled: bool) {
    TRACKING_ENABLED.store(enabled, Ordering::SeqCst);
}

/// Opaque native base class. Only pointers returned by the C++ factory may be passed to
/// execution and release.
#[repr(C)]
struct ExactMemoryFixture {
    /// Mark the native object as opaque. Rust never reads this field.
    _private: [u8; 0],
}

unsafe extern "C" {
    /// Install the process-wide GMP hooks before using native fixtures. Zero means the hooks are
    /// installed.
    fn ec_memory_tracking_init() -> c_int;
    /// Use a nonzero flag to count C++ and GMP allocation events. The hooks remain installed across
    /// phases.
    fn ec_memory_tracking_enable(enabled: c_int);
    /// Clear native traffic counters while preserving live storage as the new peak baseline.
    fn ec_memory_tracking_reset();
    /// Copy eight counters into a writable C-layout record. A null pointer is ignored.
    fn ec_memory_tracking_snapshot(output: *mut AllocationStats);
    /// Release the MPFR cache after native fixtures have been destroyed.
    fn ec_memory_release_caches();
    /// Copy packed records with 6, 12 or 18 coordinates per case for selectors 0, 1 or 2. The
    /// caller guarantees the readable extent. Require distinct line endpoints
    /// and nonzero triangle normals. Triangle point records must be coplanar
    /// and triangle pairs must have distinct support planes. Invalid geometry
    /// or a construction failure returns null.
    fn ec_memory_fixture_new(
        workload: c_int,
        coordinates: *const i64,
        case_count: usize,
    ) -> *mut ExactMemoryFixture;
    /// Check repeated queries on a live handle. Only status zero writes the checksum. Negative
    /// status reports invalid arguments, capacity or allocation refusal, or a failed run.
    fn ec_memory_fixture_run(
        fixture: *mut ExactMemoryFixture,
        repetitions: u64,
        materialize_outputs: c_int,
        checksum: *mut u64,
    ) -> c_int;
    /// Destroy a factory-owned C++ fixture. The handle must never be used again.
    fn ec_memory_fixture_free(fixture: *mut ExactMemoryFixture);
}

/// Select the allocator and geometry implementation for one isolated measurement.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum Library {
    /// Native C++ operators and GMP hooks.
    ExactCore,
    /// Rust allocation tracking around the Hyper implementation.
    Hyper,
}

impl Library {
    /// Accept the report spellings and their lowercase command aliases. Reject unknown libraries.
    fn parse(value: &str) -> Result<Self, String> {
        match value {
            "exactCorelib" | "exact" => Ok(Self::ExactCore),
            "Hyper" | "hyper" => Ok(Self::Hyper),
            _ => Err(format!("unknown library {value}")),
        }
    }

    /// Canonical implementation label identifying one side of a TSV pair.
    const fn name(self) -> &'static str {
        match self {
            Self::ExactCore => "exactCorelib",
            Self::Hyper => "Hyper",
        }
    }
}

/// Generated case families with matching packed layouts on both sides.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum Workload {
    /// Directed planar line and one side query.
    LinePoint,
    /// Horizontal triangle and one coplanar point.
    TrianglePoint,
    /// Horizontal and vertical triangles with alternating contact.
    TrianglePair,
}

impl Workload {
    /// Default traversal order for the three scaling families.
    const ALL: [Self; 3] = [Self::LinePoint, Self::TrianglePoint, Self::TrianglePair];

    /// Accept only the three public scaling selectors.
    fn parse(value: &str) -> Result<Self, String> {
        match value {
            "line-point" => Ok(Self::LinePoint),
            "triangle-point" => Ok(Self::TrianglePoint),
            "triangle-pair" => Ok(Self::TrianglePair),
            _ => Err(format!("unknown workload {value}")),
        }
    }

    /// Bound both traversal and checksum by allowing three per query.
    /// Native contributions cycle through (2, 1, 3), (1, 1, 0) or (3, 1).
    /// Each pass restarts at index zero, including after a partial cycle.
    /// Hyper counts one certified answer per query.
    fn expected_checksum(
        self,
        library: Library,
        cases: usize,
        repetitions: u64,
    ) -> Result<u64, String> {
        let n = cases as u64;
        let work = n
            .checked_mul(repetitions)
            .filter(|&items| items <= u64::MAX / 3)
            .ok_or("work or checksum overflow")?;
        Ok(match (library, self) {
            (Library::Hyper, _) => work,
            (Library::ExactCore, Self::LinePoint) => 2 * work - u64::from(n % 3 == 2) * repetitions,
            (Library::ExactCore, Self::TrianglePoint) => (n - n / 3) * repetitions,
            (Library::ExactCore, Self::TrianglePair) => 2 * work + (n % 2) * repetitions,
        })
    }

    /// Return the CLI selector. Checked scaling reports append a version suffix.
    const fn name(self) -> &'static str {
        match self {
            Self::LinePoint => "line-point",
            Self::TrianglePoint => "triangle-point",
            Self::TrianglePair => "triangle-pair",
        }
    }

    /// Map the Rust family to its matching native constructor selector.
    const fn exact_id(self) -> c_int {
        match self {
            Self::LinePoint => 0,
            Self::TrianglePoint => 1,
            Self::TrianglePair => 2,
        }
    }

    /// Number of signed scalars consumed by one native or Rust case.
    const fn coordinates_per_case(self) -> usize {
        match self {
            Self::LinePoint => 6,
            Self::TrianglePoint => 12,
            Self::TrianglePair => 18,
        }
    }

    /// Six increasing case counts for this family, with smaller grids for larger fixtures.
    const fn default_sizes(self) -> &'static [usize] {
        match self {
            Self::LinePoint => &[8, 32, 128, 512, 2_048, 8_192],
            Self::TrianglePoint => &[4, 16, 64, 256, 1_024, 4_096],
            Self::TrianglePair => &[1, 4, 16, 64, 256, 1_024],
        }
    }
}

/// Choose the lifetime of the repeated scaling outputs.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum OutputMode {
    /// Observe and release one result before processing the next.
    Streaming,
    /// Retain all results through the last query, then release them before the operation snapshot.
    Materialized,
}

impl OutputMode {
    /// Visit streaming before retained outputs unless explicitly overridden.
    const ALL: [Self; 2] = [Self::Streaming, Self::Materialized];

    /// Accept the two output lifetime selectors or return a command error.
    fn parse(value: &str) -> Result<Self, String> {
        match value {
            "streaming" => Ok(Self::Streaming),
            "materialized" => Ok(Self::Materialized),
            _ => Err(format!("unknown output mode {value}")),
        }
    }

    /// Canonical lifetime spelling shared by worker arguments and TSV rows.
    const fn name(self) -> &'static str {
        match self {
            Self::Streaming => "streaming",
            Self::Materialized => "materialized",
        }
    }

    /// Whether the worker needs space for every output across all repetitions.
    const fn materializes(self) -> bool {
        matches!(self, Self::Materialized)
    }
}

/// Linux byte readings for the entire child process including untracked setup and allocator
/// overhead.
#[derive(Clone, Copy, Debug, Default)]
struct ProcessMemory {
    /// Resident set reported by smaps_rollup.
    rss_bytes: u64,
    /// Proportional resident share including apportioned shared pages.
    pss_bytes: u64,
    /// Sum of private clean and dirty mappings.
    private_bytes: u64,
    /// Process lifetime high-water resident set from status.
    vm_hwm_bytes: u64,
}

/// Read the first matching Linux field as an unsigned KiB count labeled kB. Reject absent
/// fields, extra tokens, other units and byte overflow.
fn parse_kib_field(text: &str, field: &str) -> Option<u64> {
    let mut words = text
        .lines()
        .find_map(|line| line.strip_prefix(field))?
        .split_whitespace();
    let kib = words.next()?.parse::<u64>().ok()?;
    if words.next()? != "kB" || words.next().is_some() {
        return None;
    }
    kib.checked_mul(1024)
}

/// Require all Linux readings. A missing value cannot establish zero memory use.
fn memory_fields(status: &str, rollup: &str) -> Result<ProcessMemory, String> {
    let read = |text: &str, field: &str| {
        parse_kib_field(text, field)
            .ok_or_else(|| format!("missing or invalid /proc field {field}"))
    };
    Ok(ProcessMemory {
        rss_bytes: read(rollup, "Rss:")?,
        pss_bytes: read(rollup, "Pss:")?,
        private_bytes: read(rollup, "Private_Clean:")?
            .checked_add(read(rollup, "Private_Dirty:")?)
            .ok_or("private memory sum overflow")?,
        vm_hwm_bytes: read(status, "VmHWM:")?,
    })
}

/// Read current Linux process counters outside allocator tracking. The
/// two files are sampled successively and can reflect different instants.
fn process_memory() -> Result<ProcessMemory, String> {
    let status = fs::read_to_string("/proc/self/status")
        .map_err(|error| format!("read /proc/self/status: {error}"))?;
    let rollup = fs::read_to_string("/proc/self/smaps_rollup")
        .map_err(|error| format!("read /proc/self/smaps_rollup: {error}"))?;
    memory_fields(&status, &rollup)
}

/// Deterministically translate the fixtures on a bounded xy grid and cycle through seventeen
/// heights. Translations can repeat.
fn coordinate_origin(index: usize) -> (i64, i64, i64) {
    let x = ((index % 256) * 37) as i64;
    let y = (((index / 256) % 256) * 41) as i64;
    let z = ((index % 17) as i64 - 8) * 3;
    (x, y, z)
}

/// Check packed record width before allocating or crossing the native boundary.
fn coordinate_count(workload: Workload, count: usize) -> Result<usize, String> {
    count
        .checked_mul(workload.coordinates_per_case())
        .ok_or_else(|| "coordinate count overflow".to_owned())
}

/// Reserve storage for a complete batch. Report capacity or allocator refusal
/// before appending any results. Kernel workspace is allocated separately.
fn batch<T>(count: usize) -> Result<Vec<T>, String> {
    let mut values = Vec::new();
    values
        .try_reserve_exact(count)
        .map_err(|e| format!("cannot reserve {count} elements: {e}"))?;
    Ok(values)
}

/// Generate translated integer records. Lines cycle through on, left and
/// right. Coplanar points cycle through interior, edge and exterior. Triangle
/// pairs alternate between a transverse segment and disjoint triangles.
fn generate_coordinates(workload: Workload, count: usize) -> Result<Vec<i64>, String> {
    let mut coordinates = batch(coordinate_count(workload, count)?)?;
    for index in 0..count {
        let (x, y, z) = coordinate_origin(index);
        match workload {
            Workload::LinePoint => {
                coordinates.extend_from_slice(&[x, y, x + 13, y + 5]);
                match index % 3 {
                    0 => coordinates.extend_from_slice(&[x + 26, y + 10]),
                    1 => coordinates.extend_from_slice(&[x + 3, y + 11]),
                    _ => coordinates.extend_from_slice(&[x + 7, y - 9]),
                }
            }
            Workload::TrianglePoint => {
                coordinates.extend_from_slice(&[x, y, z, x + 20, y, z, x, y + 20, z]);
                match index % 3 {
                    0 => coordinates.extend_from_slice(&[x + 4, y + 5, z]),
                    1 => coordinates.extend_from_slice(&[x + 10, y + 10, z]),
                    _ => coordinates.extend_from_slice(&[x + 18, y + 18, z]),
                }
            }
            Workload::TrianglePair => {
                coordinates.extend_from_slice(&[x, y, z, x + 20, y, z, x, y + 20, z]);
                if index % 2 == 0 {
                    coordinates.extend_from_slice(&[
                        x + 4,
                        y + 4,
                        z - 6,
                        x + 4,
                        y + 4,
                        z + 6,
                        x + 10,
                        y + 4,
                        z,
                    ]);
                } else {
                    coordinates.extend_from_slice(&[
                        x + 30,
                        y + 30,
                        z - 6,
                        x + 30,
                        y + 30,
                        z + 6,
                        x + 36,
                        y + 30,
                        z,
                    ]);
                }
            }
        }
    }
    debug_assert_eq!(coordinates.len(), count * workload.coordinates_per_case());
    Ok(coordinates)
}

/// Embed a generated signed coordinate exactly in the Rust scalar layer.
fn real(value: i64) -> Real {
    Real::from(value)
}

/// Read the first two scalars of a checked packed slice. A shorter slice panics.
fn point2(values: &[i64]) -> Point2 {
    Point2::new(real(values[0]), real(values[1]))
}

/// Read the first three scalars of a checked packed slice. A shorter slice panics.
fn point3(values: &[i64]) -> Point3 {
    Point3::new(real(values[0]), real(values[1]), real(values[2]))
}

/// One exact supporting-line query.
struct LinePointCase {
    /// Origin of the directed support.
    from: Point2,
    /// Distinct point choosing the positive direction.
    to: Point2,
    /// Point tested for incidence or side.
    query: Point2,
}

/// One coplanar triangle membership query.
struct TrianglePointCase {
    /// Counterclockwise vertices in the translated xy plane.
    triangle: [Point3; 3],
    /// Interior, edge or exterior point on the same plane.
    query: Point3,
}

/// Two bounded triangles in transverse planes.
struct TrianglePairCase {
    /// Horizontal base triangle.
    left: [Point3; 3],
    /// Vertical triangle crossing the base or displaced beyond it.
    right: [Point3; 3],
}

/// Own all exact coordinates for a scaling worker across repeated passes.
enum HyperFixture {
    /// Retained planar line and point records.
    LinePoint(
        /// Queries in the on-line, left, right cycle.
        Vec<LinePointCase>,
    ),
    /// Retained triangle and coplanar point records.
    TrianglePoint(
        /// Queries in the interior, edge, exterior cycle.
        Vec<TrianglePointCase>,
    ),
    /// Retained noncoplanar pairs for contact classification.
    TrianglePair(
        /// Pairs alternating between transverse contact and separation.
        Vec<TrianglePairCase>,
    ),
}

/// Validate the actual class and certainty at each generated index. Keep all
/// native Rust receipts alive through the final observation in materialized
/// mode. The returned count is only a traversal witness.
fn run_cases<C, T: std::fmt::Debug>(
    cases: &[C],
    repetitions: u64,
    mode: OutputMode,
    classify: impl Fn(&C) -> PredicateOutcome<T>,
    matches: impl Fn(usize, &T) -> bool,
) -> Result<u64, String> {
    let mut outputs = if mode.materializes() {
        Some(batch(output_capacity(cases.len(), repetitions)?)?)
    } else {
        None
    };
    let mut completed = 0_u64;
    for _ in 0..repetitions {
        for (index, case) in cases.iter().enumerate() {
            let outcome = classify(case);
            match &outcome {
                PredicateOutcome::Decided {
                    value,
                    certainty: Certainty::Exact | Certainty::Filtered,
                    ..
                } if matches(index, value) => {}
                _ => {
                    return Err(format!(
                        "unexpected scaling result at case {index}: {outcome:?}"
                    ));
                }
            }
            if let Some(results) = &mut outputs {
                results.push(outcome);
            } else {
                black_box(outcome);
            }
            completed += 1;
        }
    }
    black_box(&outputs);
    Ok(black_box(completed))
}

/// Convert the repetition count to the host index width and check the number
/// of results before reserving a materialized batch.
fn output_capacity(cases: usize, repetitions: u64) -> Result<usize, String> {
    let repetitions = usize::try_from(repetitions)
        .map_err(|_| "repetition count does not fit usize".to_owned())?;
    cases
        .checked_mul(repetitions)
        .ok_or_else(|| "materialized output capacity overflow".to_owned())
}

impl HyperFixture {
    /// Reject partial or surplus coordinate records before reserving the selected case vector. The
    /// worker generates all records internally. A collapsed direction would
    /// make any query appear to lie on the support, so reject it at setup.
    fn new(workload: Workload, coordinates: &[i64], count: usize) -> Result<Self, String> {
        if coordinates.len() != coordinate_count(workload, count)? {
            return Err("wrong coordinate count".into());
        }
        Ok(match workload {
            Workload::LinePoint => {
                let mut cases = batch(count)?;
                for values in coordinates.as_chunks::<6>().0 {
                    if values[..2] == values[2..4] {
                        return Err("expected a nonzero line direction".into());
                    }
                    cases.push(LinePointCase {
                        from: point2(values),
                        to: point2(&values[2..]),
                        query: point2(&values[4..]),
                    });
                }
                Self::LinePoint(cases)
            }
            Workload::TrianglePoint => {
                let mut cases = batch(count)?;
                for values in coordinates.as_chunks::<12>().0 {
                    cases.push(TrianglePointCase {
                        triangle: [point3(values), point3(&values[3..]), point3(&values[6..])],
                        query: point3(&values[9..]),
                    });
                }
                Self::TrianglePoint(cases)
            }
            Workload::TrianglePair => {
                let mut cases = batch(count)?;
                for values in coordinates.as_chunks::<18>().0 {
                    cases.push(TrianglePairCase {
                        left: [point3(values), point3(&values[3..]), point3(&values[6..])],
                        right: [
                            point3(&values[9..]),
                            point3(&values[12..]),
                            point3(&values[15..]),
                        ],
                    });
                }
                Self::TrianglePair(cases)
            }
        })
    }

    /// Repeat the integer case cycle from index zero on every pass.
    /// Even a decided classification must carry a certified receipt.
    fn run(&self, repetitions: u64, mode: OutputMode) -> Result<u64, String> {
        match self {
            Self::LinePoint(cases) => run_cases(
                cases,
                repetitions,
                mode,
                |case| classify_point_line(&case.from, &case.to, &case.query, POLICY),
                |i, side| *side == [LineSide::On, LineSide::Left, LineSide::Right][i % 3],
            ),
            Self::TrianglePoint(cases) => run_cases(
                cases,
                repetitions,
                mode,
                |case| {
                    let [a, b, c] = &case.triangle;
                    classify_point_triangle3(a, b, c, &case.query, POLICY)
                },
                |i, location| {
                    *location
                        == [
                            Triangle3Location::Inside,
                            Triangle3Location::OnEdge,
                            Triangle3Location::Outside,
                        ][i % 3]
                },
            ),
            Self::TrianglePair(cases) => run_cases(
                cases,
                repetitions,
                mode,
                |case| {
                    let [a, b, c] = &case.left;
                    let [d, e, f] = &case.right;
                    classify_triangle_triangle3(a, b, c, d, e, f, POLICY)
                },
                |i, report| {
                    report.relation
                        == if i % 2 == 0 {
                            TriangleTriangleIntersection::NonCoplanarIntersection
                        } else {
                            TriangleTriangleIntersection::Disjoint
                        }
                },
            ),
        }
    }
}

/// One completed library measurement. The parent pairs rows by configuration and the analyzer
/// checks repetition counts.
#[derive(Clone, Debug)]
struct MeasurementRow {
    /// Implementation whose allocator supplied the phase snapshots.
    library: Library,
    /// Checked scaling label or exact catalog operation ID.
    workload: String,
    /// Lifetime of repeated query results.
    mode: OutputMode,
    /// Retained input count, one for fixed operations.
    cases: usize,
    /// Number of full traversals, validated before measurement.
    repetitions: u64,
    /// Tracked traffic and live storage after retaining the inputs.
    fixture: AllocationStats,
    /// Execution traffic and peak including any temporary output vector.
    operation: AllocationStats,
    /// Teardown traffic and residual counted payload.
    drop_phase: AllocationStats,
    /// Process snapshot before fixture construction, after any coordinate generation.
    baseline_memory: ProcessMemory,
    /// Process snapshot after input retention.
    fixture_memory: ProcessMemory,
    /// Process snapshot after the repeated calls and release of temporary outputs.
    operation_memory: ProcessMemory,
    /// Process snapshot after teardown and any explicit cache cleanup.
    final_memory: ProcessMemory,
    /// Fixed-operation repetition count, Rust scaling completion count or native sum of encoded
    /// classifications. Values are implementation specific.
    checksum: u64,
}

/// Column order consumed by the memory analyzer. Each phase records the same eight allocator
/// fields before derived deltas and process readings.
const TSV_HEADER: &str = "library\tworkload\tmode\tcases\trepetitions\twork_items\t\
fixture_allocation_count\tfixture_reallocation_count\tfixture_deallocation_count\tfixture_allocated_bytes\tfixture_reallocated_bytes\tfixture_deallocated_bytes\tfixture_live_bytes\tfixture_peak_live_bytes\t\
operation_allocation_count\toperation_reallocation_count\toperation_deallocation_count\toperation_allocated_bytes\toperation_reallocated_bytes\toperation_deallocated_bytes\toperation_live_bytes\toperation_peak_live_bytes\toperation_peak_growth_bytes\toperation_ephemeral_peak_bytes\toperation_live_delta_bytes\t\
drop_allocation_count\tdrop_reallocation_count\tdrop_deallocation_count\tdrop_allocated_bytes\tdrop_reallocated_bytes\tdrop_deallocated_bytes\tdrop_live_bytes\tdrop_peak_live_bytes\tresidual_live_bytes\t\
baseline_rss_bytes\tfixture_rss_bytes\toperation_rss_bytes\tfinal_rss_bytes\tbaseline_pss_bytes\tfixture_pss_bytes\toperation_pss_bytes\tfinal_pss_bytes\tbaseline_private_bytes\tfixture_private_bytes\toperation_private_bytes\tfinal_private_bytes\tbaseline_vm_hwm_bytes\tfinal_vm_hwm_bytes\tchecksum";

impl MeasurementRow {
    /// Emit one tab-separated row. Peak growth uses the fixture baseline, ephemeral peak excludes
    /// both endpoint live totals and the signed delta retains decreases.
    fn tsv(&self) -> String {
        let work_items = self.cases as u64 * self.repetitions;
        let peak_growth = self
            .operation
            .peak_live_bytes
            .saturating_sub(self.fixture.live_bytes);
        let ephemeral_peak = self
            .operation
            .peak_live_bytes
            .saturating_sub(self.fixture.live_bytes.max(self.operation.live_bytes));
        let live_delta =
            i128::from(self.operation.live_bytes) - i128::from(self.fixture.live_bytes);
        let fields = [
            self.library.name().to_owned(),
            self.workload.clone(),
            self.mode.name().to_owned(),
            self.cases.to_string(),
            self.repetitions.to_string(),
            work_items.to_string(),
            self.fixture.allocation_count.to_string(),
            self.fixture.reallocation_count.to_string(),
            self.fixture.deallocation_count.to_string(),
            self.fixture.allocated_bytes.to_string(),
            self.fixture.reallocated_bytes.to_string(),
            self.fixture.deallocated_bytes.to_string(),
            self.fixture.live_bytes.to_string(),
            self.fixture.peak_live_bytes.to_string(),
            self.operation.allocation_count.to_string(),
            self.operation.reallocation_count.to_string(),
            self.operation.deallocation_count.to_string(),
            self.operation.allocated_bytes.to_string(),
            self.operation.reallocated_bytes.to_string(),
            self.operation.deallocated_bytes.to_string(),
            self.operation.live_bytes.to_string(),
            self.operation.peak_live_bytes.to_string(),
            peak_growth.to_string(),
            ephemeral_peak.to_string(),
            live_delta.to_string(),
            self.drop_phase.allocation_count.to_string(),
            self.drop_phase.reallocation_count.to_string(),
            self.drop_phase.deallocation_count.to_string(),
            self.drop_phase.allocated_bytes.to_string(),
            self.drop_phase.reallocated_bytes.to_string(),
            self.drop_phase.deallocated_bytes.to_string(),
            self.drop_phase.live_bytes.to_string(),
            self.drop_phase.peak_live_bytes.to_string(),
            self.drop_phase.live_bytes.to_string(),
            self.baseline_memory.rss_bytes.to_string(),
            self.fixture_memory.rss_bytes.to_string(),
            self.operation_memory.rss_bytes.to_string(),
            self.final_memory.rss_bytes.to_string(),
            self.baseline_memory.pss_bytes.to_string(),
            self.fixture_memory.pss_bytes.to_string(),
            self.operation_memory.pss_bytes.to_string(),
            self.final_memory.pss_bytes.to_string(),
            self.baseline_memory.private_bytes.to_string(),
            self.fixture_memory.private_bytes.to_string(),
            self.operation_memory.private_bytes.to_string(),
            self.final_memory.private_bytes.to_string(),
            self.baseline_memory.vm_hwm_bytes.to_string(),
            self.final_memory.vm_hwm_bytes.to_string(),
            self.checksum.to_string(),
        ];
        fields.join("\t")
    }
}

/// Copy the native counters after disabling new events. The individual atomic loads do not form
/// a concurrent transaction.
fn exact_snapshot() -> AllocationStats {
    let mut stats = AllocationStats::default();
    // SAFETY: `stats` is a valid writable C-layout output record.
    unsafe { ec_memory_tracking_snapshot(&mut stats) };
    stats
}

/// Own the native allocation until measured teardown or an early error.
struct NativeFixture {
    /// Non-null handle created by the matching C++ factory.
    handle: NonNull<ExactMemoryFixture>,
}

impl NativeFixture {
    /// Check slice length before passing the packed records to CORE. Construction
    /// copies the coordinates, so the returned handle borrows no Rust memory.
    fn new(workload: Workload, coordinates: &[i64], cases: usize) -> Result<Self, String> {
        if coordinates.len() != coordinate_count(workload, cases)? {
            return Err("wrong coordinate count".into());
        }
        // SAFETY: the constructor reads exactly the checked record extent.
        let raw =
            unsafe { ec_memory_fixture_new(workload.exact_id(), coordinates.as_ptr(), cases) };
        let handle = NonNull::new(raw).ok_or("exactCore fixture construction failed")?;
        Ok(Self { handle })
    }

    /// Run serially and publish the native checksum only after all checks pass.
    fn run(&mut self, repetitions: u64, mode: OutputMode) -> Result<u64, String> {
        let mut checksum = 0;
        // SAFETY: the handle remains uniquely held. The output is writable
        // throughout the call and no pointer to it is retained.
        let status = unsafe {
            ec_memory_fixture_run(
                self.handle.as_ptr(),
                repetitions,
                c_int::from(mode.materializes()),
                &mut checksum,
            )
        };
        match status {
            0 => Ok(checksum),
            -1 => Err("invalid native sweep arguments".into()),
            -2 => Err("native sweep allocation failed".into()),
            _ => Err(format!(
                "native sweep result check or execution failed ({status})"
            )),
        }
    }
}

impl Drop for NativeFixture {
    /// Release a constructed fixture exactly once, including on sampling errors.
    fn drop(&mut self) {
        // SAFETY: the native factory returned this live, exclusively owned handle.
        unsafe { ec_memory_fixture_free(self.handle.as_ptr()) };
    }
}

/// Measure native scaling construction, verified queries and teardown including MPFR cache
/// release. A failed sample, construction or run returns no row.
fn measure_exact(
    workload: Workload,
    mode: OutputMode,
    cases: usize,
    repetitions: u64,
    coordinates: &[i64],
) -> Result<MeasurementRow, String> {
    // SAFETY: initialization has no pointer arguments and precedes fixtures.
    if unsafe { ec_memory_tracking_init() } != 0 {
        return Err("could not initialize exactCore memory tracking".to_owned());
    }
    // SAFETY: cache cleanup is valid with no live fixture.
    unsafe { ec_memory_release_caches() };
    let baseline_memory = process_memory()?;

    // SAFETY: phase controls have no pointer arguments.
    unsafe {
        ec_memory_tracking_reset();
        ec_memory_tracking_enable(1);
    }
    let native = NativeFixture::new(workload, coordinates, cases);
    // SAFETY: phase control is independent of fixture validity.
    unsafe { ec_memory_tracking_enable(0) };
    let mut native = native?;
    let fixture = exact_snapshot();
    let fixture_memory = process_memory()?;

    // SAFETY: the retained fixture is valid and uniquely owned by this worker.
    unsafe {
        ec_memory_tracking_reset();
        ec_memory_tracking_enable(1);
    }
    let result = native.run(repetitions, mode);
    // SAFETY: phase control has no pointer arguments.
    unsafe { ec_memory_tracking_enable(0) };
    let checksum = result?;
    let operation = exact_snapshot();
    let operation_memory = process_memory()?;

    // SAFETY: this is the fixture's sole owning pointer; cache cleanup follows
    // destruction and both actions remain inside the teardown phase.
    unsafe {
        ec_memory_tracking_reset();
        ec_memory_tracking_enable(1);
        drop(native);
        ec_memory_release_caches();
        ec_memory_tracking_enable(0);
    }
    let drop_phase = exact_snapshot();
    let final_memory = process_memory()?;

    Ok(MeasurementRow {
        library: Library::ExactCore,
        workload: format!("{}.checked", workload.name()),
        mode,
        cases,
        repetitions,
        fixture,
        operation,
        drop_phase,
        baseline_memory,
        fixture_memory,
        operation_memory,
        final_memory,
        checksum,
    })
}

/// Measure retained Rust cases, verified queries and fixture drop. Materialized outcomes die
/// before the operation snapshot and contribute to its peak.
fn measure_hyper(
    workload: Workload,
    mode: OutputMode,
    cases: usize,
    repetitions: u64,
    coordinates: &[i64],
) -> Result<MeasurementRow, String> {
    let baseline_memory = process_memory()?;

    rust_tracking_reset();
    rust_tracking_enable(true);
    let fixture = HyperFixture::new(workload, coordinates, cases);
    rust_tracking_enable(false);
    let fixture = fixture?;
    let fixture_stats = AllocationStats::rust_snapshot();
    let fixture_memory = process_memory()?;

    rust_tracking_reset();
    rust_tracking_enable(true);
    let checksum_result = fixture.run(repetitions, mode);
    rust_tracking_enable(false);
    let checksum = checksum_result?;
    let operation = AllocationStats::rust_snapshot();
    let operation_memory = process_memory()?;

    rust_tracking_reset();
    rust_tracking_enable(true);
    drop(fixture);
    rust_tracking_enable(false);
    let drop_phase = AllocationStats::rust_snapshot();
    let final_memory = process_memory()?;

    Ok(MeasurementRow {
        library: Library::Hyper,
        workload: format!("{}.checked", workload.name()),
        mode,
        cases,
        repetitions,
        fixture: fixture_stats,
        operation,
        drop_phase,
        baseline_memory,
        fixture_memory,
        operation_memory,
        final_memory,
        checksum,
    })
}

/// Run one catalog fixture in the native process with GMP tracking. Return no row on an adapter
/// error. Successful teardown includes MPFR cache release.
fn measure_exact_operation(operation_id: &str, repetitions: u64) -> Result<MeasurementRow, String> {
    // SAFETY: initialization has no pointer arguments and precedes fixtures.
    if unsafe { ec_memory_tracking_init() } != 0 {
        return Err("could not initialize exactCore memory tracking".to_owned());
    }
    // SAFETY: cache cleanup is valid with no live fixture.
    unsafe { ec_memory_release_caches() };
    let baseline_memory = process_memory()?;

    // SAFETY: phase controls have no pointer arguments.
    unsafe {
        ec_memory_tracking_reset();
        ec_memory_tracking_enable(1);
    }
    let prepared = PreparedBenchmark::new(operation_id);
    // SAFETY: phase control is independent of fixture validity.
    unsafe { ec_memory_tracking_enable(0) };
    let mut prepared = prepared.map_err(|error| error.to_string())?;
    let fixture = exact_snapshot();
    let fixture_memory = process_memory()?;

    // SAFETY: phase controls have no pointer arguments.
    unsafe {
        ec_memory_tracking_reset();
        ec_memory_tracking_enable(1);
    }
    let run_result = prepared.run_iterations(repetitions);
    // SAFETY: phase control is independent of the operation result.
    unsafe { ec_memory_tracking_enable(0) };
    run_result.map_err(|error| error.to_string())?;
    let operation = exact_snapshot();
    let operation_memory = process_memory()?;

    // SAFETY: the fixture is uniquely owned, and cache cleanup follows its
    // destruction while teardown tracking remains enabled.
    unsafe {
        ec_memory_tracking_reset();
        ec_memory_tracking_enable(1);
    }
    drop(prepared);
    // SAFETY: no exactCore fixture remains live.
    unsafe {
        ec_memory_release_caches();
        ec_memory_tracking_enable(0);
    }
    let drop_phase = exact_snapshot();
    let final_memory = process_memory()?;

    Ok(MeasurementRow {
        library: Library::ExactCore,
        workload: operation_id.to_owned(),
        mode: OutputMode::Streaming,
        cases: 1,
        repetitions,
        fixture,
        operation,
        drop_phase,
        baseline_memory,
        fixture_memory,
        operation_memory,
        final_memory,
        checksum: repetitions,
    })
}

/// Measure the Rust catalog closure with retained inputs and per-call output consumption. A
/// runner panic terminates the isolated worker.
fn measure_hyper_operation(operation_id: &str, repetitions: u64) -> Result<MeasurementRow, String> {
    let baseline_memory = process_memory()?;

    rust_tracking_reset();
    rust_tracking_enable(true);
    let prepared = HyperMemoryOperation::new(operation_id);
    rust_tracking_enable(false);
    let mut prepared = prepared?;
    let fixture = AllocationStats::rust_snapshot();
    let fixture_memory = process_memory()?;

    rust_tracking_reset();
    rust_tracking_enable(true);
    prepared.run_iterations(repetitions);
    rust_tracking_enable(false);
    let operation = AllocationStats::rust_snapshot();
    let operation_memory = process_memory()?;

    rust_tracking_reset();
    rust_tracking_enable(true);
    drop(prepared);
    rust_tracking_enable(false);
    let drop_phase = AllocationStats::rust_snapshot();
    let final_memory = process_memory()?;

    Ok(MeasurementRow {
        library: Library::Hyper,
        workload: operation_id.to_owned(),
        mode: OutputMode::Streaming,
        cases: 1,
        repetitions,
        fixture,
        operation,
        drop_phase,
        baseline_memory,
        fixture_memory,
        operation_memory,
        final_memory,
        checksum: repetitions,
    })
}

/// Validate the five scaling arguments and bound both the work count and the largest possible
/// checksum before generating coordinates. Emit a row only on successful measurement.
fn run_worker(arguments: &[String]) -> Result<(), String> {
    if arguments.len() != 5 {
        return Err(
            "worker usage: memory-sweep --worker LIBRARY WORKLOAD MODE CASES REPETITIONS"
                .to_owned(),
        );
    }
    let library = Library::parse(&arguments[0])?;
    let workload = Workload::parse(&arguments[1])?;
    let mode = OutputMode::parse(&arguments[2])?;
    let cases = arguments[3]
        .parse::<usize>()
        .map_err(|error| format!("invalid case count: {error}"))?;
    let repetitions = arguments[4]
        .parse::<u64>()
        .map_err(|error| format!("invalid repetition count: {error}"))?;
    if cases == 0 || repetitions == 0 {
        return Err("case and repetition counts must be positive".to_owned());
    }
    let expected = workload.expected_checksum(library, cases, repetitions)?;
    let coordinates = generate_coordinates(workload, cases)?;
    let row = match library {
        Library::ExactCore => measure_exact(workload, mode, cases, repetitions, &coordinates)?,
        Library::Hyper => measure_hyper(workload, mode, cases, repetitions, &coordinates)?,
    };
    if row.checksum != expected {
        return Err(format!(
            "expected checksum {expected}, got {}",
            row.checksum
        ));
    }
    println!("{}", row.tsv());
    Ok(())
}

/// Require a library, current catalog ID and positive traversal count. Fixed operations always
/// use one streaming case.
fn run_operation_worker(arguments: &[String]) -> Result<(), String> {
    if arguments.len() != 3 {
        return Err(
            "worker usage: memory-sweep --operation-worker LIBRARY OPERATION REPETITIONS"
                .to_owned(),
        );
    }
    let library = Library::parse(&arguments[0])?;
    let operation_id = &arguments[1];
    if !COMPARABLE_OPERATION_IDS.contains(&operation_id.as_str()) {
        return Err(format!("unknown comparable operation {operation_id}"));
    }
    let repetitions = arguments[2]
        .parse::<u64>()
        .map_err(|error| format!("invalid repetition count: {error}"))?;
    if repetitions == 0 {
        return Err("repetition count must be positive".to_owned());
    }
    let row = match library {
        Library::ExactCore => measure_exact_operation(operation_id, repetitions)?,
        Library::Hyper => measure_hyper_operation(operation_id, repetitions)?,
    };
    println!("{}", row.tsv());
    Ok(())
}

/// Validated parent selections for a single output file.
#[derive(Debug)]
struct SweepOptions {
    /// Scaling families in requested order.
    workloads: Vec<Workload>,
    /// Current fixed operation IDs in requested order.
    operations: Vec<String>,
    /// Output lifetimes applied to scaling fixtures.
    modes: Vec<OutputMode>,
    /// Optional positive counts overriding all generated size grids.
    sizes: Option<Vec<usize>>,
    /// Positive number of traversals in each child.
    repetitions: u64,
    /// Report destination replaced after workers complete.
    output: PathBuf,
    /// Use reduced defaults for unspecified sizes and operations.
    quick: bool,
    /// Run the selected generated geometry grid.
    include_scaling: bool,
    /// Run the selected fixed catalog cases.
    include_operations: bool,
}

/// Thirteen retained cases selected by quick mode, one per operation family.
const QUICK_OPERATION_IDS: &[&str] = &[
    "rational.multiply.checked",
    "real.sqrt.checked",
    "complex.multiply.checked",
    "vector3.cross_projection",
    "matrix4.inverse_products",
    "geometry2.line_intersection.checked",
    "geometry3.triangle_intersects_triangle",
    "polynomial.shared_factor_resultant",
    "bivariate.eliminate_second_at_7",
    "triangulation.delaunay_complex.checked",
    "curve.segment_dispatch.checked",
    "mesh.triangle_triangle_intersection.checked",
    "path.circle_segment_intersection.checked",
];

/// Trim and parse comma-separated values in order. Reject duplicates after parsing so
/// equivalent numeric spellings cannot produce repeated rows.
fn comma_values<T: PartialEq>(
    text: &str,
    mut parse: impl FnMut(&str) -> Result<T, String>,
) -> Result<Vec<T>, String> {
    let mut values = Vec::new();
    for token in text.split(',') {
        let value = parse(token.trim())?;
        if values.contains(&value) {
            return Err(format!("duplicate selection {token}"));
        }
        values.push(value);
    }
    Ok(values)
}

/// Parse parent options and reject conflicting sweep selectors. Explicit IDs override quick
/// selection. Help and catalog listing exit immediately.
fn parse_options(arguments: &[String]) -> Result<SweepOptions, String> {
    let mut options = SweepOptions {
        workloads: Workload::ALL.to_vec(),
        operations: COMPARABLE_OPERATION_IDS
            .iter()
            .map(|id| (*id).to_owned())
            .collect(),
        modes: OutputMode::ALL.to_vec(),
        sizes: None,
        repetitions: 2,
        output: PathBuf::from(DEFAULT_OUTPUT),
        quick: false,
        include_scaling: true,
        include_operations: true,
    };
    let mut operations_explicit = false;
    let mut index = 0;
    while index < arguments.len() {
        match arguments[index].as_str() {
            "--quick" => options.quick = true,
            "--workloads" => {
                index += 1;
                let value = arguments.get(index).ok_or("--workloads needs a value")?;
                options.workloads = comma_values(value, Workload::parse)?;
            }
            "--operations" => {
                index += 1;
                let value = arguments.get(index).ok_or("--operations needs a value")?;
                options.operations = if value == "all" {
                    COMPARABLE_OPERATION_IDS
                        .iter()
                        .map(|id| (*id).to_owned())
                        .collect()
                } else {
                    comma_values(value, |entry| {
                        COMPARABLE_OPERATION_IDS
                            .contains(&entry)
                            .then(|| entry.to_owned())
                            .ok_or_else(|| format!("unknown comparable operation {entry}"))
                    })?
                };
                operations_explicit = true;
            }
            "--modes" => {
                index += 1;
                let value = arguments.get(index).ok_or("--modes needs a value")?;
                options.modes = comma_values(value, OutputMode::parse)?;
            }
            "--sizes" => {
                index += 1;
                let value = arguments.get(index).ok_or("--sizes needs a value")?;
                let sizes = comma_values(value, |entry| {
                    entry
                        .parse::<usize>()
                        .map_err(|error| format!("invalid size {entry}: {error}"))
                })?;
                if sizes.contains(&0) {
                    return Err("sizes must be positive".to_owned());
                }
                options.sizes = Some(sizes);
            }
            "--repetitions" => {
                index += 1;
                let value = arguments.get(index).ok_or("--repetitions needs a value")?;
                options.repetitions = value
                    .parse::<u64>()
                    .map_err(|error| format!("invalid repetitions: {error}"))?;
                if options.repetitions == 0 {
                    return Err("repetitions must be positive".to_owned());
                }
            }
            "--output" => {
                index += 1;
                options.output =
                    PathBuf::from(arguments.get(index).ok_or("--output needs a path")?);
            }
            "--scaling-only" => options.include_operations = false,
            "--operations-only" => options.include_scaling = false,
            "--list-operations" => {
                for id in COMPARABLE_OPERATION_IDS {
                    println!("{id}");
                }
                std::process::exit(0);
            }
            "--help" | "-h" => {
                print_help();
                std::process::exit(0);
            }
            other => return Err(format!("unknown argument {other}")),
        }
        index += 1;
    }
    if !options.include_scaling && !options.include_operations {
        return Err("--scaling-only and --operations-only cannot be combined".to_owned());
    }
    if options.include_scaling && (options.workloads.is_empty() || options.modes.is_empty()) {
        return Err("at least one scaling workload and mode are required".to_owned());
    }
    if options.include_operations && options.operations.is_empty() {
        return Err("at least one comparable operation is required".to_owned());
    }
    if options.quick && !operations_explicit {
        options.operations = QUICK_OPERATION_IDS
            .iter()
            .map(|id| (*id).to_owned())
            .collect();
    }
    Ok(options)
}

/// Print the public parent options, selection defaults and report path.
fn print_help() {
    println!(
        "memory-sweep [OPTIONS]\n\n\
         Options:\n  \
         --quick                      Small scaling grid plus 13-operation smoke set\n  \
         --workloads LIST             line-point,triangle-point,triangle-pair\n  \
         --operations LIST            Comparable IDs or all (default: all 160)\n  \
         --modes LIST                 streaming,materialized\n  \
         --sizes LIST                 Override workload-specific size grids\n  \
         --repetitions N              Traversals per fixture (default: 2)\n  \
         --scaling-only               Skip the fixed comparable-operation sweep\n  \
         --operations-only            Skip the three scaling workloads\n  \
         --list-operations            Print all comparable operation IDs\n  \
         --output PATH                TSV destination (default: {DEFAULT_OUTPUT})"
    );
}

/// Prefer explicit counts over the two quick sizes or the workload-specific full grid.
fn sizes_for(workload: Workload, options: &SweepOptions) -> Vec<usize> {
    if let Some(sizes) = &options.sizes {
        return sizes.clone();
    }
    if options.quick {
        return match workload {
            Workload::LinePoint => vec![8, 128],
            Workload::TrianglePoint => vec![4, 64],
            Workload::TrianglePair => vec![1, 16],
        };
    }
    workload.default_sizes().to_vec()
}

/// Start one scaling worker and require the corresponding checked workload label.
fn child_row(
    executable: &Path,
    library: Library,
    workload: Workload,
    mode: OutputMode,
    cases: usize,
    repetitions: u64,
) -> Result<String, String> {
    eprintln!(
        "measuring {} / {} / {} / n={cases}",
        library.name(),
        workload.name(),
        mode.name()
    );
    worker_row(
        Command::new(executable)
            .arg("--worker")
            .arg(library.name())
            .arg(workload.name())
            .arg(mode.name())
            .arg(cases.to_string())
            .arg(repetitions.to_string()),
        library,
        &format!("{}.checked", workload.name()),
        mode,
        cases,
        repetitions,
        workload.expected_checksum(library, cases, repetitions)?,
    )
}

/// Request a fixed operation. Each repetition consumes one streaming case.
fn child_operation_row(
    executable: &Path,
    library: Library,
    operation_id: &str,
    repetitions: u64,
) -> Result<String, String> {
    eprintln!("measuring {} / {operation_id}", library.name());
    worker_row(
        Command::new(executable)
            .arg("--operation-worker")
            .arg(library.name())
            .arg(operation_id)
            .arg(repetitions.to_string()),
        library,
        operation_id,
        OutputMode::Streaming,
        1,
        repetitions,
        repetitions,
    )
}

/// Run one isolated worker and bind its single UTF-8 row to this request.
/// Check the key, traversal count, field types and checksum before
/// publication. The analyzer independently checks peak and delta identities
/// and pairs the two libraries.
fn worker_row(
    worker: &mut Command,
    library: Library,
    workload: &str,
    mode: OutputMode,
    cases: usize,
    repetitions: u64,
    expected_checksum: u64,
) -> Result<String, String> {
    let work = (cases as u64)
        .checked_mul(repetitions)
        .ok_or("work count overflow")?;
    let output = worker
        .output()
        .map_err(|error| format!("start worker: {error}"))?;
    if !output.status.success() {
        return Err(format!(
            "worker failed ({})\n{}",
            output.status,
            String::from_utf8_lossy(&output.stderr)
        ));
    }
    let stdout = String::from_utf8(output.stdout)
        .map_err(|error| format!("worker output was not UTF-8: {error}"))?;
    let row = stdout.strip_suffix('\n').unwrap_or(&stdout);
    let prefix = format!(
        "{}\t{workload}\t{}\t{cases}\t{repetitions}\t{work}\t",
        library.name(),
        mode.name(),
    );
    if !row.starts_with(&prefix)
        || row.contains(['\r', '\n'])
        || row.split('\t').count() != TSV_HEADER.split('\t').count()
    {
        return Err(format!("malformed worker row for {prefix:?}: {row:?}"));
    }
    for (name, field) in TSV_HEADER.split('\t').zip(row.split('\t')).skip(6) {
        // The delta is the signed difference of two u64 live totals.
        let magnitude = if name == "operation_live_delta_bytes" {
            field.strip_prefix('-').unwrap_or(field)
        } else {
            field
        };
        let value = magnitude
            .parse::<u64>()
            .ok()
            .filter(|_| !magnitude.starts_with('+'))
            .ok_or_else(|| format!("invalid {name} for {prefix:?}: {field:?}"))?;
        if name == "checksum" && value != expected_checksum {
            return Err(format!(
                "expected checksum {expected_checksum} for {prefix:?}, got {value}"
            ));
        }
    }
    Ok(row.to_owned())
}

/// Accumulate rows in selection order. After all workers succeed, stage
/// the complete report beside the destination and replace it before
/// mirroring to stdout. An ordinary write failure keeps the prior file.
fn run_parent(arguments: &[String]) -> Result<(), String> {
    let options = parse_options(arguments)?;
    let executable =
        env::current_exe().map_err(|error| format!("find current executable: {error}"))?;
    let mut report = String::new();
    writeln!(&mut report, "{TSV_HEADER}").expect("write to String");
    if options.include_scaling {
        for workload in &options.workloads {
            for cases in sizes_for(*workload, &options) {
                for mode in &options.modes {
                    for library in [Library::ExactCore, Library::Hyper] {
                        let row = child_row(
                            &executable,
                            library,
                            *workload,
                            *mode,
                            cases,
                            options.repetitions,
                        )?;
                        writeln!(&mut report, "{row}").expect("write to String");
                    }
                }
            }
        }
    }
    if options.include_operations {
        for operation_id in &options.operations {
            for library in [Library::ExactCore, Library::Hyper] {
                let row =
                    child_operation_row(&executable, library, operation_id, options.repetitions)?;
                writeln!(&mut report, "{row}").expect("write to String");
            }
        }
    }
    if let Some(parent) = options.output.parent() {
        fs::create_dir_all(parent)
            .map_err(|error| format!("create {}: {error}", parent.display()))?;
    }
    perf_atlas::benchmark_report::write_snapshot(&options.output, &report)
        .map_err(|error| format!("write {}: {error}", options.output.display()))?;
    print!("{report}");
    eprintln!("wrote {}", options.output.display());
    Ok(())
}

/// Dispatch the private worker protocols by first argument.
/// Other requests enter the sweep parent.
fn real_main() -> Result<(), String> {
    let arguments: Vec<String> = env::args().skip(1).collect();
    if arguments.first().is_some_and(|value| value == "--worker") {
        run_worker(&arguments[1..])
    } else if arguments
        .first()
        .is_some_and(|value| value == "--operation-worker")
    {
        run_operation_worker(&arguments[1..])
    } else {
        run_parent(&arguments)
    }
}

/// Report ordinary command or measurement failures on stderr and return a failing exit status.
fn main() -> ExitCode {
    match real_main() {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("memory-sweep: {error}");
            ExitCode::FAILURE
        }
    }
}

/// Exercise allocator layout, case generation, measurement validation and native execution
/// without enabling event collection.
#[cfg(test)]
mod tests {
    use super::*;

    /// Serialize shared native allocator hooks and cache cleanup inside this test process.
    static NATIVE: std::sync::Mutex<()> = std::sync::Mutex::new(());

    /// Seven cases cover each generation cycle and a partial repeat. Check the packed length
    /// against the FFI stride.
    #[test]
    fn generated_records_have_the_documented_width() {
        for workload in Workload::ALL {
            assert_eq!(
                generate_coordinates(workload, 7).unwrap().len(),
                7 * workload.coordinates_per_case()
            );
        }
    }

    /// Check that the tracking prefix leaves both ordinary and page-aligned payloads correctly
    /// aligned.
    #[test]
    fn allocation_layout_preserves_payload_alignment() {
        for alignment in [1, 8, 16, 64, 4_096] {
            let payload = Layout::from_size_align(137, alignment).unwrap();
            let (combined, offset) = allocation_layout(payload).unwrap();
            assert_eq!(combined.align().max(alignment), combined.align());
            assert_eq!(offset % alignment, 0);
        }
    }

    /// Distinguish the full and reduced catalogs and the operations-only selector.
    #[test]
    fn default_and_quick_options_select_the_documented_operation_sets() {
        let default = parse_options(&[]).unwrap();
        assert!(default.include_scaling);
        assert!(default.include_operations);
        assert_eq!(default.operations.len(), 160);

        let quick = parse_options(&["--quick".to_owned()]).unwrap();
        assert_eq!(quick.operations, QUICK_OPERATION_IDS);
        assert_eq!(quick.operations.len(), 13);
        for id in &quick.operations {
            assert!(
                default.operations.contains(id),
                "retired quick workload {id}"
            );
        }

        let operations_only = parse_options(&["--operations-only".to_owned()]).unwrap();
        assert!(!operations_only.include_scaling);
        assert!(operations_only.include_operations);
    }

    /// Construct and execute all fixed native fixtures serially, releasing caches between
    /// operations.
    #[test]
    fn every_comparable_operation_has_an_executable_exactcore_fixture() {
        let _guard = NATIVE.lock().unwrap();
        // SAFETY: initialization has no pointer arguments and tracking remains
        // disabled throughout this catalog contract test.
        assert_eq!(unsafe { ec_memory_tracking_init() }, 0);
        for id in COMPARABLE_OPERATION_IDS {
            let mut operation = PreparedBenchmark::new(id)
                .unwrap_or_else(|error| panic!("could not construct {id}: {error}"));
            operation
                .run_iterations(1)
                .unwrap_or_else(|error| panic!("could not execute {id}: {error}"));
            drop(operation);
            // SAFETY: the operation fixture has been destroyed.
            unsafe { ec_memory_release_caches() };
        }
    }

    /// Compare retained operands without running the leaking native reductions.
    /// The payload must grow when adding a site or a second polynomial.
    #[cfg(target_os = "linux")]
    #[test]
    fn polynomial_fixtures_retain_only_the_requested_inputs() {
        let _guard = NATIVE.lock().unwrap();
        let payload = |id| {
            let row = measure_exact_operation(id, 0).unwrap();
            assert_eq!(row.operation.live_bytes, row.fixture.live_bytes);
            row.fixture
                .live_bytes
                .checked_sub(row.drop_phase.live_bytes)
                .unwrap()
        };
        let cubic = payload("polynomial.sturm_total");
        let at_site = payload("polynomial.horner_at_7");
        let pair = payload("polynomial.gcd_degree");
        let pair_at_site = payload("polynomial.sum_at_7");
        assert!(cubic > 0 && cubic < at_site && cubic < pair);
        assert!(pair_at_site > at_site && pair_at_site > pair);
        assert_eq!(payload("polynomial.cubic_discriminant"), cubic);
        assert_eq!(payload("polynomial.isolate_cubic"), cubic);
        assert_eq!(payload("polynomial.second_derivative_at_7"), at_site);
        assert_eq!(payload("polynomial.shared_factor_resultant"), pair);
        assert!(
            payload("bivariate.difference_at_3_7") < payload("bivariate.eliminate_second_at_7")
        );
    }

    /// Unknown units must never be reported as KiB or converted to a zero reading.
    #[test]
    fn malformed_memory_units_are_rejected() {
        assert_eq!(parse_kib_field("Rss: 42 kB", "Rss:"), Some(43008));
        assert_eq!(parse_kib_field("Rss: 42 bytes", "Rss:"), None);
        assert_eq!(
            parse_kib_field("Rss: 18446744073709551615 kB", "Rss:"),
            None
        );
    }

    /// A duplicate size generates duplicate keys and can bias the slope fit.
    #[test]
    fn duplicate_selections_are_rejected() {
        for (flag, list) in [
            ("--sizes", "4,04"),
            ("--workloads", "line-point,line-point"),
            ("--modes", "streaming,streaming"),
            ("--operations", "real.sqrt.checked,real.sqrt.checked"),
        ] {
            assert!(
                parse_options(&[flag.into(), list.into()]).is_err(),
                "{flag}"
            );
        }
    }

    /// A successful child can still return a complete row from the wrong
    /// run. Check the key, numeric fields and checksum for fixed operations
    /// and both forms of scaling checksum, including a partial native cycle.
    #[cfg(target_os = "linux")]
    #[test]
    fn worker_rows_must_match_the_request() {
        use std::os::unix::fs::PermissionsExt;

        let directory = tempfile::tempdir().unwrap();
        let worker = directory.path().join("worker");
        let scaling = || {
            child_row(
                &worker,
                Library::Hyper,
                Workload::LinePoint,
                OutputMode::Materialized,
                3,
                2,
            )
        };
        let fixed = || child_operation_row(&worker, Library::Hyper, "real.sqrt.checked", 2);
        let native = || {
            child_row(
                &worker,
                Library::ExactCore,
                Workload::TrianglePair,
                OutputMode::Streaming,
                3,
                2,
            )
        };
        for (key, checksum, request) in [
            (
                ["Hyper", "line-point.checked", "materialized", "3", "2", "6"],
                "6",
                &scaling as &dyn Fn() -> _,
            ),
            (
                [
                    "exactCorelib",
                    "triangle-pair.checked",
                    "streaming",
                    "3",
                    "2",
                    "6",
                ],
                "14",
                &native,
            ),
            (
                ["Hyper", "real.sqrt.checked", "streaming", "1", "2", "2"],
                "2",
                &fixed,
            ),
        ] {
            let mut fields = vec!["0"; TSV_HEADER.split('\t').count()];
            fields[..6].copy_from_slice(&key);
            *fields.last_mut().unwrap() = checksum;
            let respond = |fields: &[&str]| {
                let row = fields.join("\t");
                fs::write(&worker, format!("#!/bin/sh\nprintf '%s\\n' '{row}'\n")).unwrap();
                fs::set_permissions(&worker, fs::Permissions::from_mode(0o700)).unwrap();
                row
            };
            let valid = respond(&fields);
            assert_eq!(request().unwrap(), valid);
            for i in 0..key.len() {
                fields[i] = match i {
                    0 if key[0] == "exactCorelib" => "Hyper",
                    0 => "exactCorelib",
                    1 => "real.ln.checked",
                    2 if key[2] == "streaming" => "materialized",
                    2 => "streaming",
                    _ => "9",
                };
                respond(&fields);
                assert!(request().is_err(), "accepted changed column {i}");
                fields[i] = key[i];
            }
            for (name, value) in [
                ("checksum", "0"),
                ("operation_live_bytes", "-1"),
                ("fixture_peak_live_bytes", "1.5"),
                ("operation_live_delta_bytes", "wrong"),
                ("final_rss_bytes", "18446744073709551616"),
            ] {
                let i = TSV_HEADER
                    .split('\t')
                    .position(|field| field == name)
                    .unwrap();
                let valid = fields[i];
                fields[i] = value;
                respond(&fields);
                assert!(request().is_err(), "accepted {name}={value}");
                fields[i] = valid;
            }
        }
    }

    /// An on-line case changed to a left turn must fail even with a certified answer.
    #[test]
    fn wrong_line_side_stops_both_output_modes() {
        let fixture = HyperFixture::new(Workload::LinePoint, &[0, 0, 13, 5, 3, 11], 1).unwrap();
        for mode in OutputMode::ALL {
            assert!(fixture.run(2, mode).is_err());
        }
    }
    /// Accept a zero reading and reject missing or overflowing process counters.
    #[test]
    fn required_process_readings() {
        let rollup = "Rss: 5 kB\nPss: 2 kB\nPrivate_Clean: 0 kB\nPrivate_Dirty: 1 kB";
        assert_eq!(
            memory_fields("VmHWM: 6 kB", rollup).unwrap().private_bytes,
            1024
        );
        assert!(memory_fields("", rollup).is_err());
        assert!(memory_fields("VmHWM: 6 kB", "").is_err());
        assert!(
            memory_fields(
                "VmHWM: 6 kB",
                &rollup.replace("0 kB", "18014398509481983 kB")
            )
            .is_err()
        );
    }

    /// Fail on incomplete and surplus packed records before constructing native inputs.
    #[test]
    fn record_extents_and_work_must_fit() {
        for workload in Workload::ALL {
            assert!(generate_coordinates(workload, usize::MAX).is_err());
            for len in [
                workload.coordinates_per_case() - 1,
                workload.coordinates_per_case() + 1,
            ] {
                let coordinates = vec![0; len];
                assert!(HyperFixture::new(workload, &coordinates, 1).is_err());
                assert!(NativeFixture::new(workload, &coordinates, 1).is_err());
            }
        }
        assert!(output_capacity(usize::MAX, 2).is_err());
        assert!(batch::<i64>(usize::MAX).is_err());
        let input = [
            "Hyper",
            "line-point",
            "streaming",
            "2",
            "18446744073709551615",
        ]
        .map(String::from);
        assert_eq!(run_worker(&input).unwrap_err(), "work or checksum overflow");
    }

    /// Neither an unresolved query nor a correct label with a terminal
    /// receipt counts as completion of the scaling grid.
    #[test]
    fn reject_uncertified_scaling_cases() {
        use hyperlimit::{Escalation, RefinementNeed};
        for mode in OutputMode::ALL {
            let run =
                |output: PredicateOutcome<bool>| run_cases(&[()], 1, mode, |_| output, |_, v| *v);
            assert!(
                run(PredicateOutcome::Decided {
                    value: true,
                    certainty: Certainty::Approximate,
                    stage: Escalation::Refined
                })
                .is_err()
            );
            assert!(
                run(PredicateOutcome::Unknown {
                    needed: RefinementNeed::Unsupported,
                    stage: Escalation::Undecided
                })
                .is_err()
            );
        }
    }

    /// A repeated endpoint gives a zero determinant for every query.
    /// It must not count as the on-line record, even after a full cycle.
    #[test]
    fn scaling_lines_require_a_direction() {
        let _guard = NATIVE.lock().unwrap();
        // SAFETY: serialized initialization precedes native calls.
        assert_eq!(unsafe { ec_memory_tracking_init() }, 0);
        let workload = Workload::LinePoint;
        for i in [0, 3] {
            let mut data = generate_coordinates(workload, i + 1).unwrap();
            let base = 6 * i;
            data.copy_within(base..base + 2, base + 2);
            let native = NativeFixture::new(workload, &data, i + 1);
            let hyper = HyperFixture::new(workload, &data, i + 1);
            assert_eq!((native.is_err(), hyper.is_err()), (true, true));
        }
    }

    /// The vertical line at x = 2³² is distinct from the origin.
    /// Its two side tests reverse if native conversion truncates to 32 bits.
    #[test]
    fn scaling_lines_keep_wide_coordinates() {
        let _guard = NATIVE.lock().unwrap();
        // SAFETY: serialized initialization precedes native calls.
        assert_eq!(unsafe { ec_memory_tracking_init() }, 0);
        let x = 1_i64 << 32;
        let data = [x, 0, x, 1, x, 2, x, 0, x, 1, 1, 2, -x, 0, -x, 1, -1, 2];
        let mut native = NativeFixture::new(Workload::LinePoint, &data, 3).unwrap();
        let hyper = HyperFixture::new(Workload::LinePoint, &data, 3).unwrap();
        for mode in OutputMode::ALL {
            assert_eq!(native.run(2, mode).unwrap(), 12);
            assert_eq!(hyper.run(2, mode).unwrap(), 6);
        }
    }

    /// Refuse unsafe native clipping and invalid normals before either
    /// output mode can run. Also check a bad second record.
    #[test]
    fn scaling_triangle_inputs_respect_the_native_domain() {
        let _guard = NATIVE.lock().unwrap();
        // SAFETY: serialized initialization precedes native calls.
        assert_eq!(unsafe { ec_memory_tracking_init() }, 0);
        let mut points = generate_coordinates(Workload::TrianglePoint, 2).unwrap();
        points[23] += 1;
        assert!(NativeFixture::new(Workload::TrianglePoint, &points, 2).is_err());
        assert!(NativeFixture::new(Workload::TrianglePoint, &[0; 12], 1).is_err());
        let mut pair = generate_coordinates(Workload::TrianglePair, 1).unwrap();
        pair.copy_within(..9, 9);
        assert!(NativeFixture::new(Workload::TrianglePair, &pair, 1).is_err());
        pair[9..].fill(0);
        assert!(NativeFixture::new(Workload::TrianglePair, &pair, 1).is_err());
    }

    /// Cover every phase of each geometry cycle, including the last partial
    /// cycle. Both implementations check the classes before contributing to
    /// their own observation counters.
    #[test]
    fn scaling_cycles_and_native_failures() {
        let _guard = NATIVE.lock().unwrap();
        // SAFETY: serialized initialization precedes all native fixtures here.
        assert_eq!(unsafe { ec_memory_tracking_init() }, 0);
        for (workload, expected) in [
            (Workload::LinePoint, 28),
            (Workload::TrianglePoint, 10),
            (Workload::TrianglePair, 30),
        ] {
            let coordinates = generate_coordinates(workload, 7).unwrap();
            let mut native = NativeFixture::new(workload, &coordinates, 7).unwrap();
            let hyper = HyperFixture::new(workload, &coordinates, 7).unwrap();
            for mode in OutputMode::ALL {
                assert_eq!(native.run(2, mode).unwrap(), expected);
                assert_eq!(hyper.run(2, mode).unwrap(), 14);
            }
        }
        let mut wrong = NativeFixture::new(Workload::LinePoint, &[0, 0, 13, 5, 3, 11], 1).unwrap();
        for mode in OutputMode::ALL {
            assert!(wrong.run(2, mode).unwrap_err().contains("(-3)"));
        }
        assert!(wrong.run(0, OutputMode::Streaming).is_err());
        // A rejected reservation must leave the native fixture usable.
        let mut small = NativeFixture::new(
            Workload::LinePoint,
            &generate_coordinates(Workload::LinePoint, 2).unwrap(),
            2,
        )
        .unwrap();
        assert_eq!(
            small.run(u64::MAX, OutputMode::Materialized).unwrap_err(),
            "native sweep allocation failed"
        );
        assert_eq!(small.run(1, OutputMode::Streaming).unwrap(), 3);
        // Two times this count fits size_t but the int payload cannot fit.
        // A failed reserve must report allocation refusal and publish nothing.
        for divisor in [2, 6] {
            // Dividing by six also keeps the worker's three-per-query bound in range.
            let mut sentinel = 123;
            // SAFETY: the live handle is exclusive and the output is writable.
            let status = unsafe {
                ec_memory_fixture_run(
                    small.handle.as_ptr(),
                    (usize::MAX / divisor) as u64,
                    1,
                    &mut sentinel,
                )
            };
            assert_eq!(status, -2);
            assert_eq!(sentinel, 123);
        }
        assert_eq!(small.run(1, OutputMode::Materialized).unwrap(), 3);
    }
}
