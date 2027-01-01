//! In-process exactCorelib oracle used by the differential suites.
//!
//! The public functions in this crate are intentionally thin. They preserve the
//! operation boundaries of exactCorelib so test code can compare those results
//! with the corresponding Hyper APIs. Run native tests with one test thread.
//! The external geometry implementation has failed under concurrent use.
//!
//! Inputs are small comparison fixtures. Rational text uses GMP base detection,
//! including octal for a leading zero. A parse error or zero denominator yields
//! status −4 on real and rational queries except rational comparison
//! (−2). See [`real`] for finite projection, domain and sign limits.
//! Respect each operation's mathematical domain.
//! Interior NULs are invalid input. See [`polynomial`] for coefficient
//! shapes, signed degree limits and native reduction hazards.
//! Native assertions and allocator aborts can terminate the process.
//!
//! Decimal text queries deliver one complete string or both components
//! together. [`OracleError::status`] includes malformed delivery (−2),
//! caught allocation failure (−5), unrepresentable size (−6) and caught
//! callback panic (255). CORE's decimal buffer size, including sign,
//! possible separator and terminator, must fit a C++ int. This is no
//! bound on arithmetic work or native memory. Floating-point observations lose
//! exactness. Check the operation result before using a projection.
//! Integer relations can include
//! negative geometric outcomes as well as adapter errors. No common sign test
//! distinguishes the two. See [`linear`] for the limitations of matrix
//! and vector observations. [`lines`] and [`spatial`] separate native
//! relation failures from signed observations. [`metrics`] checks distance
//! domains and keeps metric signs separate from projections.
//! [`determinants`] separates orientation signs from rounded values
//! and rejects degenerate circles before native construction.
//! [`triangles`] preserves known native discrepancies while blocking
//! unsafe clipping and invalid supports.
//! Integer powers require an exponent magnitude
//! that fits C++ long.
//!
//! Matrix inputs are row-major squares with a signed C++ int element count.
//! Order zero uses the empty product determinant and empty output matrices in
//! the adapter before native construction. Univariate inputs are nonempty
//! ascending coefficient lists with length fitting C++ int.
//! Supply valid divisors and nondegenerate supports where required.

use hyperlimit::{Certainty, PredicateOutcome};
use std::ffi::{c_char, c_int, c_void};
use std::fmt;
use std::marker::PhantomData;
use std::ptr::NonNull;
use std::rc::Rc;

mod text;
use text::c_string;

pub mod complex;
pub mod complex_benchmark;
pub mod cubic_benchmark;
#[cfg(feature = "curve")]
pub mod curve_benchmark;
pub mod determinant_benchmark;
pub mod determinants;
mod distance_benchmark;
pub mod linear;
pub mod linear_benchmark;
pub mod lines;
pub mod matrix_benchmark;
#[cfg(feature = "mesh")]
pub mod mesh_benchmark;
pub mod metrics;
/// Concrete workload names accepted by both measurement paths.
mod operation_catalog;
#[cfg(feature = "path")]
pub mod path_benchmark;
pub mod planar_benchmark;
pub mod polynomial;
pub mod polynomial_benchmark;
pub mod rational;
pub mod rational_benchmark;
pub mod real;
pub mod real_benchmark;
/// Checked planar and spatial relations shared across measurement paths.
mod relation_benchmark;
pub mod spatial;
/// Shared spatial triangle inputs and checked Boolean projections.
mod triangle_benchmark;
pub mod triangles;
pub mod vector_benchmark;

/// Fixed point distances with checked retained results and one-shot projections.
pub use distance_benchmark::DistanceBenchmark;
/// All concrete Criterion IDs, including feature-specific suites.
pub use operation_catalog::COMPARABLE_OPERATION_IDS;
/// Fixed witnesses and evaluators for line, segment and plane comparisons.
pub use relation_benchmark::{RELATION_BENCHMARKS, RelationBenchmark};
/// Shared checked spatial triangle fixtures for latency and memory measurement.
pub use triangle_benchmark::TriangleBenchmark;

#[cfg(feature = "memory-profile")]
/// Retained Rust operations used by the isolated allocation worker.
mod memory_operations;

#[cfg(feature = "memory-profile")]
/// Retained Rust fixtures for allocator-instrumented workers.
pub use memory_operations::HyperMemoryOperation;

/// Extract a fixture decision backed by an exact or certified filtered result.
/// Panics on an unresolved or approximate outcome, even if the policy
/// permits approximation. Use only where the comparison requires a
/// certified answer and does not need to distinguish the deciding stage.
pub fn certified<T: std::fmt::Debug>(outcome: PredicateOutcome<T>) -> T {
    match outcome {
        PredicateOutcome::Decided {
            value,
            certainty: Certainty::Exact | Certainty::Filtered,
            ..
        } => value,
        other => panic!("uncertified benchmark: {other:?}"),
    }
}

/// Opaque native fixture. Only the C++ adapter may inspect or destroy it.
#[repr(C)]
struct NativeBenchmarkFixture {
    /// Prevent construction outside the adapter. This is never read across the ABI.
    _private: [u8; 0],
}

unsafe extern "C" {
    /// Allocate a native fixture selected by a NUL-terminated catalog ID.
    fn ec_benchmark_fixture_new(operation_id: *const c_char) -> *mut NativeBenchmarkFixture;
    /// Copy one packed relation witness after checking its family and element count.
    fn ec_benchmark_relation_new(
        family: c_int,
        operation: c_int,
        coordinates: *const i64,
        count: usize,
        expected: c_int,
    ) -> *mut NativeBenchmarkFixture;
    /// Copy two to four components per input. A null right pointer
    /// selects the norm. Each projection must fall in the closed range.
    fn ec_benchmark_vector_projection_new(
        count: usize,
        left: *const i64,
        right: *const i64,
        low: f64,
        high: f64,
    ) -> *mut NativeBenchmarkFixture;
    /// Copy the vector or square operands and one integer target per
    /// output. A null second operand is required for unary operations.
    fn ec_benchmark_linear_new(
        operation: c_int,
        count: usize,
        left: *const i64,
        right: *const i64,
        outputs: usize,
        expected: *const i32,
    ) -> *mut NativeBenchmarkFixture;
    /// Retain one 3×3 or 4×4 integer matrix, or return null on failure.
    fn ec_benchmark_inverse_new(count: usize, values: *const i64) -> *mut NativeBenchmarkFixture;
    /// Copy the selected XYZ triples or return null on invalid or unsafe input.
    fn ec_benchmark_triangle_new(
        operation: c_int,
        coordinates: *const i64,
        count: usize,
        expected: c_int,
    ) -> *mut NativeBenchmarkFixture;
    /// Run the fixture synchronously, returning zero on success or a negative status.
    fn ec_benchmark_fixture_run(fixture: *mut NativeBenchmarkFixture, iterations: u64) -> c_int;
    /// Delete the unique native allocation and its captured inputs.
    fn ec_benchmark_fixture_free(fixture: *mut NativeBenchmarkFixture);

    /// Borrow interleaved coordinates. Deliver a nonempty result in one
    /// synchronous call with the flat index count. No pointers are retained.
    fn ec_empty_circle_triples(
        xy: *const i64,
        point_count: usize,
        receive: Option<unsafe extern "C" fn(*mut c_void, *const u32, usize) -> c_int>,
        context: *mut c_void,
    ) -> c_int;
}

/// A benchmark-only exactCore fixture that retains the fixed inputs
/// across calls. Each iteration may still allocate temporaries, copy
/// destructive operands, construct results and check the observation.
/// For example, bivariate elimination copies both grids before reduction.
///
/// Keep calls serial. This handle is neither `Send` nor `Sync`. Dropping
/// it releases the captured inputs. CORE can leak allocations during
/// arithmetic, including polynomial pseudo-division. Use separate worker
/// processes when measuring retained memory.
pub struct PreparedBenchmark {
    /// Unique C++ allocation, released in Drop even when iteration fails.
    native: NonNull<NativeBenchmarkFixture>,
    /// Keep ownership and calls local to the thread that constructed the fixture.
    _not_send_or_sync: PhantomData<Rc<()>>,
}

impl PreparedBenchmark {
    /// Constructs a retained fixture from a Criterion ID. Unknown IDs and
    /// native construction failures return status −1, as does an embedded
    /// NUL. A refused Rust copy of the fixture ID returns −5.
    pub fn new(operation_id: &str) -> Result<Self, OracleError> {
        let (native, constructor) = if let Some(query) = TriangleBenchmark::from_id(operation_id) {
            let coordinates = query.coordinates();
            // SAFETY: the fixture copies the exact slice for this selector.
            let native = unsafe {
                ec_benchmark_triangle_new(
                    query as i32,
                    coordinates.as_ptr(),
                    coordinates.len(),
                    i32::from(query.expected()),
                )
            };
            (native, "ec_benchmark_triangle_new")
        } else if let Some(query) = DistanceBenchmark::from_id(operation_id) {
            (query.native(), "ec_benchmark_distance_new")
        } else if let Some(query) = rational_benchmark::RationalBenchmark::find(operation_id) {
            (query.native(), "ec_benchmark_rational_new")
        } else if let Some(query) = real_benchmark::RealBenchmark::find(operation_id) {
            (query.native(), "ec_benchmark_real_new")
        } else if let Some(query) = complex_benchmark::ComplexBenchmark::find(operation_id) {
            (query.native(), "ec_benchmark_complex_new")
        } else if let Some(query) = vector_benchmark::VectorProjection::find(operation_id) {
            (query.native(), "ec_benchmark_vector_projection_new")
        } else if let Some(query) = linear_benchmark::LinearProjection::find(operation_id) {
            (query.native(), "ec_benchmark_linear_new")
        } else if let Some(input) = matrix_benchmark::inverse_input(operation_id) {
            // SAFETY: the complete square lives through the native copy.
            let native = unsafe { ec_benchmark_inverse_new(input.len(), input.as_ptr()) };
            (native, "ec_benchmark_inverse_new")
        } else if let Some(query) = RelationBenchmark::find(operation_id) {
            (query.native(), "ec_benchmark_relation_new")
        } else {
            let operation = c_string(operation_id, "ec_benchmark_fixture_new", -1)?;
            // SAFETY: `operation` is a live NUL-terminated string for this call.
            let native = unsafe { ec_benchmark_fixture_new(operation.as_ptr()) };
            (native, "ec_benchmark_fixture_new")
        };
        let native = NonNull::new(native).ok_or(OracleError {
            status: -1,
            operation: constructor,
        })?;
        Ok(Self {
            native,
            _not_send_or_sync: PhantomData,
        })
    }

    /// Repeat the prepared operation between compiler barriers. Zero iterations
    /// skip the operation and its checks. Only status zero indicates success.
    /// Preserve any unexpected status. A caught native exception, including
    /// a result mismatch, stops the loop and returns status −2. The error
    /// omits the number of completed iterations. Work per iteration is unbounded.
    pub fn run_iterations(&mut self, iterations: u64) -> Result<(), OracleError> {
        // SAFETY: `native` is uniquely borrowed and remains valid until `Drop`.
        let status = unsafe { ec_benchmark_fixture_run(self.native.as_ptr(), iterations) };
        finish("ec_benchmark_fixture_run", status, ())
    }
}

impl Drop for PreparedBenchmark {
    /// Release the captured native inputs and the loop object exactly once.
    fn drop(&mut self) {
        // SAFETY: this is the unique owning pointer and is freed exactly once.
        unsafe { ec_benchmark_fixture_free(self.native.as_ptr()) };
    }
}

/// Failure reported by the C ABI adapter.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct OracleError {
    /// ExactCore adapter status code.
    pub status: i32,
    /// Operation that failed.
    pub operation: &'static str,
}

impl fmt::Display for OracleError {
    /// Include both the adapter operation and its unchanged numerical status.
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            formatter,
            "{} failed with exactCore status {}",
            self.operation, self.status
        )
    }
}

impl std::error::Error for OracleError {}

/// Accept only native Boolean reports, preserving all unexpected codes.
fn boolean_result(operation: &'static str, status: i32) -> Result<bool, OracleError> {
    match status {
        0 => Ok(false),
        1 => Ok(true),
        _ => Err(OracleError { status, operation }),
    }
}

/// For signs and dimensions, −1 is a geometric observation.
fn signed_result(operation: &'static str, status: i32) -> Result<i32, OracleError> {
    match status {
        -1..=1 => Ok(status),
        _ => Err(OracleError { status, operation }),
    }
}

/// Return only completed observations. Drop any partially filled buffer.
fn finish<T>(operation: &'static str, status: c_int, value: T) -> Result<T, OracleError> {
    if status == 0 {
        Ok(value)
    } else {
        Err(OracleError { operation, status })
    }
}

/// Copy the complete native result with one checked reservation. Reject
/// malformed buffers (−1), incomplete triples (−2), unrepresentable sizes
/// (−6) and allocation refusal (−3). Contain unwinding panics (255).
///
/// # Safety
/// For a well-formed shape, the caller must lend a live contiguous array
/// of `count` indices and exclusive access to the fresh output vector in
/// `context`. The buffers must not overlap.
unsafe extern "C" fn receive_triples(
    context: *mut c_void,
    indices: *const u32,
    count: usize,
) -> c_int {
    if context.is_null() || indices.is_null() {
        return -1;
    }
    if count > isize::MAX as usize / size_of::<u32>() {
        return -6;
    }
    if !count.is_multiple_of(3) {
        return -2;
    }
    std::panic::catch_unwind(|| {
        // SAFETY: both borrows end before the native vector is destroyed.
        // The shape checks establish a representable slice of complete triples.
        let cells = unsafe { std::slice::from_raw_parts(indices.cast::<[u32; 3]>(), count / 3) };
        let triples = unsafe { &mut *context.cast::<Vec<[u32; 3]>>() };
        if triples.try_reserve_exact(cells.len()).is_err() {
            return -3;
        }
        triples.extend_from_slice(cells);
        0
    })
    .unwrap_or(255)
}

/// Enumerate noncollinear site triples whose open circumdisk contains no
/// input point. Return increasing zero-based indices in lexicographic order.
/// Coincident sites keep distinct indices. A cocircular square contributes
/// all four triples, which overlap. Fewer than three sites or a collinear
/// input yield an empty vector.
///
/// The exactCore scalar scan uses O(n⁴) predicates, O(n) input expressions
/// and storage proportional to the accepted triples (up to O(n³)). The
/// native index list stays live during the single Rust copy. These
/// counts do not bound scalar work or memory. Use small comparison fixtures.
/// The caller receives no partial result. [`OracleError::status`] distinguishes
/// missing arguments (−1), incomplete native triples (−2),
/// an output reservation failure (−3), a native exception (−4), a caught
/// native allocation failure (−5), an unrepresentable buffer size or site
/// index (−6), and a caught Rust panic (255). Aborting allocators and native
/// assertions can still terminate the process.
pub fn empty_circle_triples(points: &[[i64; 2]]) -> Result<Vec<[u32; 3]>, OracleError> {
    let mut triples = Vec::new();
    // SAFETY: the flat view borrows two consecutive coordinates per site.
    // The native scan only reads the input and uses the output exclusively
    // through receive_triples before returning. Neither pointer escapes.
    let status = unsafe {
        ec_empty_circle_triples(
            points.as_flattened().as_ptr(),
            points.len(),
            Some(receive_triples),
            std::ptr::from_mut(&mut triples).cast(),
        )
    };
    if status != 0 {
        return Err(OracleError {
            status,
            operation: "empty_circle_triples",
        });
    }
    Ok(triples)
}

#[cfg(test)]
/// Check static linkage and retained fixture lifetime across the C ABI.
mod smoke_tests {
    use super::*;

    /// The retained ABI has no result payload. A positive status is
    /// still an error, even when the same code could be a geometric sign.
    #[test]
    fn only_zero_completes_a_retained_run() {
        let operation = "ec_benchmark_fixture_run";
        assert_eq!(finish(operation, 0, ()), Ok(()));
        for status in [-2, -1, 1, 255] {
            assert_eq!(
                finish(operation, status, ()),
                Err(OracleError { status, operation })
            );
        }
    }

    /// Null arguments and an impossible site count fail before any
    /// coordinate access. A tied scan forwards the receiver status once.
    #[test]
    fn empty_circle_scan_checks_inputs_and_stops_at_refusal() {
        /// Count the indices delivered and reject the result with a distinct
        /// positive status, which must never become a successful count.
        ///
        /// # Safety
        /// The context must point to the test's exclusively borrowed counter.
        unsafe extern "C" fn stop(context: *mut c_void, _: *const u32, count: usize) -> c_int {
            // SAFETY: the test supplies its counter for this synchronous call.
            let record = unsafe { &mut *context.cast::<(usize, usize)>() };
            record.0 += 1;
            record.1 = count;
            255
        }
        let sites = [0_i64, 0, 4, 0, 4, 4, 0, 4];
        let xy = sites.as_ptr();
        let mut calls = (0_usize, 0_usize);
        let context = std::ptr::from_mut(&mut calls).cast();
        // SAFETY: invalid shapes and nulls are defined rejection cases.
        // The only accepted nonempty input has four complete pairs and a
        // receiver borrowing the counter until this call returns.
        unsafe {
            assert_eq!(
                ec_empty_circle_triples(std::ptr::null(), 0, Some(stop), context),
                0
            );
            assert_eq!(
                ec_empty_circle_triples(std::ptr::null(), 4, Some(stop), context),
                -1
            );
            assert_eq!(ec_empty_circle_triples(xy, 4, None, context), -1);
            assert_eq!(
                ec_empty_circle_triples(xy, 4, Some(stop), std::ptr::null_mut()),
                -1
            );
            assert_eq!(
                ec_empty_circle_triples(xy, usize::MAX, Some(stop), context),
                -6
            );
            #[cfg(target_pointer_width = "64")]
            assert_eq!(
                ec_empty_circle_triples(xy, u32::MAX as usize + 2, Some(stop), context),
                -6
            );
            assert_eq!(ec_empty_circle_triples(xy, 4, Some(stop), context), 255);
        }
        assert_eq!(calls, (1, 12));
    }

    /// Malformed native output cannot be truncated to a successful prefix.
    #[test]
    fn empty_circle_receiver_rejects_bad_shapes() {
        let mut output = Vec::<[u32; 3]>::new();
        let context = std::ptr::from_mut(&mut output).cast();
        let indices = [0, 1, 2, 3];
        // SAFETY: invalid counts and null pointers are rejected before access.
        // The valid call borrows three initialized indices and a fresh vector.
        unsafe {
            assert_eq!(receive_triples(context, std::ptr::null(), 3), -1);
            assert_eq!(
                receive_triples(std::ptr::null_mut(), indices.as_ptr(), 3),
                -1
            );
            assert_eq!(receive_triples(context, indices.as_ptr(), usize::MAX), -6);
            assert_eq!(receive_triples(context, indices.as_ptr(), 4), -2);
            assert_eq!(receive_triples(context, indices.as_ptr(), 3), 0);
        }
        assert_eq!(output, [[0, 1, 2]]);
    }

    /// Reject short input before the native read. A wrong expectation of −1
    /// must still be checked even though −1 can itself mean a disjoint result.
    #[test]
    fn retained_relation_checks_length_and_disjoint_expectations() {
        let points = [0, 0, 6, 1, 12, 2];
        // SAFETY: both supplied counts are within the live array.
        let make = |count| unsafe { ec_benchmark_relation_new(0, 0, points.as_ptr(), count, -1) };
        assert!(make(5).is_null());
        let mut fixture = PreparedBenchmark {
            native: NonNull::new(make(6)).unwrap(),
            _not_send_or_sync: PhantomData,
        };
        assert_eq!(
            fixture.run_iterations(1),
            Err(OracleError {
                status: -2,
                operation: "ec_benchmark_fixture_run"
            })
        );
    }

    /// Reject malformed inputs before copying and reject both kinds of
    /// invalid Bareiss result on every nonempty run of the same fixture.
    #[test]
    fn retained_inverse_requires_verified_products() {
        use linear::InverseCheck::{FailedIdentity, ZeroDivisor};
        // SAFETY: the supported count requires a nonnull pointer. The
        // unsupported count is backed by enough live elements.
        unsafe {
            assert!(ec_benchmark_inverse_new(9, std::ptr::null()).is_null());
            assert!(ec_benchmark_inverse_new(4, [0; 4].as_ptr()).is_null());
        }
        for (input, expected) in [
            ([0; 9], ZeroDivisor),
            ([0, 1, 0, 0, 0, 1, 2, 0, 3], FailedIdentity),
        ] {
            assert_eq!(
                linear::bareiss_inverse_projection(&input)
                    .unwrap()
                    .inverse_check,
                expected
            );
            // SAFETY: the constructor copies all nine live elements.
            let native = unsafe { ec_benchmark_inverse_new(input.len(), input.as_ptr()) };
            let mut fixture = PreparedBenchmark {
                native: NonNull::new(native).unwrap(),
                _not_send_or_sync: PhantomData,
            };
            for _ in 0..2 {
                fixture.run_iterations(0).unwrap();
                assert_eq!(
                    fixture.run_iterations(1),
                    Err(OracleError {
                        status: -2,
                        operation: "ec_benchmark_fixture_run",
                    })
                );
            }
        }
    }

    /// A false expected value for a genuine line hit must fail inside the timed loop.
    #[test]
    fn retained_triangle_rejects_wrong_result() {
        let query = TriangleBenchmark::Line;
        let coordinates = query.coordinates();
        // SAFETY: the adapter copies the live array before returning a unique fixture.
        let native = unsafe {
            ec_benchmark_triangle_new(query as i32, coordinates.as_ptr(), coordinates.len(), 0)
        };
        let mut fixture = PreparedBenchmark {
            native: NonNull::new(native).unwrap(),
            _not_send_or_sync: PhantomData,
        };
        fixture.run_iterations(0).unwrap();
        assert_eq!(
            fixture.run_iterations(1),
            Err(OracleError {
                status: -2,
                operation: "ec_benchmark_fixture_run",
            })
        );
    }

    /// Cross the native ABI for exact fraction text, planar sign and distinct roots.
    #[test]
    fn native_oracle_links_and_runs() {
        assert_eq!(
            rational::binary(rational::Binary::Add, "1/3", "1/6").unwrap(),
            "1/2"
        );
        assert_eq!(determinants::orientation2([0, 0, 1, 0, 0, 1]), Ok(1));
        assert_eq!(
            polynomial::root_count(&[-2, 0, 1]),
            Ok(polynomial::RealRootCount::Finite(2))
        );
    }

    /// Reuse the native planar fan, curve, mesh and path fixtures twice and reject an unknown ID.
    #[test]
    fn retained_feature_fixtures_construct_and_run() {
        let feature_operations = [
            "triangulation.delaunay_complex.checked",
            "curve.line_length.checked",
            "curve.line_side.checked",
            "curve.line_contains_point.checked",
            "curve.line_intersection_topology.checked",
            "curve.line_intersection_witness.checked",
            "curve.segment_dispatch.checked",
            "curve.supporting_line_circle.checked",
            "curve.circle_point_distance.checked",
            "curve.circle_circle_relation.checked",
            "mesh.plane_point_classification.checked",
            "mesh.triangle_contains_point.checked",
            "mesh.triangle_contains_point_strictly.checked",
            "mesh.triangle_boundary_point.checked",
            "mesh.triangle_triangle_intersection.checked",
            "path.line_length.checked",
            "path.line_axis_classification.checked",
            "path.line_endpoint_equality.checked",
            "path.line_parameter_order.checked",
            "path.circle_point_membership.checked",
            "path.circle_segment_intersection.checked",
            "path.circle_circle_relation.checked",
        ];

        for operation in feature_operations {
            let mut fixture = PreparedBenchmark::new(operation)
                .unwrap_or_else(|error| panic!("construct {operation}: {error}"));
            fixture
                .run_iterations(2)
                .unwrap_or_else(|error| panic!("run {operation}: {error}"));
        }

        assert!(PreparedBenchmark::new("not-a-benchmark").is_err());
    }
}
