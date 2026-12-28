//! In-process exactCorelib oracle used by the differential suites.
//!
//! The public functions in this crate are intentionally thin. They preserve the
//! operation boundaries of exactCorelib so test code can compare those results
//! with the corresponding Hyper APIs. Run native tests with one test thread.
//! The external geometry implementation has failed under concurrent use.
//!
//! Inputs are small comparison fixtures. Rational text uses GMP base detection,
//! including octal for a leading zero. A parse error or zero denominator yields
//! status −4 for text outputs, −2 for comparison and unary sign, or NaN for
//! floating observations. Respect each operation's mathematical domain.
//! Interior NULs and violated shape assertions panic. Native assertions
//! and process failures are outside the adapter's exception handling.
//!
//! Text outputs have a 65,536-byte limit including the terminator. A negative
//! text status becomes an [`OracleError`]. Floating-point observations lose
//! exactness and may be NaN on native failure. Integer relations can include
//! negative geometric outcomes as well as adapter errors. No common sign test
//! distinguishes the two. The fixtures assume a 64-bit C++ long for integer
//! casts in linear algebra and powers.
//!
//! Matrix inputs are row-major squares with a signed C++ int element count.
//! Order zero uses the empty product determinant and empty output matrices in
//! Rust because the native constructors require a first element. Univariate
//! inputs are nonempty ascending coefficient lists with length fitting C++ int.
//! Supply valid divisors and nondegenerate supports where required.

use hyperlimit::{Certainty, PredicateOutcome};
use std::ffi::{CStr, CString, c_char, c_double, c_int, c_void};
use std::fmt;
use std::marker::PhantomData;
use std::ptr::NonNull;
use std::rc::Rc;

pub mod cubic_benchmark;
#[cfg(feature = "curve")]
pub mod curve_benchmark;
#[cfg(feature = "mesh")]
pub mod mesh_benchmark;
/// Concrete workload names accepted by both measurement paths.
mod operation_catalog;
#[cfg(feature = "path")]
pub mod path_benchmark;
pub mod planar_benchmark;
pub mod polynomial_benchmark;
/// Checked planar and spatial relations shared across measurement paths.
mod relation_benchmark;
/// Shared spatial triangle inputs and checked Boolean projections.
mod triangle_benchmark;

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

/// Accept either form of certified decision. A benchmark cannot count an
/// unresolved or terminal outcome as completion of these rational fixtures.
fn certified<T: std::fmt::Debug>(outcome: PredicateOutcome<T>) -> T {
    match outcome {
        PredicateOutcome::Decided {
            value,
            certainty: Certainty::Exact | Certainty::Filtered,
            ..
        } => value,
        other => panic!("uncertified benchmark: {other:?}"),
    }
}

/// Fixed byte capacity of each text output buffer, including its C terminator.
const STRING_CAPACITY: usize = 65_536;

/// Link anchor used by the feature-gated memory worker.
///
/// The worker calls this no-op so Cargo propagates this crate's native static
/// archive and link directives into the standalone binary.
#[cfg(feature = "memory-profile")]
pub fn memory_profile_link_anchor() {}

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
    /// Copy six input triples and retain the checked triangle operation, or return null.
    fn ec_benchmark_triangle_new(
        operation: c_int,
        coordinates: *const i64,
        expected: c_int,
    ) -> *mut NativeBenchmarkFixture;
    /// Run the fixture synchronously, returning zero on success or a negative status.
    fn ec_benchmark_fixture_run(fixture: *mut NativeBenchmarkFixture, iterations: u64) -> c_int;
    /// Delete the unique native allocation and its captured inputs.
    fn ec_benchmark_fixture_free(fixture: *mut NativeBenchmarkFixture);

    /// Parse two C strings and write canonical fraction text. A zero divisor returns −3.
    fn ec_rational_binary(
        operation: c_int,
        left: *const c_char,
        right: *const c_char,
        out: *mut c_char,
        out_len: usize,
    ) -> c_int;
    /// Write a canonical unary fraction result. Reciprocating zero returns −3.
    fn ec_rational_unary(
        operation: c_int,
        value: *const c_char,
        out: *mut c_char,
        out_len: usize,
    ) -> c_int;
    /// Order two fractions as −1, 0 or 1, with −2 for a caught exception.
    fn ec_rational_compare(left: *const c_char, right: *const c_char) -> c_int;
    /// Write separate reduced numerator and denominator strings, stopping on error.
    fn ec_rational_parts(
        value: *const c_char,
        numerator: *mut c_char,
        numerator_len: usize,
        denominator: *mut c_char,
        denominator_len: usize,
    ) -> c_int;
    /// Approximate one rational-based expression. Invalid text, degree or domain gives NaN.
    fn ec_expr_unary(operation: c_int, value: *const c_char, root_degree: u32) -> c_double;
    /// Parse both strings, using the separate signed exponent for integer power.
    fn ec_expr_binary(
        operation: c_int,
        left: *const c_char,
        right: *const c_char,
        integer_parameter: i64,
    ) -> c_double;
    /// Convert π or e to binary64. Unknown selectors return NaN.
    fn ec_expr_constant(operation: c_int) -> c_double;
    /// Return a sign, −2 on invalid input or exception, or −3 on unproved zero.
    fn ec_expr_sign_unary(operation: c_int, value: *const c_char, root_degree: u32) -> c_int;
    /// Write integer text after floor for selector zero or ceiling otherwise.
    fn ec_expr_floor_ceil(
        operation: c_int,
        value: *const c_char,
        out: *mut c_char,
        out_len: usize,
    ) -> c_int;
    /// Read two pairs of fraction strings and write real and imaginary outputs.
    fn ec_complex_binary(
        operation: c_int,
        ar: *const c_char,
        ai: *const c_char,
        br: *const c_char,
        bi: *const c_char,
        real_out: *mut c_char,
        real_len: usize,
        imag_out: *mut c_char,
        imag_len: usize,
    ) -> c_int;
    /// Write the rational sum of the squares of the two Cartesian components.
    fn ec_complex_norm_squared(
        real: *const c_char,
        imag: *const c_char,
        out: *mut c_char,
        out_len: usize,
    ) -> c_int;
    /// Accumulate a rational dot product of two nonempty arrays and convert to binary64.
    fn ec_vector_dot(dimension: u32, left: *const i64, right: *const i64) -> c_double;
    /// Write one binary64 sum or difference per component of two nonempty arrays.
    fn ec_vector_binary(
        operation: c_int,
        dimension: u32,
        left: *const i64,
        right: *const i64,
        out: *mut c_double,
    ) -> c_int;
    /// Read two integer triples and write three binary64 cross product components.
    fn ec_vector_cross3(left: *const i64, right: *const i64, out: *mut c_double) -> c_int;
    /// Sum squares as expressions and convert the square root to binary64.
    fn ec_vector_norm(dimension: u32, values: *const i64) -> c_double;
    /// Return a binary64 view of the native determinant of a nonempty row-major square.
    fn ec_matrix_determinant(dimension: u32, row_major: *const i64) -> c_double;
    /// Read two nonempty squares and write their sum, difference or matrix product.
    fn ec_matrix_binary(
        operation: c_int,
        dimension: u32,
        left: *const i64,
        right: *const i64,
        out: *mut c_double,
    ) -> c_int;
    /// Copy a nonempty square in transposed order to the binary64 destination.
    fn ec_matrix_transpose(dimension: u32, values: *const i64, out: *mut c_double) -> c_int;
    /// Run Bareiss inversion and write the determinant and unscaled adjugate separately.
    fn ec_matrix_adjugate(
        dimension: u32,
        values: *const i64,
        determinant: *mut c_double,
        out: *mut c_double,
    ) -> c_int;
    /// Read three XY pairs and return the signed turn or −2 on exception.
    fn ec_orientation2(coordinates: *const i64) -> c_int;
    /// Convert the signed doubled area of three XY pairs to binary64.
    fn ec_area2(coordinates: *const i64) -> c_double;
    /// Test strict betweenness on three XY pairs. Exceptions return −2.
    fn ec_between2(coordinates: *const i64) -> c_int;
    /// Read four XY pairs for line incidence, direction or intersection dimension.
    fn ec_line2_relation(operation: c_int, coordinates: *const i64) -> c_int;
    /// Write two coordinates for a unique point. Status 1 means no unique point.
    fn ec_line2_intersection(coordinates: *const i64, output: *mut c_double) -> c_int;
    /// Read four XY pairs for segment membership, dimension, coincidence or parallelism.
    fn ec_segment2_relation(operation: c_int, coordinates: *const i64) -> c_int;
    /// Test the fourth XY pair against the oriented circle of the first three.
    fn ec_incircle2(coordinates: *const i64) -> c_int;
    /// Read center and endpoints and sign the native line metric or segment distance excess.
    fn ec_circle2_relation(operation: c_int, radius: i64, coordinates: *const i64) -> c_int;
    /// Read two XY pairs for circle-to-point or circle-to-circle distance.
    fn ec_circle2_distance(
        operation: c_int,
        first_radius: i64,
        second_radius: i64,
        coordinates: *const i64,
    ) -> c_double;
    /// Convert the distance between two XY pairs to binary64.
    fn ec_point2_distance(coordinates: *const i64) -> c_double;
    /// Measure the third XY pair against the infinite line of the first two.
    fn ec_line2_point_distance(coordinates: *const i64) -> c_double;
    /// Measure the third XY pair against the finite segment of the first two.
    fn ec_segment2_point_distance(coordinates: *const i64) -> c_double;
    /// Read four XYZ triples and return orientation or −2 on exception.
    fn ec_orientation3(coordinates: *const i64) -> c_int;
    /// Multiply the tetrahedral volume determinant magnitude by its orientation.
    fn ec_volume3(coordinates: *const i64) -> c_double;
    /// Use four XYZ triples for membership, parallelism, skew, dimension or coincidence.
    fn ec_line3_relation(operation: c_int, coordinates: *const i64) -> c_int;
    /// Read four XYZ triples for membership, dimension, coincidence or coplanarity.
    fn ec_segment3_relation(operation: c_int, coordinates: *const i64) -> c_int;
    /// Read up to six XYZ triples for point, line, segment or second-plane relations.
    fn ec_plane3_relation(operation: c_int, coordinates: *const i64) -> c_int;
    /// Convert the distance between two XYZ triples to binary64.
    fn ec_point3_distance(coordinates: *const i64) -> c_double;
    /// Measure the third XYZ triple against the infinite line of the first two.
    fn ec_line3_point_distance(coordinates: *const i64) -> c_double;
    /// Measure the third XYZ triple against the finite segment of the first two.
    fn ec_segment3_point_distance(coordinates: *const i64) -> c_double;
    /// Measure the fourth XYZ triple against the plane of the first three.
    fn ec_plane3_point_distance(coordinates: *const i64) -> c_double;
    /// Read up to six XYZ triples and return a Boolean or a negative adapter status.
    fn ec_triangle3_relation(operation: c_int, coordinates: *const i64) -> c_int;
    /// Write the integer value of an ascending coefficient array at x.
    fn ec_polynomial_eval(
        coefficients: *const i64,
        coefficient_count: usize,
        x: i64,
        out: *mut c_char,
        out_len: usize,
    ) -> c_int;
    /// Combine two polynomial arrays before evaluation and write integer text.
    /// Selector 3 returns −3 for an all-zero divisor, including padded encodings.
    fn ec_polynomial_binary_eval(
        operation: c_int,
        left: *const i64,
        left_count: usize,
        right: *const i64,
        right_count: usize,
        x: i64,
        out: *mut c_char,
        out_len: usize,
    ) -> c_int;
    /// Differentiate the input the supplied number of times, then write its value at x.
    fn ec_polynomial_derivative_eval(
        coefficients: *const i64,
        coefficient_count: usize,
        order: u32,
        x: i64,
        out: *mut c_char,
        out_len: usize,
    ) -> c_int;
    /// Write the native resultant of two integer polynomials.
    fn ec_polynomial_resultant(
        left: *const i64,
        left_count: usize,
        right: *const i64,
        right_count: usize,
        out: *mut c_char,
        out_len: usize,
    ) -> c_int;
    /// Write the legacy disc result without correcting its sign or scaling.
    fn ec_polynomial_discriminant(
        coefficients: *const i64,
        coefficient_count: usize,
        out: *mut c_char,
        out_len: usize,
    ) -> c_int;
    /// Return the degree of the native polynomial GCD or −4 on exception.
    fn ec_polynomial_gcd_degree(
        left: *const i64,
        left_count: usize,
        right: *const i64,
        right_count: usize,
    ) -> c_int;
    /// Remove repeated factors and return the true degree or −4 on exception.
    fn ec_polynomial_square_free_degree(
        coefficients: *const i64,
        coefficient_count: usize,
    ) -> c_int;
    /// Count distinct real roots. −7 denotes infinitely many, other negatives are failures.
    fn ec_polynomial_root_count(coefficients: *const i64, coefficient_count: usize) -> c_int;
    /// Count on the closed interval of exact integers with the same status convention.
    fn ec_polynomial_root_count_interval(
        coefficients: *const i64,
        coefficient_count: usize,
        lower: i64,
        upper: i64,
    ) -> c_int;
    /// Reserve once for a nonempty projection. Only zero commits the returned pairs.
    fn ec_polynomial_root_interval_projections(
        coefficients: *const i64,
        coefficient_count: usize,
        reserve: Option<unsafe extern "C" fn(*mut c_void, usize, *mut *mut [f64; 2]) -> c_int>,
        context: *mut c_void,
    ) -> c_int;
    /// Read a dense grid with the y exponent varying fastest and write its integer value.
    fn ec_bivariate_eval(
        coefficients: *const i64,
        x_count: usize,
        y_count: usize,
        x: i64,
        y: i64,
        out: *mut c_char,
        out_len: usize,
    ) -> c_int;
    /// Eliminate one coordinate from two same-shaped grids and evaluate in the other.
    fn ec_bivariate_resultant(
        eliminate_y: c_int,
        left: *const i64,
        right: *const i64,
        x_count: usize,
        y_count: usize,
        retained_value: i64,
        out: *mut c_char,
        out_len: usize,
    ) -> c_int;
    /// Borrow interleaved coordinates. Deliver a nonempty result in one
    /// synchronous call with the flat index count. No pointers are retained.
    fn ec_empty_circle_triples(
        xy: *const i64,
        point_count: usize,
        receive: Option<unsafe extern "C" fn(*mut c_void, *const u32, usize) -> c_int>,
        context: *mut c_void,
    ) -> c_int;
}

/// A benchmark-only exactCore fixture whose native inputs outlive every timed
/// iteration.
///
/// Fixtures are deliberately neither `Send` nor `Sync`: the audited exactCore
/// geometry path is not safe to invoke concurrently. Construction may parse
/// fixed benchmark literals and build native objects, but [`Self::run_iterations`]
/// performs neither task.
pub struct PreparedBenchmark {
    /// Unique C++ allocation, released in Drop even when iteration fails.
    native: NonNull<NativeBenchmarkFixture>,
    /// Keep ownership and calls local to the thread that constructed the fixture.
    _not_send_or_sync: PhantomData<Rc<()>>,
}

impl PreparedBenchmark {
    /// Constructs a retained fixture from a Criterion ID. Unknown IDs and
    /// native construction failures return status −1. An embedded NUL panics.
    pub fn new(operation_id: &str) -> Result<Self, OracleError> {
        let (native, constructor) = if let Some(query) = TriangleBenchmark::from_id(operation_id) {
            let coordinates = query.coordinates();
            // SAFETY: the native constructor copies all 18 integers before returning.
            let native = unsafe {
                ec_benchmark_triangle_new(
                    query as i32,
                    coordinates.as_ptr(),
                    i32::from(query.expected()),
                )
            };
            (native, "ec_benchmark_triangle_new")
        } else if let Some(query) = RelationBenchmark::find(operation_id) {
            (query.native(), "ec_benchmark_relation_new")
        } else {
            let operation = c_string(operation_id);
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

    /// Runs only the prepared native operation for the requested iteration
    /// count. The C++ loop contains compiler barriers around every operation.
    /// A native exception, including an unexpected relation result, returns −2.
    pub fn run_iterations(&mut self, iterations: u64) -> Result<(), OracleError> {
        // SAFETY: `native` is uniquely borrowed and remains valid until `Drop`.
        let status = unsafe { ec_benchmark_fixture_run(self.native.as_ptr(), iterations) };
        status_result(status, "ec_benchmark_fixture_run")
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

/// Terminate an adapter input and panic on an interior NUL.
fn c_string(value: &str) -> CString {
    CString::new(value).expect("exactCore oracle input must not contain NUL")
}

/// Allocate a zeroed, fixed-capacity native numeric text destination.
fn output_buffer() -> Vec<c_char> {
    vec![0; STRING_CAPACITY]
}

/// Copy the terminated text of a successful native call. Requires a NUL in
/// the buffer and panics if the prefix is invalid UTF-8.
fn read_output(buffer: &[c_char]) -> String {
    // SAFETY: every successful exactCore string function writes a terminating NUL.
    unsafe { CStr::from_ptr(buffer.as_ptr()) }
        .to_str()
        .expect("exactCore emits ASCII numeric text")
        .to_owned()
}

/// Preserve the native operation and negative status on failure. Discard
/// nonnegative success codes when the payload is delivered separately.
fn status_result(status: i32, operation: &'static str) -> Result<(), OracleError> {
    if status < 0 {
        Err(OracleError { status, operation })
    } else {
        Ok(())
    }
}

/// Rational arithmetic operations shared by CORE `BigRat` and Hyperreal `Rational`.
#[derive(Clone, Copy, Debug)]
#[repr(i32)]
pub enum RationalBinary {
    /// Addition.
    Add = 0,
    /// Subtraction.
    Subtract = 1,
    /// Multiplication.
    Multiply = 2,
    /// Division.
    Divide = 3,
}

/// Unary exact-rational operations.
#[derive(Clone, Copy, Debug)]
#[repr(i32)]
pub enum RationalUnary {
    /// Negation.
    Negate = 0,
    /// Absolute value.
    Absolute = 1,
    /// Reciprocal.
    Reciprocal = 2,
}

/// Exact-real unary operations common to `Expr` and `Real`.
#[derive(Clone, Copy, Debug)]
#[repr(i32)]
pub enum ExprUnary {
    /// Change the sign of the rational argument.
    Negate = 0,
    /// Take the nonnegative magnitude.
    Absolute = 1,
    /// Take the principal square root of a nonnegative argument.
    Sqrt = 2,
    /// Take the real cube root.
    Cbrt = 3,
    /// Use the separate positive root degree. Even roots require nonnegative input.
    RootN = 4,
    /// Raise e to the argument.
    Exp = 5,
    /// Take the natural logarithm of a positive argument.
    Ln = 6,
    /// Take the base-two logarithm of a positive argument.
    Log2 = 7,
    /// Take the base-ten logarithm of a positive argument.
    Log10 = 8,
    /// Evaluate sine in radians.
    Sin = 9,
    /// Evaluate cosine in radians.
    Cos = 10,
    /// Evaluate tangent where cosine is nonzero.
    Tan = 11,
    /// Return the principal arcsine in radians on [−1, 1].
    Asin = 12,
    /// Return the principal arccosine in radians on [−1, 1].
    Acos = 13,
    /// Return the principal arctangent in radians.
    Atan = 14,
    /// Multiply the argument by itself.
    Square = 15,
    /// Raise two to the argument.
    Exp2 = 16,
    /// Raise ten to the argument.
    Exp10 = 17,
    /// Evaluate cotangent where sine is nonzero.
    Cot = 18,
}

/// Exact-real binary operations common to `Expr` and `Real`.
#[derive(Clone, Copy, Debug)]
#[repr(i32)]
pub enum ExprBinary {
    /// Sum the rational-based expressions.
    Add = 0,
    /// Subtract the right expression from the left.
    Subtract = 1,
    /// Multiply the expressions.
    Multiply = 2,
    /// Divide by a nonzero right expression.
    Divide = 3,
    /// Raise the left expression to the separate integer exponent. Both inputs are parsed.
    IntegerPower = 4,
}

/// Cartesian complex arithmetic operations.
#[derive(Clone, Copy, Debug)]
#[repr(i32)]
pub enum ComplexBinary {
    /// Add corresponding Cartesian components.
    Add = 0,
    /// Subtract right components from left components.
    Subtract = 1,
    /// Use complex multiplication with rational components.
    Multiply = 2,
    /// Divide by a nonzero complex number.
    Divide = 3,
}

/// Shared arithmetic selectors for vectors and square matrices.
#[derive(Clone, Copy, Debug)]
#[repr(i32)]
pub enum LinearBinary {
    /// Add entries of equal-shaped operands.
    Add = 0,
    /// Subtract corresponding right entries from the left.
    Subtract = 1,
    /// Multiply square matrices in operand order. The vector wrapper rejects this selector.
    Multiply = 2,
}

/// Evaluates one exact rational operation in CORE and returns canonical text.
pub fn rational_binary(
    operation: RationalBinary,
    left: &str,
    right: &str,
) -> Result<String, OracleError> {
    let left = c_string(left);
    let right = c_string(right);
    let mut out = output_buffer();
    // SAFETY: pointers are valid for the duration of the call and output has declared capacity.
    let status = unsafe {
        ec_rational_binary(
            operation as i32,
            left.as_ptr(),
            right.as_ptr(),
            out.as_mut_ptr(),
            out.len(),
        )
    };
    status_result(status, "rational_binary")?;
    Ok(read_output(&out))
}

/// Evaluates one unary exact-rational operation in CORE.
pub fn rational_unary(operation: RationalUnary, value: &str) -> Result<String, OracleError> {
    let value = c_string(value);
    let mut out = output_buffer();
    // SAFETY: pointers are valid and output has declared capacity.
    let status = unsafe {
        ec_rational_unary(
            operation as i32,
            value.as_ptr(),
            out.as_mut_ptr(),
            out.len(),
        )
    };
    status_result(status, "rational_unary")?;
    Ok(read_output(&out))
}

/// Compares two exact rationals, returning `-1`, `0`, or `1`.
pub fn rational_compare(left: &str, right: &str) -> Result<i32, OracleError> {
    let left = c_string(left);
    let right = c_string(right);
    // SAFETY: both C strings live through the call.
    let status = unsafe { ec_rational_compare(left.as_ptr(), right.as_ptr()) };
    if (-1..=1).contains(&status) {
        Ok(status)
    } else {
        Err(OracleError {
            status,
            operation: "rational_compare",
        })
    }
}

/// Returns CORE's reduced numerator and denominator.
pub fn rational_parts(value: &str) -> Result<(String, String), OracleError> {
    let value = c_string(value);
    let mut numerator = output_buffer();
    let mut denominator = output_buffer();
    // SAFETY: input and both output buffers are valid through the call.
    let status = unsafe {
        ec_rational_parts(
            value.as_ptr(),
            numerator.as_mut_ptr(),
            numerator.len(),
            denominator.as_mut_ptr(),
            denominator.len(),
        )
    };
    status_result(status, "rational_parts")?;
    Ok((read_output(&numerator), read_output(&denominator)))
}

/// Recognize exact zeros on rational inputs before constructing the unary
/// expression, including acos(1). Otherwise return CORE's binary64 projection,
/// which may underflow. Invalid text, degree or real domain and caught exceptions give NaN.
pub fn expr_unary(operation: ExprUnary, value: &str, root_degree: u32) -> f64 {
    let value = c_string(value);
    // SAFETY: the C string lives through the call.
    unsafe { ec_expr_unary(operation as i32, value.as_ptr(), root_degree) }
}

/// Convert a binary CORE expression to binary64. Invalid text, division by zero
/// and negative powers of zero give NaN. Integer power parses both inputs and
/// uses the separate exponent. Its magnitude must fit a C++ long or the result
/// is NaN. Keep it small because CORE builds a factor per repetition.
pub fn expr_binary(operation: ExprBinary, left: &str, right: &str, integer_parameter: i64) -> f64 {
    let left = c_string(left);
    let right = c_string(right);
    // SAFETY: both C strings live through the call.
    unsafe {
        ec_expr_binary(
            operation as i32,
            left.as_ptr(),
            right.as_ptr(),
            integer_parameter,
        )
    }
}

/// Returns CORE's approximation of π (`0`) or e (`1`).
pub fn expr_constant(operation: i32) -> f64 {
    // SAFETY: this function has no pointer arguments.
    unsafe { ec_expr_constant(operation) }
}

/// Return the unary sign (−1, 0 or 1) on valid rational inputs. Exact
/// rational argument identities establish zeros. Other signs come from
/// CORE before binary64 projection. CORE can assert a conditional zero at
/// its refinement limit. Such a zero returns −3, while an invalid root
/// degree, domain violation, invalid text or caught exception returns −2.
/// Neither code denotes a sign.
/// CORE supplies no separate certainty receipt and can log diagnostics.
pub fn expr_sign_unary(operation: ExprUnary, value: &str, root_degree: u32) -> i32 {
    let value = c_string(value);
    // SAFETY: the C string lives through the call.
    unsafe { ec_expr_sign_unary(operation as i32, value.as_ptr(), root_degree) }
}

/// Computes exact floor (`false`) or ceil (`true`) through CORE `Expr`.
pub fn expr_floor_ceil(ceil: bool, value: &str) -> Result<String, OracleError> {
    let value = c_string(value);
    let mut out = output_buffer();
    // SAFETY: pointers are valid and output has declared capacity.
    let status =
        unsafe { ec_expr_floor_ceil(i32::from(ceil), value.as_ptr(), out.as_mut_ptr(), out.len()) };
    status_result(status, "expr_floor_ceil")?;
    Ok(read_output(&out))
}

/// Computes one exact Cartesian complex operation.
pub fn complex_binary(
    operation: ComplexBinary,
    left: (&str, &str),
    right: (&str, &str),
) -> Result<(String, String), OracleError> {
    let ar = c_string(left.0);
    let ai = c_string(left.1);
    let br = c_string(right.0);
    let bi = c_string(right.1);
    let mut real = output_buffer();
    let mut imag = output_buffer();
    // SAFETY: all pointers and buffers are valid through the call.
    let status = unsafe {
        ec_complex_binary(
            operation as i32,
            ar.as_ptr(),
            ai.as_ptr(),
            br.as_ptr(),
            bi.as_ptr(),
            real.as_mut_ptr(),
            real.len(),
            imag.as_mut_ptr(),
            imag.len(),
        )
    };
    status_result(status, "complex_binary")?;
    Ok((read_output(&real), read_output(&imag)))
}

/// Computes `re² + im²` with CORE exact rationals.
pub fn complex_norm_squared(real: &str, imag: &str) -> Result<String, OracleError> {
    let real = c_string(real);
    let imag = c_string(imag);
    let mut out = output_buffer();
    // SAFETY: all pointers are valid through the call.
    let status = unsafe {
        ec_complex_norm_squared(real.as_ptr(), imag.as_ptr(), out.as_mut_ptr(), out.len())
    };
    status_result(status, "complex_norm_squared")?;
    Ok(read_output(&out))
}

/// Return a dimension usable by both the unsigned ABI and the native signed
/// vector length. Panics before truncation if the length exceeds C++ int.
fn vector_dimension(length: usize) -> u32 {
    c_int::try_from(length).expect("vector exceeds CORE signed dimension") as u32
}

/// Return a binary64 view of the rational dot product. Empty vectors give
/// the empty sum locally. Panics on unequal or excessive dimensions.
pub fn vector_dot(left: &[i64], right: &[i64]) -> f64 {
    assert_eq!(left.len(), right.len());
    if left.is_empty() {
        return 0.0;
    }
    let dimension = vector_dimension(left.len());
    // SAFETY: both slices contain the same positive, representable element count.
    unsafe { ec_vector_dot(dimension, left.as_ptr(), right.as_ptr()) }
}

/// Add or subtract equal-length integer vectors and return binary64 components.
/// Empty inputs give an empty vector locally. Panics on multiplication,
/// unequal or excessive dimensions, or native failure.
pub fn vector_binary(operation: LinearBinary, left: &[i64], right: &[i64]) -> Vec<f64> {
    assert_eq!(left.len(), right.len());
    assert!(matches!(
        operation,
        LinearBinary::Add | LinearBinary::Subtract
    ));
    if left.is_empty() {
        return Vec::new();
    }
    let dimension = vector_dimension(left.len());
    let mut out = vec![0.0; left.len()];
    // SAFETY: input and output slices match the declared dimension.
    let status = unsafe {
        ec_vector_binary(
            operation as i32,
            dimension,
            left.as_ptr(),
            right.as_ptr(),
            out.as_mut_ptr(),
        )
    };
    assert_eq!(status, 0, "CORE vector operation failed");
    out
}

/// Computes the CORE 3D cross product.
pub fn vector_cross3(left: [i64; 3], right: [i64; 3]) -> [f64; 3] {
    let mut out = [0.0; 3];
    // SAFETY: all arrays have exactly three elements.
    let status = unsafe { ec_vector_cross3(left.as_ptr(), right.as_ptr(), out.as_mut_ptr()) };
    assert_eq!(status, 0, "CORE cross product failed");
    out
}

/// Convert the Euclidean norm to binary64 via a CORE radical expression.
/// Panics if the length exceeds the unsigned 32-bit ABI count.
pub fn vector_norm(values: &[i64]) -> f64 {
    // SAFETY: the slice contains the declared number of elements.
    unsafe {
        ec_vector_norm(
            u32::try_from(values.len()).expect("vector exceeds ABI length"),
            values.as_ptr(),
        )
    }
}

/// Require a square shape whose total element count fits the signed product
/// in CORE MatrixT. The wrappers handle order zero before native construction.
fn matrix_dimension(values: &[i64]) -> usize {
    assert!(
        c_int::try_from(values.len()).is_ok(),
        "matrix exceeds CORE signed element count"
    );
    let dimension = values.len().isqrt();
    assert_eq!(dimension * dimension, values.len(), "matrix must be square");
    dimension
}

/// Convert a fraction-free determinant to binary64. The pinned native routine
/// has known pivot errors. The empty determinant is one.
pub fn matrix_determinant(values: &[i64]) -> f64 {
    let dimension = matrix_dimension(values);
    if dimension == 0 {
        return 1.0;
    }
    // SAFETY: the slice contains `dimension²` elements.
    unsafe { ec_matrix_determinant(dimension as u32, values.as_ptr()) }
}

/// Computes CORE matrix addition, subtraction, or multiplication.
pub fn matrix_binary(operation: LinearBinary, left: &[i64], right: &[i64]) -> Vec<f64> {
    assert_eq!(left.len(), right.len());
    let dimension = matrix_dimension(left);
    if dimension == 0 {
        return Vec::new();
    }
    let mut out = vec![0.0; left.len()];
    // SAFETY: all slices contain `dimension²` elements.
    let status = unsafe {
        ec_matrix_binary(
            operation as i32,
            dimension as u32,
            left.as_ptr(),
            right.as_ptr(),
            out.as_mut_ptr(),
        )
    };
    assert_eq!(status, 0, "CORE matrix operation failed");
    out
}

/// Transposes a square CORE matrix.
pub fn matrix_transpose(values: &[i64]) -> Vec<f64> {
    let dimension = matrix_dimension(values);
    if dimension == 0 {
        return Vec::new();
    }
    let mut out = vec![0.0; values.len()];
    // SAFETY: input and output contain `dimension²` elements.
    let status =
        unsafe { ec_matrix_transpose(dimension as u32, values.as_ptr(), out.as_mut_ptr()) };
    assert_eq!(status, 0, "CORE transpose failed");
    out
}

/// Return binary64 views of the fraction-free determinant and adjugate.
/// The pinned pivot limitation applies. No division by the determinant is done.
pub fn matrix_adjugate(values: &[i64]) -> (f64, Vec<f64>) {
    let dimension = matrix_dimension(values);
    if dimension == 0 {
        return (1.0, Vec::new());
    }
    let mut determinant = 0.0;
    let mut out = vec![0.0; values.len()];
    // SAFETY: input and output contain `dimension²` elements.
    let status = unsafe {
        ec_matrix_adjugate(
            dimension as u32,
            values.as_ptr(),
            &mut determinant,
            out.as_mut_ptr(),
        )
    };
    assert_eq!(status, 0, "CORE adjugate failed");
    (determinant, out)
}

/// Sign of twice the signed area of three integer points, or −2 on exception.
pub fn orientation2(coordinates: [i64; 6]) -> i32 {
    // SAFETY: the C++ adapter reads six elements.
    unsafe { ec_orientation2(coordinates.as_ptr()) }
}

/// Twice the signed area of three 2D integer points.
pub fn area2(coordinates: [i64; 6]) -> f64 {
    // SAFETY: the C++ adapter reads six elements.
    unsafe { ec_area2(coordinates.as_ptr()) }
}

/// Decode only the two Boolean results of the native betweenness predicate.
/// A caught exception is a failed comparison, never a geometric answer.
fn between_result(status: i32) -> Result<bool, OracleError> {
    match status {
        0 => Ok(false),
        1 => Ok(true),
        _ => Err(OracleError {
            status,
            operation: "ec_between2",
        }),
    }
}

/// Whether the middle point lies strictly between the first and third points.
/// Panics on a native exception or an invalid Boolean status.
pub fn between2(coordinates: [i64; 6]) -> bool {
    // SAFETY: the C++ adapter reads six elements.
    between_result(unsafe { ec_between2(coordinates.as_ptr()) }).expect("CORE betweenness failed")
}

/// Read four XY pairs for orientation, point membership, parallelism,
/// intersection dimension, coincidence, vertical or horizontal direction
/// (selectors 0–6). Panics on short input.
pub fn line2_relation(operation: i32, coordinates: &[i64]) -> i32 {
    assert!(coordinates.len() >= 8);
    // SAFETY: operation-specific input has at least eight elements.
    unsafe { ec_line2_relation(operation, coordinates.as_ptr()) }
}

/// Returns CORE's unique intersection point for two supporting lines, or
/// `None` for parallel/coincident lines.
pub fn line2_intersection(coordinates: [i64; 8]) -> Option<[f64; 2]> {
    let mut output = [0.0; 2];
    // SAFETY: the adapter reads eight inputs and writes two outputs on success.
    let status = unsafe { ec_line2_intersection(coordinates.as_ptr(), output.as_mut_ptr()) };
    match status {
        0 => Some(output),
        1 => None,
        _ => panic!("CORE line intersection failed with status {status}"),
    }
}

/// Read four XY pairs for point membership, intersection dimension,
/// coincidence or parallelism (selectors 0–3). Panics on short input.
pub fn segment2_relation(operation: i32, coordinates: &[i64]) -> i32 {
    assert!(coordinates.len() >= 8);
    // SAFETY: operation-specific input has at least eight elements.
    unsafe { ec_segment2_relation(operation, coordinates.as_ptr()) }
}

/// Returns CORE's orientation-dependent in-circle determinant sign.
pub fn incircle2(coordinates: [i64; 8]) -> i32 {
    // SAFETY: the C++ adapter reads eight elements.
    unsafe { ec_incircle2(coordinates.as_ptr()) }
}

/// Returns the sign of CORE's signed distance from a circle boundary to an
/// infinite line (`0`) or closed segment (`1`). Coordinates are center, start,
/// and end. For a segment the sign compares the minimum center distance with
/// the radius. Negative permits zero, one or two boundary hits. The native
/// line metric can clamp overlaps to zero. A caught exception gives −2.
pub fn circle2_relation(operation: i32, radius: i64, coordinates: [i64; 6]) -> i32 {
    assert!(matches!(operation, 0 | 1));
    assert!(radius >= 0);
    // SAFETY: the C++ adapter reads six coordinate elements.
    unsafe { ec_circle2_relation(operation, radius, coordinates.as_ptr()) }
}

/// Pass integer centers and radii exactly and project only the final distance
/// to binary64. The first coordinate pair is the first center. The second
/// pair is the query point for selector 0 or the second center for selector 1.
/// Selector 0 subtracts the first radius from the point distance.
/// Selector 1 subtracts both radii and clamps negative results to zero, so
/// containment, contact and overlap can all produce zero. Negative radii or
/// other selectors panic. Native exceptions return NaN.
pub fn circle2_distance(
    operation: i32,
    first_radius: i64,
    second_radius: i64,
    coordinates: [i64; 4],
) -> f64 {
    assert!(matches!(operation, 0 | 1));
    assert!(first_radius >= 0 && second_radius >= 0);
    // SAFETY: the adapter reads four coordinate elements.
    unsafe { ec_circle2_distance(operation, first_radius, second_radius, coordinates.as_ptr()) }
}

/// CORE 2D point-to-point distance.
pub fn point2_distance(coordinates: [i64; 4]) -> f64 {
    // SAFETY: the C++ adapter reads four elements.
    unsafe { ec_point2_distance(coordinates.as_ptr()) }
}

/// CORE 2D point-to-line distance; points are line start, line end, query.
pub fn line2_point_distance(coordinates: [i64; 6]) -> f64 {
    // SAFETY: the C++ adapter reads six elements.
    unsafe { ec_line2_point_distance(coordinates.as_ptr()) }
}

/// CORE 2D point-to-segment distance; points are segment start, end, query.
pub fn segment2_point_distance(coordinates: [i64; 6]) -> f64 {
    // SAFETY: the C++ adapter reads six elements.
    unsafe { ec_segment2_point_distance(coordinates.as_ptr()) }
}

/// Orientation sign of four 3D integer points.
pub fn orientation3(coordinates: [i64; 12]) -> i32 {
    // SAFETY: the C++ adapter reads twelve elements.
    unsafe { ec_orientation3(coordinates.as_ptr()) }
}

/// CORE signed tetrahedral determinant (six times signed volume).
pub fn volume3(coordinates: [i64; 12]) -> f64 {
    // SAFETY: the C++ adapter reads twelve elements.
    unsafe { ec_volume3(coordinates.as_ptr()) }
}

/// Read four XYZ triples. Selectors 0–4 test point membership, parallelism,
/// skew, intersection dimension and coincidence. Panics on short input.
pub fn line3_relation(operation: i32, coordinates: &[i64]) -> i32 {
    assert!(coordinates.len() >= 12);
    // SAFETY: operation-specific input has at least twelve elements.
    unsafe { ec_line3_relation(operation, coordinates.as_ptr()) }
}

/// Read four XYZ triples. Selectors 0–3 test point membership, intersection
/// dimension, coincidence and coplanarity. Panics on short input.
pub fn segment3_relation(operation: i32, coordinates: &[i64]) -> i32 {
    assert!(coordinates.len() >= 12);
    // SAFETY: operation-specific input has at least twelve elements.
    unsafe { ec_segment3_relation(operation, coordinates.as_ptr()) }
}

/// Read six XYZ triples. For the first plane ABC, selectors 0–1 query point
/// D, 2–3 line DE, 4–5 segment DE and 6–7 plane DEF. Each pair tests
/// containment and side or intersection dimension, except the last pair
/// which tests parallelism and dimension. Panics on short input.
pub fn plane3_relation(operation: i32, coordinates: &[i64]) -> i32 {
    assert!(coordinates.len() >= 18);
    // SAFETY: operation-specific input has at least eighteen elements.
    unsafe { ec_plane3_relation(operation, coordinates.as_ptr()) }
}

/// CORE 3D point-to-point distance.
pub fn point3_distance(coordinates: [i64; 6]) -> f64 {
    // SAFETY: the C++ adapter reads six elements.
    unsafe { ec_point3_distance(coordinates.as_ptr()) }
}

/// CORE 3D point-to-line distance.
pub fn line3_point_distance(coordinates: [i64; 9]) -> f64 {
    // SAFETY: the C++ adapter reads nine elements.
    unsafe { ec_line3_point_distance(coordinates.as_ptr()) }
}

/// CORE 3D point-to-segment distance.
pub fn segment3_point_distance(coordinates: [i64; 9]) -> f64 {
    // SAFETY: the C++ adapter reads nine elements.
    unsafe { ec_segment3_point_distance(coordinates.as_ptr()) }
}

/// CORE 3D point-to-plane distance.
pub fn plane3_point_distance(coordinates: [i64; 12]) -> f64 {
    // SAFETY: the C++ adapter reads twelve elements.
    unsafe { ec_plane3_point_distance(coordinates.as_ptr()) }
}

/// Invokes a CORE 3D triangle relation on six packed XYZ triples. Panics for
/// fewer than 18 coordinates. ABC defines the triangle. Operations 0–3 test
/// coplanarity, containment, edge membership and strict interior for D.
/// Use a coplanar D for containment and interior. Operations 4–6 intersect
/// the segment DE, infinite line DE or triangle DEF, respectively.
///
/// Returns 0 or 1, −2 for a caught exception or −3 for an unknown operation.
/// This preserves the oracle's known edge-extension and disjointness errors.
pub fn triangle3_relation(operation: i32, coordinates: &[i64]) -> i32 {
    assert!(coordinates.len() >= 18);
    // SAFETY: operation-specific input has at least eighteen elements.
    unsafe { ec_triangle3_relation(operation, coordinates.as_ptr()) }
}

/// Provide a fixed text buffer to one native computation and read it only
/// after checking the operation-specific status for failure.
fn polynomial_output(
    operation: &'static str,
    call: impl FnOnce(*mut c_char, usize) -> i32,
) -> Result<String, OracleError> {
    let mut out = output_buffer();
    let out_len = out.len();
    let status = call(out.as_mut_ptr(), out_len);
    status_result(status, operation)?;
    Ok(read_output(&out))
}

/// Evaluates an ascending-coefficient integer polynomial in CORE.
pub fn polynomial_eval(coefficients: &[i64], x: i64) -> Result<String, OracleError> {
    assert!(!coefficients.is_empty());
    polynomial_output("polynomial_eval", |out, out_len| {
        // SAFETY: coefficient and output buffers match their declared lengths.
        unsafe { ec_polynomial_eval(coefficients.as_ptr(), coefficients.len(), x, out, out_len) }
    })
}

/// Evaluates a CORE polynomial addition (`0`), subtraction (`1`), multiplication (`2`),
/// pseudo-remainder (`3`), or left-after-right composition (`4`) at `x`.
/// Coefficients ascend by power. An empty slice panics. An unknown selector
/// returns status −1 and an all-zero pseudo-divisor returns −3. Trailing
/// divisor zeros are removed before pseudo-division. CORE may cancel common
/// factors of the leading coefficients, so nonmonic divisors can give a
/// different scale from the first signed Hypersolve remainder even after
/// reversing its sign. Only the integer evaluation is returned.
pub fn polynomial_binary_eval(
    operation: i32,
    left: &[i64],
    right: &[i64],
    x: i64,
) -> Result<String, OracleError> {
    assert!(!left.is_empty() && !right.is_empty());
    polynomial_output("polynomial_binary_eval", |out, out_len| {
        // SAFETY: all buffers match their declared lengths.
        unsafe {
            ec_polynomial_binary_eval(
                operation,
                left.as_ptr(),
                left.len(),
                right.as_ptr(),
                right.len(),
                x,
                out,
                out_len,
            )
        }
    })
}

/// Differentiate ascending integer coefficients `order` times and evaluate
/// at `x`. Order zero preserves the input. At or above the coefficient
/// count the derivative is zero without further iterations. Empty input panics.
pub fn polynomial_derivative_eval(
    coefficients: &[i64],
    order: u32,
    x: i64,
) -> Result<String, OracleError> {
    assert!(!coefficients.is_empty());
    polynomial_output("polynomial_derivative_eval", |out, out_len| {
        // SAFETY: coefficient and output buffers match their declared lengths.
        unsafe {
            ec_polynomial_derivative_eval(
                coefficients.as_ptr(),
                coefficients.len(),
                order,
                x,
                out,
                out_len,
            )
        }
    })
}

/// Return CORE's integer resultant for two nonempty coefficient lists.
/// Nonzero results can differ from the Sylvester determinant in both
/// sign and magnitude. A shared factor can hide both discrepancies.
pub fn polynomial_resultant(left: &[i64], right: &[i64]) -> Result<String, OracleError> {
    assert!(!left.is_empty() && !right.is_empty());
    polynomial_output("polynomial_resultant", |out, out_len| {
        // SAFETY: all buffers match their declared lengths.
        unsafe {
            ec_polynomial_resultant(
                left.as_ptr(),
                left.len(),
                right.as_ptr(),
                right.len(),
                out,
                out_len,
            )
        }
    })
}

/// Return CORE's legacy `disc` proxy. It calls CORE's resultant with the
/// derivative, omitting conventional sign and leading-coefficient factors.
/// CORE's resultant can itself differ from the Sylvester determinant.
pub fn polynomial_discriminant(coefficients: &[i64]) -> Result<String, OracleError> {
    assert!(!coefficients.is_empty());
    polynomial_output("polynomial_discriminant", |out, out_len| {
        // SAFETY: all buffers match their declared lengths.
        unsafe {
            ec_polynomial_discriminant(coefficients.as_ptr(), coefficients.len(), out, out_len)
        }
    })
}

/// Return only the degree of CORE's polynomial GCD. A zero polynomial
/// result has degree −1. Caught exceptions return −4. Empty inputs panic.
pub fn polynomial_gcd_degree(left: &[i64], right: &[i64]) -> i32 {
    assert!(!left.is_empty() && !right.is_empty());
    // SAFETY: both slices match their declared lengths.
    unsafe { ec_polynomial_gcd_degree(left.as_ptr(), left.len(), right.as_ptr(), right.len()) }
}

/// Return the degree after CORE removes repeated factors. The zero
/// polynomial has degree −1. Caught exceptions return −4. Empty input panics.
pub fn polynomial_square_free_degree(coefficients: &[i64]) -> i32 {
    assert!(!coefficients.is_empty());
    // SAFETY: the slice matches its declared length.
    unsafe { ec_polynomial_square_free_degree(coefficients.as_ptr(), coefficients.len()) }
}

/// Cardinality of the distinct real zeros in the requested domain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RealRootCount {
    /// Every distinct root contributes one, irrespective of multiplicity.
    Finite(
        /// Number of roots in the domain, including zero for an empty solution set.
        usize,
    ),
    /// The polynomial vanishes throughout a domain of positive length.
    Infinite,
}

/// Decode the zero-polynomial sentinel separately from adapter failures.
fn root_count_result(value: c_int, operation: &'static str) -> Result<RealRootCount, OracleError> {
    match value {
        -7 => Ok(RealRootCount::Infinite),
        0.. => Ok(RealRootCount::Finite(value as usize)),
        status => Err(OracleError { status, operation }),
    }
}

/// Count distinct real roots of an integer polynomial by CORE Sturm
/// variations at its Cauchy bounds. Supply nonempty coefficients in
/// ascending powers. Trailing zeros are allowed. The zero polynomial
/// gives [`RealRootCount::Infinite`].
///
/// [`OracleError::status`] distinguishes invalid input (−1), inconsistent
/// counts (−2), native exceptions (−4), caught native allocation failures
/// (−5) and coefficient counts beyond C++ `int` (−6). Use small fixtures.
/// The native sequence has no work or memory budget.
pub fn polynomial_root_count(coefficients: &[i64]) -> Result<RealRootCount, OracleError> {
    // SAFETY: the native query borrows exactly this slice and rejects empty input.
    let value = unsafe { ec_polynomial_root_count(coefficients.as_ptr(), coefficients.len()) };
    root_count_result(value, "polynomial_root_count")
}

/// Count distinct real roots in `[lower, upper]` with both signed integer
/// bounds represented exactly. A singleton contributes one if the polynomial
/// vanishes there, even for the zero polynomial. Reversed bounds give −1.
/// Coefficients, other failures and resource limits follow [`polynomial_root_count`].
pub fn polynomial_root_count_interval(
    coefficients: &[i64],
    lower: i64,
    upper: i64,
) -> Result<RealRootCount, OracleError> {
    // SAFETY: the native query checks the bounds and borrows only this slice.
    let value = unsafe {
        ec_polynomial_root_count_interval(coefficients.as_ptr(), coefficients.len(), lower, upper)
    };
    root_count_result(value, "polynomial_root_count_interval")
}

/// Lend the native writer exactly one vector of initialized pairs.
/// Keep the pointer unpublished on refusal and contain unwinding panics.
///
/// # Safety
/// Non-null arguments must give exclusive access to a fresh result vector
/// and a separate pointer slot. The writer may fill only the requested
/// pairs, synchronously, before Rust uses the vector again.
unsafe extern "C" fn reserve_root_pairs(
    context: *mut c_void,
    count: usize,
    out: *mut *mut [f64; 2],
) -> c_int {
    if context.is_null() || out.is_null() || count == 0 {
        return -1;
    }
    if count > isize::MAX as usize / size_of::<[f64; 2]>() {
        return -6;
    }
    std::panic::catch_unwind(|| {
        // SAFETY: the caller grants exclusive access through the callback.
        let pairs = unsafe { &mut *context.cast::<Vec<[f64; 2]>>() };
        if pairs.try_reserve_exact(count).is_err() {
            return -3;
        }
        pairs.resize(count, [0.0; 2]);
        // SAFETY: the separate slot is writable and no resize follows.
        unsafe { out.write(pairs.as_mut_ptr()) };
        0
    })
    .unwrap_or(255)
}

/// Project CORE's Sturm intervals to binary64 `[lower, upper]` pairs in
/// native order, one per distinct real root. Rounding can lose containment
/// or collapse separate intervals to identical pairs. Use these observations
/// only for comparison. No real roots yields an empty vector. Infinitely
/// many roots preclude enumeration (status −7).
///
/// Input and native failures follow [`polynomial_root_count`]. Status −2
/// also covers nonfinite or reversed pairs. The recursive native isolator
/// keeps its intervals live during one fallible Rust reservation for the
/// actual output (−3 on refusal, −6 on size overflow, 255 on caught panic).
/// No partial vector escapes. Native stack and allocator aborts remain
/// possible.
pub fn polynomial_root_interval_projections(
    coefficients: &[i64],
) -> Result<Vec<[f64; 2]>, OracleError> {
    let mut pairs = Vec::new();
    // SAFETY: both borrows last through this synchronous call. The writer
    // obtains its sole output buffer from reserve_root_pairs and fills at
    // most the declared pair count before returning.
    let status = unsafe {
        ec_polynomial_root_interval_projections(
            coefficients.as_ptr(),
            coefficients.len(),
            Some(reserve_root_pairs),
            std::ptr::from_mut(&mut pairs).cast(),
        )
    };
    if status != 0 {
        return Err(OracleError {
            status,
            operation: "polynomial_root_interval_projections",
        });
    }
    Ok(pairs)
}

/// Validate a dense grid before constructing native coefficient rows. Each
/// axis must be positive and fit the oracle's signed polynomial dimensions.
/// Compare the checked product so release builds cannot accept a wrapped size.
fn check_grid(length: usize, x_count: usize, y_count: usize) {
    assert!(x_count > 0 && y_count > 0, "empty coefficient grid");
    assert!(
        c_int::try_from(x_count).is_ok() && c_int::try_from(y_count).is_ok(),
        "grid exceeds CORE signed dimensions"
    );
    assert_eq!(
        x_count.checked_mul(y_count),
        Some(length),
        "invalid coefficient count"
    );
}

/// Evaluates a bivariate integer polynomial whose flat layout is
/// `[x_power][y_power]` with `y_power` varying fastest. Panics for empty,
/// unrepresentable or inconsistent grid dimensions.
pub fn bivariate_eval(
    coefficients: &[i64],
    x_count: usize,
    y_count: usize,
    x: i64,
    y: i64,
) -> Result<String, OracleError> {
    check_grid(coefficients.len(), x_count, y_count);
    polynomial_output("bivariate_eval", |out, out_len| {
        // SAFETY: the coefficient grid and output buffer match declared sizes.
        unsafe { ec_bivariate_eval(coefficients.as_ptr(), x_count, y_count, x, y, out, out_len) }
    })
}

/// Eliminate y when requested, otherwise x, and evaluate the resultant at
/// the retained value. Both grids must satisfy [`bivariate_eval`]'s shape
/// requirements and have identical dimensions or the call panics.
pub fn bivariate_resultant_eval(
    eliminate_y: bool,
    left: &[i64],
    right: &[i64],
    x_count: usize,
    y_count: usize,
    retained_value: i64,
) -> Result<String, OracleError> {
    check_grid(left.len(), x_count, y_count);
    check_grid(right.len(), x_count, y_count);
    polynomial_output("bivariate_resultant", |out, out_len| {
        // SAFETY: both coefficient grids and output match declared sizes.
        unsafe {
            ec_bivariate_resultant(
                i32::from(eliminate_y),
                left.as_ptr(),
                right.as_ptr(),
                x_count,
                y_count,
                retained_value,
                out,
                out_len,
            )
        }
    })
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

    /// Reject impossible shapes before reading coefficients or publishing
    /// a buffer. Even positive callback failures must reach the caller.
    #[test]
    fn sturm_queries_check_lengths_and_forward_refusal() {
        /// Decline a reservation without dereferencing either pointer.
        unsafe extern "C" fn decline(_: *mut c_void, _: usize, _: *mut *mut [f64; 2]) -> c_int {
            255
        }

        let p = [0_i64, 1];
        let oversized = c_int::MAX as usize + 1;
        let mut pairs = Vec::<[f64; 2]>::new();
        let context = std::ptr::from_mut(&mut pairs).cast();
        let mut out = std::ptr::null_mut();
        // SAFETY: null and oversized shapes are rejected before access.
        // The accepted input has two coefficients. The callback borrows
        // only this vector and pointer slot for the duration of each call.
        unsafe {
            assert_eq!(ec_polynomial_root_count(std::ptr::null(), 1), -1);
            assert_eq!(ec_polynomial_root_count(p.as_ptr(), oversized), -6);
            assert_eq!(
                ec_polynomial_root_count_interval(p.as_ptr(), oversized, 0, 1),
                -6
            );
            let project = ec_polynomial_root_interval_projections;
            assert_eq!(project(p.as_ptr(), oversized, Some(decline), context), -6);
            assert_eq!(project(p.as_ptr(), 2, None, context), -1);
            assert_eq!(
                project(p.as_ptr(), 2, Some(decline), std::ptr::null_mut()),
                -1
            );
            assert_eq!(project(p.as_ptr(), 2, Some(decline), context), 255);
            assert_eq!(reserve_root_pairs(context, usize::MAX, &mut out), -6);
            assert_eq!(reserve_root_pairs(context, 0, &mut out), -1);
            assert_eq!(reserve_root_pairs(std::ptr::null_mut(), 1, &mut out), -1);
            assert_eq!(reserve_root_pairs(context, 1, std::ptr::null_mut()), -1);
        }
        assert!(out.is_null());
        assert!(pairs.is_empty());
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

    /// Preserve exceptions and invalid positive statuses separately from false.
    #[test]
    fn between_status_distinguishes_failure_from_false() {
        assert_eq!(between_result(0), Ok(false));
        assert_eq!(between_result(1), Ok(true));
        for status in [-2, -1, 2] {
            assert_eq!(
                between_result(status),
                Err(OracleError {
                    status,
                    operation: "ec_between2"
                })
            );
        }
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

    /// Empty vectors and matrices have no native element zero. Check the
    /// empty sum, empty product and output shapes supplied by the adapter.
    #[test]
    fn empty_linear_algebra_uses_the_dimension_zero_identities() {
        assert_eq!(vector_dot(&[], &[]), 0.0);
        assert_eq!(vector_norm(&[]), 0.0);
        for op in [LinearBinary::Add, LinearBinary::Subtract] {
            assert!(vector_binary(op, &[], &[]).is_empty());
            assert!(matrix_binary(op, &[], &[]).is_empty());
        }
        assert!(matrix_binary(LinearBinary::Multiply, &[], &[]).is_empty());
        assert!(matrix_transpose(&[]).is_empty());
        assert_eq!(matrix_determinant(&[]), 1.0);
        assert_eq!(matrix_adjugate(&[]), (1.0, Vec::new()));
    }

    /// Exercise shape validation without allocating an oversized fixture.
    #[test]
    fn native_shapes_do_not_truncate() {
        let maximum = c_int::MAX as usize;
        assert_eq!(vector_dimension(maximum), c_int::MAX as u32);
        assert!(std::panic::catch_unwind(|| vector_dimension(maximum + 1)).is_err());
        assert!(std::panic::catch_unwind(|| matrix_dimension(&[1, 2])).is_err());
        for (x, y) in [(0, 1), (1, 0), (usize::MAX / 2 + 1, 2), (maximum + 1, 1)] {
            assert!(std::panic::catch_unwind(|| bivariate_eval(&[], x, y, 0, 0)).is_err());
            assert!(
                std::panic::catch_unwind(|| bivariate_resultant_eval(true, &[], &[], x, y, 0))
                    .is_err()
            );
        }
        assert!(
            std::panic::catch_unwind(|| bivariate_resultant_eval(false, &[1], &[], 1, 1, 0))
                .is_err()
        );
    }

    /// A false expected value for a genuine line hit must fail inside the timed loop.
    #[test]
    fn retained_triangle_rejects_wrong_result() {
        let query = TriangleBenchmark::Line;
        let coordinates = query.coordinates();
        // SAFETY: the adapter copies the live array before returning a unique fixture.
        let native = unsafe { ec_benchmark_triangle_new(query as i32, coordinates.as_ptr(), 0) };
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
            rational_binary(RationalBinary::Add, "1/3", "1/6").unwrap(),
            "1/2"
        );
        assert_eq!(orientation2([0, 0, 1, 0, 0, 1]), 1);
        assert_eq!(
            polynomial_root_count(&[-2, 0, 1]),
            Ok(RealRootCount::Finite(2))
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
