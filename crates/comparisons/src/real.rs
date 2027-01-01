//! Observations of CORE expressions on small rational fixtures.
//!
//! Supply integers or fractions using [GMP base detection](crate::rational).
//! Rust rejects an interior NUL with −4 before calling C++. The native
//! adapter rejects a zero root degree or an exponent magnitude outside
//! the range of C++ `long` with −2 before parsing the operand. Thus
//! `sign(Unary::Root(0), "1/0")` reports −2. If parsing runs, malformed
//! text and zero denominators give −4. Real domain errors give −2.
//!
//! Caught allocation failures give −5. See the [crate] for decimal
//! delivery errors from [`round`]. Other native exceptions give −4.
//! Run serially. CORE can terminate the process and these operations
//! have no work, time or memory limit.
//!
//! Projections request CORE's binary64 approximation. A nonfinite
//! result gives −7. Finite values may underflow or lose precision and
//! carry no correctness certificate. Use [`sign`] for a sign observation.

use crate::{
    OracleError, finish, signed_result,
    text::{TextReceiver, c_string, text_output},
};
use hyperreal::RealSign;
use std::ffi::{c_char, c_int};

unsafe extern "C" {
    /// Write a finite approximation on success. Only the root selector uses degree.
    fn ec_expr_unary_projection(op: c_int, x: *const c_char, degree: u32, out: *mut f64) -> c_int;
    /// Parse both rationals before constructing an arithmetic expression.
    fn ec_expr_binary_projection(
        op: c_int,
        a: *const c_char,
        b: *const c_char,
        out: *mut f64,
    ) -> c_int;
    /// Check the signed long range before exponentiation.
    fn ec_expr_power_projection(base: *const c_char, exponent: i64, out: *mut f64) -> c_int;
    /// Write an approximation of π or e.
    fn ec_expr_constant_projection(op: c_int, out: *mut f64) -> c_int;
    /// Return a signed observation or a status below −1.
    fn ec_expr_sign_unary(op: c_int, x: *const c_char, degree: u32) -> c_int;
    /// Deliver the complete signed decimal integer through the receiver.
    fn ec_expr_round(op: c_int, x: *const c_char, out: TextReceiver) -> c_int;
}

/// Exact-real unary operations common to `Expr` and `Real`.
#[derive(Clone, Copy, Debug)]
pub enum Unary {
    /// Change the sign of the rational argument.
    Negate,
    /// Take the nonnegative magnitude.
    Absolute,
    /// Take the principal square root of a nonnegative argument.
    Sqrt,
    /// Take the real cube root.
    Cbrt,
    /// Take a real root. An even degree requires a nonnegative input.
    Root(
        /// Positive degree. Zero is rejected even for a zero radicand.
        u32,
    ),
    /// Raise e to the argument.
    Exp,
    /// Take the natural logarithm of a positive argument.
    Ln,
    /// Take the base-two logarithm of a positive argument.
    Log2,
    /// Take the base-ten logarithm of a positive argument.
    Log10,
    /// Evaluate sine in radians.
    Sin,
    /// Evaluate cosine in radians.
    Cos,
    /// Evaluate tangent where cosine is nonzero.
    Tan,
    /// Return the principal arcsine in radians on [−1, 1].
    Asin,
    /// Return the principal arccosine in radians on [−1, 1].
    Acos,
    /// Return the principal arctangent in radians.
    Atan,
    /// Multiply the argument by itself.
    Square,
    /// Raise two to the argument.
    Exp2,
    /// Raise ten to the argument.
    Exp10,
    /// Evaluate cotangent where sine is nonzero.
    Cot,
}

/// Exact-real binary operations common to `Expr` and `Real`.
#[derive(Clone, Copy, Debug)]
#[repr(i32)]
pub enum Binary {
    /// Sum the rational-based expressions.
    Add = 0,
    /// Subtract the right expression from the left.
    Subtract = 1,
    /// Multiply the expressions.
    Multiply = 2,
    /// Divide by a nonzero right expression.
    Divide = 3,
}

impl Unary {
    /// Encode the shared native selector and its only optional argument.
    pub(super) fn parts(self) -> (c_int, u32) {
        match self {
            Self::Negate => (0, 0),
            Self::Absolute => (1, 0),
            Self::Sqrt => (2, 0),
            Self::Cbrt => (3, 0),
            Self::Root(degree) => (4, degree),
            Self::Exp => (5, 0),
            Self::Ln => (6, 0),
            Self::Log2 => (7, 0),
            Self::Log10 => (8, 0),
            Self::Sin => (9, 0),
            Self::Cos => (10, 0),
            Self::Tan => (11, 0),
            Self::Asin => (12, 0),
            Self::Acos => (13, 0),
            Self::Atan => (14, 0),
            Self::Square => (15, 0),
            Self::Exp2 => (16, 0),
            Self::Exp10 => (17, 0),
            Self::Cot => (18, 0),
        }
    }
}

/// Transcendental constants with native expression constructors.
#[derive(Clone, Copy, Debug)]
#[repr(i32)]
pub enum Constant {
    /// Ratio of a circle's circumference to its diameter.
    Pi,
    /// Base of the natural logarithm.
    E,
}

/// Direction of integer rounding, including for negative inputs.
#[derive(Clone, Copy, Debug)]
#[repr(i32)]
pub enum Rounding {
    /// Greatest integer at most the input.
    Floor,
    /// Least integer at least the input.
    Ceil,
}

/// Approximate a unary result in its real domain. Recognize rational
/// zero witnesses before construction. For |x| > 1/2, reduce acos via
/// twice the arcsine of sqrt((1 − |x|)/2), reflected about π/2 for
/// negative x. This avoids nonterminating recursion in the pinned CORE.
pub fn unary_projection(op: Unary, x: &str) -> Result<f64, OracleError> {
    let name = "expr_unary_projection";
    let x = c_string(x, name, -4)?;
    let (selector, degree) = op.parts();
    let mut out = 0.;
    // SAFETY: terminated input and exclusive output live through this call.
    let status = unsafe { ec_expr_unary_projection(selector, x.as_ptr(), degree, &mut out) };
    finish(name, status, out)
}

/// Approximate arithmetic on two rational literals. A zero divisor gives −2.
pub fn binary_projection(op: Binary, left: &str, right: &str) -> Result<f64, OracleError> {
    let name = "expr_binary_projection";
    let a = c_string(left, name, -4)?;
    let b = c_string(right, name, -4)?;
    let mut out = 0.;
    // SAFETY: both terminated inputs and the exclusive output remain live.
    let status =
        unsafe { ec_expr_binary_projection(op as c_int, a.as_ptr(), b.as_ptr(), &mut out) };
    finish(name, status, out)
}

/// Approximate an integer power, including 0⁰ = 1. Negative powers
/// require a nonzero base. The absolute exponent must fit C++ long
/// (−2 otherwise). Keep it small, as CORE builds a linear product.
pub fn power_projection(base: &str, exponent: i64) -> Result<f64, OracleError> {
    let name = "expr_power_projection";
    let x = c_string(base, name, -4)?;
    let mut out = 0.;
    // SAFETY: the terminated input and exclusive output stay live.
    let status = unsafe { ec_expr_power_projection(x.as_ptr(), exponent, &mut out) };
    finish(name, status, out)
}

/// Approximate the selected native constant without parsing an operand.
pub fn constant_projection(value: Constant) -> Result<f64, OracleError> {
    let mut out = 0.;
    // SAFETY: CORE only writes to this live exclusive output during the call.
    let status = unsafe { ec_expr_constant_projection(value as c_int, &mut out) };
    finish("expr_constant_projection", status, out)
}

/// Observe the native sign before projection. Zero requires an exact
/// rational witness (e.g. ln(1) or sin(0)). CORE may assume zero at its
/// escape bound. An unwitnessed zero gives −3. The same domains and
/// arccosine reduction as [`unary_projection`] apply.
pub fn sign(op: Unary, x: &str) -> Result<RealSign, OracleError> {
    let name = "expr_sign_unary";
    let x = c_string(x, name, -4)?;
    let (selector, degree) = op.parts();
    // SAFETY: the terminated input stays live through the synchronous call.
    let status = unsafe { ec_expr_sign_unary(selector, x.as_ptr(), degree) };
    Ok(match signed_result(name, status)? {
        -1 => RealSign::Negative,
        0 => RealSign::Zero,
        _ => RealSign::Positive,
    })
}

/// Return floor or ceiling as decimal integer text. Native evaluation
/// uses a rational expression. See the [crate] for delivery failures.
pub fn round(direction: Rounding, x: &str) -> Result<String, OracleError> {
    let name = "expr_round";
    let x = c_string(x, name, -4)?;
    text_output(name, |out| {
        // SAFETY: input and receiver remain live throughout synchronous delivery.
        unsafe { ec_expr_round(direction as c_int, x.as_ptr(), out) }
    })
}
