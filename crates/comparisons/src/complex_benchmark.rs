//! Checked Cartesian arithmetic for timing and memory measurements.
//!
//! The one-shot adapter includes text conversion. The retained CORE loop
//! compares rational values directly. Hyper builds the inputs once and
//! requires exact rational normal forms for every observed component.
//! These small witnesses exercise neither polar conversion nor general
//! algebraic inputs.

use crate::{
    NativeBenchmarkFixture,
    complex::{self, Binary},
};
use hyperlattice::{Complex, Rational, Real};
use std::ffi::{CStr, c_char, c_int};

unsafe extern "C" {
    /// Copy six terminated fractions (two operands and a target pair)
    /// for selectors 0–3 or three (one operand and a target) for 4.
    /// Invalid input or a caught construction exception returns null.
    fn ec_benchmark_complex_new(
        operation: c_int,
        count: usize,
        parts: *const *const c_char,
    ) -> *mut NativeBenchmarkFixture;
}

/// First operand, also the input to the squared norm.
const LEFT: (&CStr, &CStr) = (c"7/13", c"-11/17");
/// Nonzero second operand for every binary operation.
const RIGHT: (&CStr, &CStr) = (c"19/23", c"29/31");

/// Reduced base-ten targets computed independently by fraction arithmetic.
#[derive(Clone, Copy)]
enum Target {
    /// Operator followed by the expected real and imaginary components.
    Pair(
        /// Apply this operation with the fixed left and right operands in order.
        Binary,
        /// Canonical text for the real component.
        &'static CStr,
        /// Canonical text for the coefficient of the imaginary unit.
        &'static CStr,
    ),
    /// Sum of the two squared components of the first operand.
    Norm(
        /// Canonical rational text before taking any square root.
        &'static CStr,
    ),
}

/// A fixed witness shared by the one-shot and retained calls.
#[derive(Clone, Copy)]
pub struct ComplexBenchmark {
    /// Checked operation name in both catalogs.
    id: &'static str,
    /// Exact result required on every iteration.
    target: Target,
}

/// Four binary operations and one sum of squares. Division uses the
/// numerator times the conjugate divided by the denominator's squared norm.
pub const COMPLEX_BENCHMARKS: &[ComplexBenchmark] = &[
    ComplexBenchmark {
        id: "complex.add.checked",
        target: Target::Pair(Binary::Add, c"408/299", c"152/527"),
    },
    ComplexBenchmark {
        id: "complex.subtract.checked",
        target: Target::Pair(Binary::Subtract, c"-86/299", c"-834/527"),
    },
    ComplexBenchmark {
        id: "complex.multiply.checked",
        target: Target::Pair(Binary::Multiply, c"165472/157573", c"-4854/157573"),
    },
    ComplexBenchmark {
        id: "complex.divide.checked",
        target: Target::Pair(Binary::Divide, c"-1803177/17499001", c"-11664680/17499001"),
    },
    ComplexBenchmark {
        id: "complex.norm_squared.checked",
        target: Target::Norm(c"34610/48841"),
    },
];

impl ComplexBenchmark {
    /// Return the measurement key, distinct from the archived unchecked run.
    pub fn id(&self) -> &'static str {
        self.id
    }

    /// Look up only checked cases so a stale request cannot change workloads.
    pub(super) fn find(id: &str) -> Option<&'static Self> {
        COMPLEX_BENCHMARKS.iter().find(|case| case.id == id)
    }

    /// Transfer parsed values into the native fixture. The caller owns
    /// each non-null result through [`crate::PreparedBenchmark`].
    pub(super) fn native(&self) -> *mut NativeBenchmarkFixture {
        let build = |op, parts: &[*const c_char]| {
            // SAFETY: each pointer addresses a static C literal. CORE
            // reads the pointer array only during this call.
            unsafe { ec_benchmark_complex_new(op, parts.len(), parts.as_ptr()) }
        };
        match self.target {
            Target::Pair(op, re, im) => build(
                op as i32,
                &[LEFT.0, LEFT.1, RIGHT.0, RIGHT.1, re, im].map(CStr::as_ptr),
            ),
            Target::Norm(value) => build(4, &[LEFT.0, LEFT.1, value].map(CStr::as_ptr)),
        }
    }

    /// Run one text query. Panic on failure or noncanonical output,
    /// including any disagreement in just the imaginary component.
    pub fn oracle(&self) {
        let left = (LEFT.0.to_str().unwrap(), LEFT.1.to_str().unwrap());
        match self.target {
            Target::Pair(op, re, im) => {
                let right = (RIGHT.0.to_str().unwrap(), RIGHT.1.to_str().unwrap());
                let (x, y) = complex::binary(op, left, right).unwrap();
                assert_eq!(x.as_bytes(), re.to_bytes());
                assert_eq!(y.as_bytes(), im.to_bytes());
            }
            Target::Norm(value) => assert_eq!(
                complex::norm_squared(left).unwrap().as_bytes(),
                value.to_bytes()
            ),
        }
    }

    /// Parse only the operands and targets this case needs. Each call
    /// panics if division fails or an exact rational result is missing
    /// or unequal. Parsing and retention are outside the timed loop.
    pub fn hyper_runner(&self) -> Box<dyn FnMut()> {
        let fraction = |s: &CStr| s.to_str().unwrap().parse::<Rational>().unwrap();
        let number = |(x, y)| Complex::new(Real::new(fraction(x)), Real::new(fraction(y)));
        let left = number(LEFT);
        match self.target {
            Target::Pair(op, re, im) => {
                let right = number(RIGHT);
                let (x, y) = (fraction(re), fraction(im));
                Box::new(move || {
                    let result = match op {
                        Binary::Add => &left + &right,
                        Binary::Subtract => &left - &right,
                        Binary::Multiply => &left * &right,
                        Binary::Divide => (&left / &right).unwrap(),
                    };
                    assert_eq!(result.re.exact_rational_normal_form().as_ref(), Some(&x));
                    assert_eq!(result.im.exact_rational_normal_form().as_ref(), Some(&y));
                })
            }
            Target::Norm(value) => {
                let expected = fraction(value);
                Box::new(move || {
                    assert_eq!(
                        left.norm_squared().exact_rational_normal_form().as_ref(),
                        Some(&expected)
                    )
                })
            }
        }
    }
}

#[cfg(test)]
/// Verify exact answers, malformed construction and repeated failure.
mod tests {
    use super::*;
    use crate::{OracleError, PreparedBenchmark};
    use std::{marker::PhantomData, panic::catch_unwind, ptr::NonNull};

    /// A single wrong fraction must fail all three paths, including
    /// repeated use of a retained fixture after its first error.
    fn rejects(case: ComplexBenchmark) {
        assert!(catch_unwind(|| case.oracle()).is_err());
        assert!(catch_unwind(|| case.hyper_runner()()).is_err());
        let mut fixture = PreparedBenchmark {
            native: NonNull::new(case.native()).unwrap(),
            _not_send_or_sync: PhantomData,
        };
        for _ in 0..2 {
            fixture.run_iterations(0).unwrap();
            assert_eq!(
                fixture.run_iterations(1),
                Err(OracleError {
                    operation: "ec_benchmark_fixture_run",
                    status: -2
                })
            );
        }
    }

    /// Confirm the reference fractions before changing one output at a time.
    #[test]
    fn every_fraction_is_checked() {
        for &case in COMPLEX_BENCHMARKS {
            case.oracle();
            let mut run = case.hyper_runner();
            run();
            run();
            PreparedBenchmark::new(case.id())
                .unwrap()
                .run_iterations(2)
                .unwrap();
            match case.target {
                Target::Pair(op, re, im) => {
                    rejects(ComplexBenchmark {
                        target: Target::Pair(op, c"0", im),
                        ..case
                    });
                    rejects(ComplexBenchmark {
                        target: Target::Pair(op, re, c"0"),
                        ..case
                    });
                }
                Target::Norm(_) => rejects(ComplexBenchmark {
                    target: Target::Norm(c"0"),
                    ..case
                }),
            }
        }
    }

    /// Reject inconsistent arity, malformed operands and targets, and
    /// complex division by zero before publishing any retained fixture.
    #[test]
    fn invalid_constructions_are_rejected() {
        let mut parts = [c"0".as_ptr(); 6];
        let null = std::ptr::null();
        // SAFETY: all arrays cover the stated lengths and non-null pointers
        // refer to terminated literals. The constructor checks nulls.
        unsafe {
            assert!(ec_benchmark_complex_new(0, 6, null).is_null());
            for (op, len) in [(-1, 6), (5, 3), (0, 5), (4, 6), (3, 6)] {
                assert!(ec_benchmark_complex_new(op, len, parts.as_ptr()).is_null());
            }
            for i in 0..6 {
                for bad in [std::ptr::null(), c"1/0".as_ptr(), c"bad".as_ptr()] {
                    parts[i] = bad;
                    assert!(ec_benchmark_complex_new(0, 6, parts.as_ptr()).is_null());
                    if i < 3 {
                        assert!(ec_benchmark_complex_new(4, 3, parts.as_ptr()).is_null());
                    }
                }
                parts[i] = c"0".as_ptr();
            }
        }
    }
}
