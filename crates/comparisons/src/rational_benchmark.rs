//! Common rational witnesses for Criterion and the memory worker.
//!
//! The one-shot oracle includes parsing, normalization and decimal
//! transport for arithmetic and parts. Retained calls compare native
//! results. The positive reciprocal witness succeeds even though raw
//! CORE reciprocals of negative values can have a negative denominator.

use crate::{
    NativeBenchmarkFixture,
    rational::{self, Binary, Unary},
};
use hyperreal::Rational;
use std::{
    cmp::Ordering,
    ffi::{CStr, c_char, c_int},
    ptr,
};

unsafe extern "C" {
    /// Parse the borrowed operands and target during construction.
    /// The right pointer must be null for unary and parts cases.
    /// Invalid requests and caught exceptions return null.
    fn ec_benchmark_rational_new(
        op: c_int,
        left: *const c_char,
        right: *const c_char,
        expected: *const c_char,
    ) -> *mut NativeBenchmarkFixture;
}

/// Reduced positive operand common to all cases.
const LEFT: &CStr = c"123456789/1000003";
/// Negative, nonzero second operand for binary arithmetic and ordering.
const RIGHT: &CStr = c"-987654321/1000033";

/// Operation and required input arity.
#[derive(Clone, Copy)]
enum Query {
    /// Apply a field operation in left-to-right order.
    Binary(
        /// Native binary selector in the range 0–3.
        Binary,
    ),
    /// Transform the positive operand alone.
    Unary(
        /// Native unary selector, shifted by four for the fixture constructor.
        Unary,
    ),
    /// Require exact trichotomy, including a decided Hyper comparison.
    Compare,
    /// Materialize both reduced integer parts and check the numerator sign.
    Parts,
}

/// One fixed rational operation with its independently computed answer.
#[derive(Clone, Copy)]
pub struct RationalBenchmark {
    /// Key shared by latency and memory runs.
    id: &'static str,
    /// Determines which of the fixed arguments must be prepared.
    query: Query,
    /// Canonical fraction, or the signed order code for comparison.
    expected: &'static CStr,
}

/// Exact expectations from integer cross products and reduction.
/// The absolute-value case takes the positive branch, and the parts
/// case requires a signed numerator and positive denominator.
pub const RATIONAL_BENCHMARKS: &[RationalBenchmark] = &[
    RationalBenchmark {
        id: "rational.add.checked",
        query: Query::Binary(Binary::Add),
        expected: c"-864196420888926/1000036000099",
    },
    RationalBenchmark {
        id: "rational.subtract.checked",
        query: Query::Binary(Binary::Subtract),
        expected: c"1111118147037000/1000036000099",
    },
    RationalBenchmark {
        id: "rational.multiply.checked",
        query: Query::Binary(Binary::Multiply),
        expected: c"-121932631112635269/1000036000099",
    },
    RationalBenchmark {
        id: "rational.divide.checked",
        query: Query::Binary(Binary::Divide),
        expected: c"-13717873674893/109739698218107",
    },
    RationalBenchmark {
        id: "rational.negate.checked",
        query: Query::Unary(Unary::Negate),
        expected: c"-123456789/1000003",
    },
    RationalBenchmark {
        id: "rational.absolute.checked",
        query: Query::Unary(Unary::Absolute),
        expected: c"123456789/1000003",
    },
    RationalBenchmark {
        id: "rational.reciprocal.checked",
        query: Query::Unary(Unary::Reciprocal),
        expected: c"1000003/123456789",
    },
    RationalBenchmark {
        id: "rational.compare.checked",
        query: Query::Compare,
        expected: c"1",
    },
    RationalBenchmark {
        id: "rational.parts.checked",
        query: Query::Parts,
        expected: c"123456789/1000003",
    },
];

impl RationalBenchmark {
    /// Measurement key distinct from the archived unchecked case.
    pub fn id(&self) -> &'static str {
        self.id
    }

    /// Resolve only a checked ID shared by the two catalogs.
    pub(super) fn find(id: &str) -> Option<&'static Self> {
        RATIONAL_BENCHMARKS.iter().find(|case| case.id == id)
    }

    /// Transfer ownership of a successful construction to [`crate::PreparedBenchmark`].
    pub(super) fn native(&self) -> *mut NativeBenchmarkFixture {
        let (op, right) = match self.query {
            Query::Binary(op) => (op as i32, RIGHT.as_ptr()),
            Query::Unary(op) => (4 + op as i32, ptr::null()),
            Query::Compare => (7, RIGHT.as_ptr()),
            Query::Parts => (8, ptr::null()),
        };
        // SAFETY: every non-null pointer borrows a terminated static literal.
        unsafe { ec_benchmark_rational_new(op, LEFT.as_ptr(), right, self.expected.as_ptr()) }
    }

    /// Decode a fixed comparison target. Any other text is a fixture error.
    fn order(&self) -> Ordering {
        match self.expected.to_bytes() {
            b"-1" => Ordering::Less,
            b"0" => Ordering::Equal,
            b"1" => Ordering::Greater,
            _ => panic!("invalid comparison target"),
        }
    }

    /// Check one fresh query. Failure, noncanonical text and any
    /// disagreement in sign, magnitude, denominator or order panic.
    pub fn oracle(&self) {
        let left = LEFT.to_str().unwrap();
        let right = RIGHT.to_str().unwrap();
        let expected = self.expected.to_str().unwrap();
        match self.query {
            Query::Binary(op) => assert_eq!(rational::binary(op, left, right).unwrap(), expected),
            Query::Unary(op) => assert_eq!(rational::unary(op, left).unwrap(), expected),
            Query::Compare => assert_eq!(rational::compare(left, right).unwrap(), self.order()),
            Query::Parts => {
                let (n, d) = rational::parts(left).unwrap();
                assert_eq!(
                    (n.as_str(), d.as_str()),
                    expected.split_once('/').unwrap_or((expected, "1"))
                );
            }
        }
    }

    /// Parse only the required fractions at setup. Every invocation
    /// checks an exact result and panics on error or mismatch. The
    /// reciprocal may reuse Hyper's retained inverse after the first call.
    pub fn hyper_runner(&self) -> Box<dyn FnMut()> {
        let parse = |s: &CStr| s.to_str().unwrap().parse::<Rational>().unwrap();
        let a = parse(LEFT);
        match self.query {
            Query::Binary(op) => {
                let target = parse(self.expected);
                let b = parse(RIGHT);
                Box::new(move || {
                    let result = match op {
                        Binary::Add => &a + &b,
                        Binary::Subtract => &a - &b,
                        Binary::Multiply => &a * &b,
                        Binary::Divide => a.checked_div(&b).unwrap(),
                    };
                    assert_eq!(result, target);
                })
            }
            Query::Unary(op) => {
                let target = parse(self.expected);
                Box::new(move || {
                    let result = match op {
                        Unary::Negate => -&a,
                        Unary::Absolute if a.is_negative() => -&a,
                        Unary::Absolute => a.clone(),
                        Unary::Reciprocal => a.clone().inverse().unwrap(),
                    };
                    assert_eq!(result, target);
                })
            }
            Query::Parts => {
                let target = parse(self.expected);
                Box::new(move || {
                    let n = a.numerator().clone();
                    let d = a.denominator().clone();
                    assert_eq!(a.is_negative(), target.is_negative());
                    assert_eq!(&n, target.numerator());
                    assert_eq!(&d, target.denominator());
                })
            }
            Query::Compare => {
                let b = parse(RIGHT);
                let order = self.order();
                Box::new(move || assert_eq!(a.partial_cmp(&b), Some(order)))
            }
        }
    }
}

#[cfg(test)]
/// Check both valid and corrupted targets in all three execution paths.
mod tests {
    use super::*;
    use crate::{OracleError, PreparedBenchmark};
    use std::{marker::PhantomData, panic::catch_unwind, ptr::NonNull};

    /// Repeat a rejected observation on the same retained operands.
    fn rejects_native(native: *mut NativeBenchmarkFixture) {
        let mut fixture = PreparedBenchmark {
            native: NonNull::new(native).unwrap(),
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

    /// A valid negative reciprocal needs canonicalization before its
    /// sign can be trusted. The raw retained check must reject it.
    #[test]
    fn negative_reciprocal_needs_normalization() {
        let inverse = rational::unary(Unary::Reciprocal, "-2/3").unwrap();
        assert_eq!(inverse, "-3/2");
        // SAFETY: the unary selector takes a null right operand and live literals.
        let raw = unsafe {
            ec_benchmark_rational_new(6, c"-2/3".as_ptr(), ptr::null(), c"-3/2".as_ptr())
        };
        rejects_native(raw);
    }

    /// A changed result must fail every path. Change just the sign
    /// and just the denominator in separate parts checks.
    #[test]
    fn all_results_are_observed() {
        for &case in RATIONAL_BENCHMARKS {
            case.oracle();
            let mut run = case.hyper_runner();
            run();
            run();
            PreparedBenchmark::new(case.id())
                .unwrap()
                .run_iterations(2)
                .unwrap();
            let wrong: &[&CStr] = match case.query {
                Query::Parts => &[
                    c"-123456789/1000003",
                    c"123456788/1000003",
                    c"123456789/1000033",
                ],
                _ => &[c"0"],
            };
            for &expected in wrong {
                let bad = RationalBenchmark { expected, ..case };
                assert!(catch_unwind(|| bad.oracle()).is_err());
                assert!(catch_unwind(|| bad.hyper_runner()()).is_err());
                rejects_native(bad.native());
            }
        }
    }

    /// Reject bad arities, undefined operations and invalid fraction
    /// or order targets before a retained run can start.
    #[test]
    fn construction_requires_valid_operands_and_targets() {
        let null = ptr::null();
        let one = c"1".as_ptr();
        let zero = c"0/5".as_ptr();
        let bad = c"1/0".as_ptr();
        for (op, a, b, target) in [
            (-1, one, one, one),
            (9, one, null, one),
            (0, one, null, one),
            (8, one, one, one),
            (1, null, one, one),
            (1, one, bad, one),
            (3, one, zero, one),
            (6, zero, null, one),
            (4, bad, null, one),
            (2, one, one, null),
            (8, one, null, bad),
            (7, one, one, c"1/2".as_ptr()),
        ] {
            // SAFETY: all non-null inputs are live terminated literals.
            assert!(unsafe { ec_benchmark_rational_new(op, a, b, target) }.is_null());
        }
    }
}
