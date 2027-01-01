//! Real observations shared by Criterion and the memory worker.
//!
//! Both implementations must produce a finite projection within
//! 2e−12 × max(1, |target|) of a 256-bit MPFR reference rounded to
//! binary64. CORE calls doubleValue. Hyper uses Real::to_f64_lossy,
//! which may use host functions and caches. This measures a checked
//! approximation on fixed inputs. It establishes no exact equality.
//! Sine sign and integer rounding instead check exact discrete answers.
//! One-shot CORE rounding includes decimal delivery and parsing.

use crate::{
    NativeBenchmarkFixture,
    real::{self, Binary, Constant, Rounding, Unary},
};
use hyperreal::{Real, RealSign};

unsafe extern "C" {
    /// Retain the fixed operand expressions for a selector. Null denotes
    /// an invalid selector, target or failed construction.
    fn ec_benchmark_real_new(op: i32, expected: f64) -> *mut NativeBenchmarkFixture;
}

/// Argument of elementary functions and of the sine sign observation.
const INPUT: &str = "1/3";
/// Base for powers and rounding, also the left arithmetic operand.
const LEFT: &str = "7/3";
/// Positive right operand, including for division.
const RIGHT: &str = "5/11";

/// Fixed calls supported by the retained native constructor.
#[derive(Clone, Copy)]
enum Query {
    /// Apply an elementary operation to one third.
    Unary(
        /// The only general root fixture uses degree five.
        Unary,
    ),
    /// Combine the two unequal positive fractions in order.
    Binary(
        /// Arithmetic operation to evaluate.
        Binary,
    ),
    /// Raise seven thirds to the seventh power.
    SeventhPower,
    /// Project a constant with no rational input.
    Constant(
        /// Native constant to construct.
        Constant,
    ),
    /// Check the sign of sin(1/3) in radians before projection.
    SineSign,
    /// Compute an integer bound on seven thirds.
    Round(
        /// Side of the bound.
        Rounding,
    ),
}

/// One catalog entry with a common observation for all three paths.
#[derive(Clone, Copy)]
pub struct RealBenchmark {
    /// Shared timing and memory key.
    id: &'static str,
    /// Operation and operand selection.
    query: Query,
    /// Approximation target or the exactly representable integer 1, 2 or 3.
    expected: f64,
}

/// Keep each catalog key adjacent to its operation and independent target.
const fn case(id: &'static str, query: Query, expected: f64) -> RealBenchmark {
    RealBenchmark {
        id,
        query,
        expected,
    }
}

/// Projection targets from 256-bit round-to-nearest MPFR evaluation,
/// followed by the positive sign of sin(1/3) and integer bounds on seven thirds.
pub const REAL_BENCHMARKS: &[RealBenchmark] = &[
    case(
        "real.negate.checked",
        Query::Unary(Unary::Negate),
        -0.3333333333333333,
    ),
    case(
        "real.absolute.checked",
        Query::Unary(Unary::Absolute),
        0.3333333333333333,
    ),
    case(
        "real.sqrt.checked",
        Query::Unary(Unary::Sqrt),
        0.5773502691896257,
    ),
    case(
        "real.cbrt.checked",
        Query::Unary(Unary::Cbrt),
        0.6933612743506347,
    ),
    case(
        "real.root_n.checked",
        Query::Unary(Unary::Root(5)),
        0.8027415617602307,
    ),
    case(
        "real.exp.checked",
        Query::Unary(Unary::Exp),
        1.3956124250860895,
    ),
    case(
        "real.ln.checked",
        Query::Unary(Unary::Ln),
        -1.0986122886681098,
    ),
    case(
        "real.log2.checked",
        Query::Unary(Unary::Log2),
        -1.584962500721156,
    ),
    case(
        "real.log10.checked",
        Query::Unary(Unary::Log10),
        -0.47712125471966244,
    ),
    case(
        "real.sin.checked",
        Query::Unary(Unary::Sin),
        0.32719469679615226,
    ),
    case(
        "real.cos.checked",
        Query::Unary(Unary::Cos),
        0.9449569463147377,
    ),
    case(
        "real.tan.checked",
        Query::Unary(Unary::Tan),
        0.34625354951057546,
    ),
    case(
        "real.asin.checked",
        Query::Unary(Unary::Asin),
        0.3398369094541219,
    ),
    case(
        "real.acos.checked",
        Query::Unary(Unary::Acos),
        1.2309594173407747,
    ),
    case(
        "real.atan.checked",
        Query::Unary(Unary::Atan),
        0.3217505543966422,
    ),
    case(
        "real.square.checked",
        Query::Unary(Unary::Square),
        0.1111111111111111,
    ),
    case(
        "real.exp2.checked",
        Query::Unary(Unary::Exp2),
        1.2599210498948732,
    ),
    case(
        "real.exp10.checked",
        Query::Unary(Unary::Exp10),
        2.154434690031884,
    ),
    case(
        "real.cot.checked",
        Query::Unary(Unary::Cot),
        2.888057036277277,
    ),
    case(
        "real.add.checked",
        Query::Binary(Binary::Add),
        2.787878787878788,
    ),
    case(
        "real.subtract.checked",
        Query::Binary(Binary::Subtract),
        1.878787878787879,
    ),
    case(
        "real.multiply.checked",
        Query::Binary(Binary::Multiply),
        1.0606060606060606,
    ),
    case(
        "real.divide.checked",
        Query::Binary(Binary::Divide),
        5.133333333333334,
    ),
    case("real.powi.checked", Query::SeventhPower, 376.5628715134888),
    case(
        "real.pi.checked",
        Query::Constant(Constant::Pi),
        std::f64::consts::PI,
    ),
    case(
        "real.e.checked",
        Query::Constant(Constant::E),
        std::f64::consts::E,
    ),
    case("real.sin_sign", Query::SineSign, 1.0),
    case("real.floor.checked", Query::Round(Rounding::Floor), 2.0),
    case("real.ceil.checked", Query::Round(Rounding::Ceil), 3.0),
];

/// Parse only the operands required by the selected fixture.
fn literal(text: &str) -> Real {
    Real::new(text.parse().unwrap())
}

impl RealBenchmark {
    /// Key shared by the timing registration and worker filter.
    pub fn id(&self) -> &'static str {
        self.id
    }

    /// Require the complete current name before preparing either loop.
    pub(super) fn find(id: &str) -> Option<&'static Self> {
        REAL_BENCHMARKS.iter().find(|case| case.id == id)
    }

    /// Pass the fixed selector and reference to the native owner.
    /// A successful allocation belongs to [`crate::PreparedBenchmark`].
    pub(super) fn native(&self) -> *mut NativeBenchmarkFixture {
        let op = match self.query {
            Query::Unary(Unary::Root(n)) if n != 5 => return std::ptr::null_mut(),
            Query::Unary(op) => op.parts().0,
            Query::Binary(op) => 19 + op as i32,
            Query::SeventhPower => 23,
            Query::Constant(value) => 24 + value as i32,
            Query::SineSign => 26,
            Query::Round(direction) => 27 + direction as i32,
        };
        // SAFETY: construction takes only scalar values and returns a new owner or null.
        unsafe { ec_benchmark_real_new(op, self.expected) }
    }

    /// Reject nonfinite values and projections outside the sample tolerance.
    fn check(self, value: f64) {
        assert!(
            self.expected.is_finite()
                && value.is_finite()
                && (value - self.expected).abs() <= 2e-12 * self.expected.abs().max(1.),
            "{} returned {value}, expected {}",
            self.id,
            self.expected
        );
    }

    /// Observe the Rust expression using its lossy primitive view.
    fn project(self, value: Real) {
        self.check(value.to_f64_lossy().unwrap())
    }

    /// Run and verify the one-shot CORE call, including input parsing.
    /// Panic on any refusal, incorrect sign, integer or approximation.
    pub fn oracle(&self) {
        match self.query {
            Query::Unary(op) => self.check(real::unary_projection(op, INPUT).unwrap()),
            Query::Binary(op) => self.check(real::binary_projection(op, LEFT, RIGHT).unwrap()),
            Query::SeventhPower => self.check(real::power_projection(LEFT, 7).unwrap()),
            Query::Constant(value) => self.check(real::constant_projection(value).unwrap()),
            Query::SineSign => {
                assert_eq!(real::sign(Unary::Sin, INPUT).unwrap(), RealSign::Positive);
                assert_eq!(self.expected, 1.);
            }
            Query::Round(direction) => assert_eq!(
                real::round(direction, LEFT)
                    .unwrap()
                    .parse::<i32>()
                    .unwrap() as f64,
                self.expected
            ),
        }
    }

    /// Retain parsed Hyper operands outside the loop. Each call checks
    /// the projection, sign at refinement limit −128 or certified integer.
    /// An unavailable or incorrect answer panics.
    pub fn hyper_runner(&self) -> Box<dyn FnMut()> {
        let case = *self;
        match self.query {
            Query::Unary(op) => {
                let input = literal(INPUT);
                Box::new(move || {
                    case.project(match op {
                        Unary::Negate => -input.clone(),
                        Unary::Absolute => input.clone().abs(),
                        Unary::Sqrt => input.clone().sqrt().unwrap(),
                        Unary::Cbrt => input.clone().cbrt().unwrap(),
                        Unary::Root(root_degree) => input.clone().root_n(root_degree).unwrap(),
                        Unary::Exp => input.clone().exp().unwrap(),
                        Unary::Ln => input.clone().ln().unwrap(),
                        Unary::Log2 => input.clone().log2().unwrap(),
                        Unary::Log10 => input.clone().log10().unwrap(),
                        Unary::Sin => input.clone().sin(),
                        Unary::Cos => input.clone().cos(),
                        Unary::Tan => input.clone().tan().unwrap(),
                        Unary::Asin => input.clone().asin().unwrap(),
                        Unary::Acos => input.clone().acos().unwrap(),
                        Unary::Atan => input.clone().atan().unwrap(),
                        Unary::Square => input.clone().powi_i64(2).unwrap(),
                        Unary::Exp2 => Real::from(2).pow(input.clone()).unwrap(),
                        Unary::Exp10 => Real::from(10).pow(input.clone()).unwrap(),
                        Unary::Cot => (input.clone().cos() / input.clone().sin()).unwrap(),
                    })
                })
            }
            Query::Binary(op) => {
                let a = literal(LEFT);
                let b = literal(RIGHT);
                Box::new(move || {
                    case.project(match op {
                        Binary::Add => a.clone() + b.clone(),
                        Binary::Subtract => a.clone() - b.clone(),
                        Binary::Multiply => a.clone() * b.clone(),
                        Binary::Divide => (a.clone() / b.clone()).unwrap(),
                    })
                })
            }
            Query::SeventhPower => {
                let base = literal(LEFT);
                Box::new(move || case.project(base.clone().powi_i64(7).unwrap()))
            }
            Query::Constant(value) => Box::new(move || {
                case.project(match value {
                    Constant::Pi => Real::pi(),
                    Constant::E => Real::e(),
                })
            }),
            Query::SineSign => {
                let x = literal(INPUT);
                Box::new(move || {
                    assert_eq!(
                        x.clone().sin().refine_sign_until(-128),
                        Some(RealSign::Positive)
                    );
                    assert_eq!(case.expected, 1.);
                })
            }
            Query::Round(direction) => {
                let x = literal(LEFT);
                let target = match case.expected {
                    2. => 2.into(),
                    3. => 3.into(),
                    _ => panic!("invalid integer target"),
                };
                Box::new(move || {
                    let result = match direction {
                        Rounding::Floor => x.floor_certified(),
                        Rounding::Ceil => x.ceil_certified(),
                    }
                    .unwrap();
                    assert_eq!(result, target);
                })
            }
        }
    }
}

#[cfg(test)]
/// Verify both successful reuse and rejection of incorrect references.
mod tests {
    use super::*;
    use crate::PreparedBenchmark;
    use std::{marker::PhantomData, panic::catch_unwind, ptr::NonNull};

    /// An altered target must fail construction or fail each repeated call.
    #[test]
    fn every_real_result_is_observed() {
        for &case in REAL_BENCHMARKS {
            let mut run = case.hyper_runner();
            let mut fixture = PreparedBenchmark::new(case.id()).unwrap();
            for _ in 0..2 {
                case.oracle();
                run();
                fixture.run_iterations(2).unwrap();
            }
            let wrong = RealBenchmark {
                expected: case.expected + 1.,
                ..case
            };
            assert!(catch_unwind(|| wrong.oracle()).is_err());
            assert!(catch_unwind(|| wrong.hyper_runner()()).is_err());
            let native = wrong.native();
            if matches!(case.query, Query::Round(_) | Query::SineSign) {
                assert!(native.is_null());
            } else {
                let mut rejected = PreparedBenchmark {
                    native: NonNull::new(native).unwrap(),
                    _not_send_or_sync: PhantomData,
                };
                for _ in 0..2 {
                    rejected.run_iterations(0).unwrap();
                    assert_eq!(rejected.run_iterations(1).unwrap_err().status, -2);
                }
            }
        }
    }
}
