//! Completed vector and square matrix observations shared by the
//! latency and allocation loops. One-shot CORE converts input and
//! transfers the projected output each time. Retained CORE and Hyper
//! lift the same inputs at setup and check entries in place.
//!
//! All expected entries are small integers represented exactly in
//! binary64. Matching them checks these fixtures only. In particular,
//! CORE's determinant can fail on other inputs requiring a pivot.

use crate::{
    NativeBenchmarkFixture, ec_benchmark_linear_new,
    linear::{self, MatrixBinary, VectorBinary},
    matrix_benchmark as matrices, vector_benchmark as vectors,
};
use hyperlattice::{Real, Vector2, Vector3, Vector4};

/// Selector shared with the retained fixture constructor. The input
/// length distinguishes vector and matrix sums and differences.
#[derive(Clone, Copy)]
#[repr(i32)]
enum Action {
    /// Add entries at the same index.
    Add = 0,
    /// Take left minus right in storage order.
    Subtract = 1,
    /// Take the right-handed cross product of two triples.
    Cross = 2,
    /// Multiply square matrices in the supplied order.
    Multiply = 3,
    /// Exchange row and column indices on the left input.
    Transpose = 4,
    /// Observe the signed determinant of the left input.
    Determinant = 5,
}

/// One of the fixed workloads in [`LINEAR_PROJECTIONS`]. Only the
/// table defines cases. Each path must check the entire output.
pub struct LinearProjection {
    /// Name used by the timing and memory catalogs.
    id: &'static str,
    /// Operation to apply after lifting signed components.
    action: Action,
    /// Vector of length 2–4 or row-major square of order 3 or 4.
    left: &'static [i64],
    /// Same length as the left input, empty for unary operations.
    right: &'static [i64],
    /// One entry per result component in storage order.
    expected: &'static [i32],
}

/// Specialize addition and subtraction for the selected vector width.
macro_rules! vector {
    ($case:expr, $ty:ident) => {{
        let a = $ty::new(vectors::lift($case.left));
        let b = $ty::new(vectors::lift($case.right));
        Box::new(move || {
            let result = match $case.action {
                Add => &a + &b,
                Subtract => &a - &b,
                _ => unreachable!(),
            };
            $case.project(&result.0);
        })
    }};
}

/// Capture only the left square for unary calls. Flatten each result
/// by reference to avoid cloning any exact component for projection.
macro_rules! matrix {
    ($case:expr, $new:ident) => {{
        let a = matrices::$new($case.left.try_into().unwrap());
        match $case.action {
            Determinant => Box::new(move || $case.project(&[a.determinant()])),
            Transpose => Box::new(move || $case.project(a.transpose().0.as_flattened())),
            _ => {
                let b = matrices::$new($case.right.try_into().unwrap());
                Box::new(move || {
                    let result = match $case.action {
                        Add => &a + &b,
                        Subtract => &a - &b,
                        Multiply => &a * &b,
                        _ => unreachable!(),
                    };
                    $case.project(result.0.as_flattened());
                })
            }
        }
    }};
}

impl LinearProjection {
    /// Current measurement ID, distinct from the old object-only loops.
    pub fn id(&self) -> &'static str {
        self.id
    }

    /// Resolve only the checked IDs when constructing a retained fixture.
    pub(super) fn find(id: &str) -> Option<&'static Self> {
        LINEAR_PROJECTIONS.iter().find(|case| case.id == id)
    }

    /// Copy the inputs and expected projections into a native fixture.
    /// The native constructor checks shape and arity and returns null
    /// on failure.
    pub(super) fn native(&self) -> *mut NativeBenchmarkFixture {
        self.with_targets(self.expected)
    }

    /// Lend targets only through construction, including incorrect
    /// answers for the failure and retry tests.
    fn with_targets(&self, expected: &[i32]) -> *mut NativeBenchmarkFixture {
        let right = if self.right.is_empty() {
            std::ptr::null()
        } else {
            assert_eq!(self.left.len(), self.right.len());
            self.right.as_ptr()
        };
        // SAFETY: each nonnull range covers the supplied count until
        // the constructor finishes copying. No borrowed data escape.
        unsafe {
            ec_benchmark_linear_new(
                self.action as i32,
                self.left.len(),
                self.left.as_ptr(),
                right,
                expected.len(),
                expected.as_ptr(),
            )
        }
    }

    /// Require equal lengths and exact agreement at every index.
    fn check(&self, values: impl ExactSizeIterator<Item = f64>) {
        assert_eq!(values.len(), self.expected.len(), "{}", self.id);
        for (index, (value, &target)) in values.zip(self.expected).enumerate() {
            assert_eq!(value, f64::from(target), "{} entry {index}", self.id);
        }
    }

    /// Convert inputs, call the one-shot oracle and inspect the whole
    /// projection. A native error or wrong entry panics in the loop.
    pub fn oracle(&self) {
        use Action::*;
        let (a, b) = (self.left, self.right);
        let values = match self.action {
            Cross => {
                let result =
                    linear::vector_cross3_projection(a.try_into().unwrap(), b.try_into().unwrap())
                        .unwrap();
                return self.check(result.into_iter());
            }
            Determinant => {
                return self.check(std::iter::once(
                    linear::bareiss_determinant_projection(a).unwrap(),
                ));
            }
            Transpose => linear::matrix_transpose_projection(a),
            Add if a.len() <= 4 => linear::vector_binary_projection(VectorBinary::Add, a, b),
            Subtract if a.len() <= 4 => {
                linear::vector_binary_projection(VectorBinary::Subtract, a, b)
            }
            Add => linear::matrix_binary_projection(MatrixBinary::Add, a, b),
            Subtract => linear::matrix_binary_projection(MatrixBinary::Subtract, a, b),
            Multiply => linear::matrix_binary_projection(MatrixBinary::Multiply, a, b),
        };
        self.check(values.unwrap().into_iter());
    }

    /// Consume a borrowed vector or flattened square in row order.
    fn project(&self, entries: &[Real]) {
        self.check(
            entries
                .iter()
                .map(|v| v.to_f64_lossy().expect("finite linear projection")),
        );
    }

    /// Retain only the selected dimension and operands. Every invocation
    /// performs the arithmetic and checks all projected entries. A missing
    /// projection or wrong answer panics, including in release builds.
    pub fn hyper_runner(&self) -> Box<dyn FnMut() + '_> {
        use Action::*;
        match self.left.len() {
            2 => vector!(self, Vector2),
            3 if matches!(self.action, Cross) => {
                let a = Vector3::new(vectors::lift(self.left));
                let b = Vector3::new(vectors::lift(self.right));
                Box::new(move || self.project(&a.cross(&b).0))
            }
            3 => vector!(self, Vector3),
            4 => vector!(self, Vector4),
            9 => matrix!(self, matrix3),
            16 => matrix!(self, matrix4),
            _ => unreachable!(),
        }
    }
}

/// Pair the existing integer fixtures with their row-major answers.
/// Determinants have a single target. No tolerance applies.
pub const LINEAR_PROJECTIONS: &[LinearProjection] = &[
    LinearProjection {
        id: "vector2.add_projection",
        action: Action::Add,
        left: &vectors::LEFT2,
        right: &vectors::RIGHT2,
        expected: &[10, 7],
    },
    LinearProjection {
        id: "vector2.subtract_projection",
        action: Action::Subtract,
        left: &vectors::LEFT2,
        right: &vectors::RIGHT2,
        expected: &[-4, -15],
    },
    LinearProjection {
        id: "vector3.add_projection",
        action: Action::Add,
        left: &vectors::LEFT3,
        right: &vectors::RIGHT3,
        expected: &[10, 7, -8],
    },
    LinearProjection {
        id: "vector3.subtract_projection",
        action: Action::Subtract,
        left: &vectors::LEFT3,
        right: &vectors::RIGHT3,
        expected: &[-4, -15, 18],
    },
    LinearProjection {
        id: "vector3.cross_projection",
        action: Action::Cross,
        left: &vectors::LEFT3,
        right: &vectors::RIGHT3,
        expected: &[-3, 74, 61],
    },
    LinearProjection {
        id: "vector4.add_projection",
        action: Action::Add,
        left: &vectors::LEFT4,
        right: &vectors::RIGHT4,
        expected: &[10, 7, -8, 11],
    },
    LinearProjection {
        id: "vector4.subtract_projection",
        action: Action::Subtract,
        left: &vectors::LEFT4,
        right: &vectors::RIGHT4,
        expected: &[-4, -15, 18, -23],
    },
    LinearProjection {
        id: "matrix3.add_projection",
        action: Action::Add,
        left: &matrices::LEFT3,
        right: &matrices::RIGHT3,
        expected: &[3, 1, 3, 1, 4, 6, 3, 5, 7],
    },
    LinearProjection {
        id: "matrix3.subtract_projection",
        action: Action::Subtract,
        left: &matrices::LEFT3,
        right: &matrices::RIGHT3,
        expected: &[1, -3, 3, 7, -4, 4, -7, 9, -5],
    },
    LinearProjection {
        id: "matrix3.multiply_projection",
        action: Action::Multiply,
        left: &matrices::LEFT3,
        right: &matrices::RIGHT3,
        expected: &[20, -6, 17, 29, -2, 30, -18, 22, 13],
    },
    LinearProjection {
        id: "matrix3.transpose_projection",
        action: Action::Transpose,
        left: &matrices::LEFT3,
        right: &[],
        expected: &[2, 4, -2, -1, 0, 7, 3, 5, 1],
    },
    LinearProjection {
        id: "matrix3.determinant_projection",
        action: Action::Determinant,
        left: &matrices::LEFT3,
        right: &[],
        expected: &[28],
    },
    LinearProjection {
        id: "matrix4.add_projection",
        action: Action::Add,
        left: &matrices::LEFT4,
        right: &matrices::RIGHT4,
        expected: &[3, 1, 2, 2, 2, 5, 2, 4, 3, 5, 4, 1, 2, 0, 4, 7],
    },
    LinearProjection {
        id: "matrix4.subtract_projection",
        action: Action::Subtract,
        left: &matrices::LEFT4,
        right: &matrices::RIGHT4,
        expected: &[1, 1, -2, 4, -4, 3, 2, -4, 7, -5, 2, 1, 2, -4, -2, 5],
    },
    LinearProjection {
        id: "matrix4.multiply_projection",
        action: Action::Multiply,
        left: &matrices::LEFT4,
        right: &matrices::RIGHT4,
        expected: &[5, 7, 13, 5, 7, 14, 0, 17, -1, 17, 16, -4, -6, 15, 23, -4],
    },
    LinearProjection {
        id: "matrix4.transpose_projection",
        action: Action::Transpose,
        left: &matrices::LEFT4,
        right: &[],
        expected: &[2, -1, 5, 2, 1, 4, 0, -2, 0, 2, 3, 1, 3, 0, 1, 6],
    },
    LinearProjection {
        id: "matrix4.determinant_projection",
        action: Action::Determinant,
        left: &matrices::LEFT4,
        right: &[],
        expected: &[267],
    },
];

#[cfg(test)]
mod tests {
    //! Exercise every projected entry and the native validation boundary.
    use super::*;
    use crate::{OracleError, PreparedBenchmark};
    use std::{marker::PhantomData, ptr::NonNull};

    /// Check complete fixtures, then perturb one target at a time.
    /// Retained native checks must fail again after the first mismatch
    /// even after the caller drops its copy of the expected answers.
    #[test]
    fn every_component_is_observed() {
        for case in LINEAR_PROJECTIONS {
            case.oracle();
            let mut run = case.hyper_runner();
            run();
            run();
            PreparedBenchmark::new(case.id())
                .unwrap()
                .run_iterations(2)
                .unwrap();
            let bad = LinearProjection {
                expected: &[i32::MAX; 16][..case.expected.len()],
                ..*case
            };
            assert!(std::panic::catch_unwind(|| bad.oracle()).is_err());
            assert!(std::panic::catch_unwind(|| bad.hyper_runner()()).is_err());
            for index in 0..case.expected.len() {
                let mut wrong = case.expected.to_vec();
                wrong[index] += 1;
                assert!(
                    std::panic::catch_unwind(|| case.check(wrong.iter().copied().map(f64::from)))
                        .is_err()
                );
                let mut fixture = PreparedBenchmark {
                    native: NonNull::new(case.with_targets(&wrong)).unwrap(),
                    _not_send_or_sync: PhantomData,
                };
                wrong[index] -= 1;
                drop(wrong);
                for _ in 0..2 {
                    fixture.run_iterations(0).unwrap();
                    assert_eq!(
                        fixture.run_iterations(1),
                        Err(OracleError {
                            status: -2,
                            operation: "ec_benchmark_fixture_run",
                        }),
                        "{} entry {index}",
                        case.id
                    );
                }
            }
        }
    }

    /// Reject wrong dimensions, selectors, arities and target lengths
    /// before reading or constructing exact inputs.
    #[test]
    fn retained_workload_requires_an_exact_shape() {
        let a = [1; 17];
        let p = a.as_ptr();
        let null = std::ptr::null();
        let targets = [0; 17];
        let t = targets.as_ptr();
        for (op, n, left, right, len, out) in [
            (-1, 3, p, p, 3, t),
            (6, 9, p, null, 9, t),
            (0, 3, null, p, 3, t),
            (1, 3, p, null, 3, t),
            (0, 3, p, p, 3, std::ptr::null()),
            (0, 0, p, p, 0, t),
            (0, 1, p, p, 1, t),
            (1, 5, p, p, 5, t),
            (0, 17, p, p, 17, t),
            (2, 2, p, p, 2, t),
            (2, 4, p, p, 4, t),
            (2, 9, p, p, 9, t),
            (3, 3, p, p, 3, t),
            (3, 9, p, p, 8, t),
            (3, 9, p, p, 10, t),
            (4, 3, p, null, 3, t),
            (4, 9, p, p, 9, t),
            (5, 16, p, null, 16, t),
        ] {
            // SAFETY: each nonnull range covers the stated length and
            // the native constructor checks required pointers.
            let raw = unsafe { ec_benchmark_linear_new(op, n, left, right, len, out) };
            assert!(raw.is_null(), "op {op}, input {n}, output {len}");
        }
    }
}
