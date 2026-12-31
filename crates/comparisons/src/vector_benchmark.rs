//! Fixed scalar observations shared by the vector timing and memory paths.
//!
//! Every iteration projects the completed dot product or norm to binary64.
//! The three dot products and the planar norm are exactly representable.
//! For the other two norms, allow one adjacent binary64 value on either
//! side of the rounded root. This fixture check supplies no general error
//! bound or proof of equality between the underlying exact reals.

use crate::{NativeBenchmarkFixture, ec_benchmark_vector_projection_new, linear};
use hyperlattice::{Real, Vector2, Vector3, Vector4};

/// Left coordinates for the planar arithmetic and 3–4–5 norm.
pub const LEFT2: [i64; 2] = [3, -4];
/// Other planar operand, giving a dot product of −23.
pub const RIGHT2: [i64; 2] = [7, 11];
/// Left spatial coordinates with squared length 50.
pub const LEFT3: [i64; 3] = [3, -4, 5];
/// Other spatial operand, giving a dot product of −88.
pub const RIGHT3: [i64; 3] = [7, 11, -13];
/// Left four-dimensional coordinates with squared length 86.
pub const LEFT4: [i64; 4] = [3, -4, 5, -6];
/// Other four-dimensional operand, giving a dot product of −190.
pub const RIGHT4: [i64; 4] = [7, 11, -13, 17];

/// An integer fixture and its closed acceptance interval. Only the
/// cases in [`VECTOR_PROJECTIONS`] are constructible outside this module.
#[derive(Clone, Copy)]
pub struct VectorProjection {
    /// Unique name shared by both measurement catalogs.
    id: &'static str,
    /// The input to the norm or first operand of the dot product.
    left: &'static [i64],
    /// Dot products have a second operand of the same length.
    right: Option<&'static [i64]>,
    /// Least acceptable finite observation.
    low: f64,
    /// Greatest acceptable finite observation.
    high: f64,
}

impl VectorProjection {
    /// Both operands have N components. The small integer target is exact.
    const fn dot<const N: usize>(
        id: &'static str,
        left: &'static [i64; N],
        right: &'static [i64; N],
        expected: i32,
    ) -> Self {
        Self {
            id,
            left,
            right: Some(right),
            low: expected as f64,
            high: expected as f64,
        }
    }

    /// Allow adjacent values only for the two irrational lengths.
    const fn norm(id: &'static str, left: &'static [i64], expected: f64) -> Self {
        let exact = expected == (expected as i32) as f64;
        Self {
            id,
            left,
            right: None,
            low: if exact {
                expected
            } else {
                expected.next_down()
            },
            high: if exact { expected } else { expected.next_up() },
        }
    }

    /// Measurement ID, distinct from the archived construction workloads.
    pub const fn id(self) -> &'static str {
        self.id
    }

    /// Resolve a current projection ID, rejecting unrecognized operations.
    pub(super) fn find(id: &str) -> Option<&'static Self> {
        VECTOR_PROJECTIONS.iter().find(|case| case.id == id)
    }

    /// Copy the selected vectors and bounds into one native fixture.
    /// A null result indicates construction failed.
    pub(super) fn native(self) -> *mut NativeBenchmarkFixture {
        // SAFETY: dot fixes both array lengths at construction. A null
        // second pointer requests the norm. All data have static lifetime.
        unsafe {
            ec_benchmark_vector_projection_new(
                self.left.len(),
                self.left.as_ptr(),
                self.right.map_or(std::ptr::null(), <[i64]>::as_ptr),
                self.low,
                self.high,
            )
        }
    }

    /// Reject nonfinite and out-of-range observations inside the measured loop.
    fn check(self, value: f64) -> f64 {
        assert!(
            (self.low..=self.high).contains(&value),
            "{} projected to {value}",
            self.id
        );
        value
    }

    /// Include input conversion, exact arithmetic and projection. Panic
    /// on adapter failure or a value outside the fixture bounds.
    pub fn oracle(self) -> f64 {
        self.check(
            match self.right {
                Some(right) => linear::vector_dot_projection(self.left, right),
                None => linear::vector_norm_projection(self.left),
            }
            .expect("vector oracle"),
        )
    }

    /// Lift integer inputs once. Each call constructs and projects a
    /// fresh result. Panic on scalar failure, overflow or a failed check.
    /// The closure retains the lifted operands and borrows the fixture bounds.
    pub fn hyper_runner(&self) -> Box<dyn Fn() -> f64 + '_> {
        match self.left.len() {
            2 => self.prepare(Vector2::new, Vector2::dot, Vector2::magnitude),
            3 => self.prepare(Vector3::new, Vector3::dot, Vector3::magnitude),
            4 => self.prepare(Vector4::new, Vector4::dot, Vector4::magnitude),
            _ => unreachable!(),
        }
    }

    /// Specialize the loop at setup. Norms retain only one vector.
    fn prepare<const N: usize, V: 'static>(
        &self,
        new: fn([Real; N]) -> V,
        dot: impl Fn(&V, &V) -> Real + 'static,
        magnitude: impl Fn(&V) -> hyperlattice::BlasResult<Real> + 'static,
    ) -> Box<dyn Fn() -> f64 + '_> {
        let project =
            |value: Real| self.check(value.to_f64_lossy().expect("finite vector projection"));
        let a = new(lift(self.left));
        if let Some(right) = self.right {
            let b = new(lift(right));
            Box::new(move || project(dot(&a, &b)))
        } else {
            Box::new(move || project(magnitude(&a).expect("integer vector length")))
        }
    }
}

/// Convert every component of a fixed fixture with exactly N entries.
pub(super) fn lift<const N: usize>(values: &[i64]) -> [Real; N] {
    <[i64; N]>::try_from(values).unwrap().map(Real::from)
}

/// Checked scalar comparisons. The two irrational targets are the
/// nearest binary64 values to √50 and √86 respectively.
pub const VECTOR_PROJECTIONS: &[VectorProjection] = &[
    VectorProjection::dot("vector2.dot_projection", &LEFT2, &RIGHT2, -23),
    VectorProjection::norm("vector2.norm_projection", &LEFT2, 5.),
    VectorProjection::dot("vector3.dot_projection", &LEFT3, &RIGHT3, -88),
    VectorProjection::norm("vector3.norm_projection", &LEFT3, 7.0710678118654755),
    VectorProjection::dot("vector4.dot_projection", &LEFT4, &RIGHT4, -190),
    VectorProjection::norm("vector4.norm_projection", &LEFT4, 9.273618495495704),
];

#[cfg(test)]
mod tests {
    //! Check the projection contract separately from the timing loops.
    use super::*;
    use crate::{OracleError, PreparedBenchmark};
    use std::{marker::PhantomData, ptr::NonNull};

    /// Compute integer references from the declared vectors. The target
    /// of each irrational norm is the hardware-rounded square root.
    #[test]
    fn projections_are_bounded_by_independent_integer_reductions() {
        for case in VECTOR_PROJECTIONS {
            let other = case.right.unwrap_or(case.left);
            assert_eq!(case.left.len(), other.len());
            let sum: i64 = case.left.iter().zip(other).map(|(x, y)| x * y).sum();
            let expected = if case.right.is_some() {
                sum as f64
            } else {
                (sum as f64).sqrt()
            };
            let bounds = if case.right.is_some() || sum.isqrt().pow(2) == sum {
                (expected, expected)
            } else {
                (expected.next_down(), expected.next_up())
            };
            assert_eq!((case.low, case.high), bounds);
            for x in [
                case.low,
                expected,
                case.high,
                case.oracle(),
                case.hyper_runner()(),
            ] {
                assert_eq!(case.check(x), x);
            }
            for x in [
                case.low.next_down(),
                case.high.next_up(),
                f64::NAN,
                f64::INFINITY,
                f64::NEG_INFINITY,
            ] {
                assert!(std::panic::catch_unwind(|| case.check(x)).is_err());
            }
        }
    }

    /// Force a wrong answer on a norm and a dot product, then retry
    /// the same fixture. No nonempty run may report success.
    #[test]
    fn retained_projections_require_a_finite_in_range_result() {
        for case in VECTOR_PROJECTIONS {
            let bad = VectorProjection {
                low: 0.,
                high: 0.,
                ..*case
            };
            let mut fixture = PreparedBenchmark {
                native: NonNull::new(bad.native()).unwrap(),
                _not_send_or_sync: PhantomData,
            };
            for _ in 0..2 {
                fixture.run_iterations(0).unwrap();
                assert_eq!(
                    fixture.run_iterations(1),
                    Err(OracleError {
                        status: -2,
                        operation: "ec_benchmark_fixture_run"
                    })
                );
            }
            for (low, high) in [(1., 0.), (f64::NAN, 1.), (0., f64::INFINITY)] {
                assert!((VectorProjection { low, high, ..*case }).native().is_null());
            }
        }
        let input = [0; 5];
        // SAFETY: invalid counts have backing arrays. Missing left
        // input must be rejected before any read.
        unsafe {
            for n in [0, 1, 5] {
                assert!(
                    ec_benchmark_vector_projection_new(n, input.as_ptr(), std::ptr::null(), 0., 1.)
                        .is_null()
                );
            }
            assert!(
                ec_benchmark_vector_projection_new(2, std::ptr::null(), input.as_ptr(), 0., 1.)
                    .is_null()
            );
        }
    }
}
