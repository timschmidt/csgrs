# Changelog

## [0.7.0] - Unreleased

### Breaking

- Both transform-kind enums now call the fallback `General`. See the
  [classification migration](../../docs/MIGRATIONS.md#hyperlattice-transform-classification-2026-12-31).

- `Matrix4::div_diagonal_direction_vector` takes three spatial scales and
  a `Vector3`. The result retains its homogeneous weight. See the
  [direction migration](../../docs/MIGRATIONS.md#hyperlattice-direction-prescaling-2026-12-31).

- Matrix vector and direction batches now return `BlasResult<Vec<_>>`.
  Propagate storage errors as described in the
  [batch migration](../../docs/MIGRATIONS.md#hyperlattice-matrix-batch-storage-2026-12-31).

- Use `magnitude()?` for vector length and `zero()` to construct a zero
  vector. Removed the panicking `norm()` and duplicate `zeros()`. See the
  [vector migration](../../docs/MIGRATIONS.md#hyperlattice-vector-length-2026-12-31).

- `ProductSum2Facts` queries borrow the packet. The three count methods
  return `usize` to cover all stored terms. Mask methods include `prefix`
  in their names to identify their 64-term scope. See the
  [product status migration](../../docs/MIGRATIONS.md#hyperlattice-product-status-queries-2026-12-31).

- Use `BlasResult` for both ordinary and checked arithmetic. Removed
  `CheckedBlasResult`. Ordinary `Matrix4` division by a translated
  diagonal scale now permits scalar refinement for owned operands
  as it does for borrowed ones. See the
  [right division migration](../../docs/MIGRATIONS.md#hyperlattice-right-division-and-arithmetic-results-2026-12-26)
  for guard behavior and consolidated benchmark labels.

- Use `inverse` or `inverse_checked` on `Matrix3` and `Matrix4`. The
  matrix `reciprocal` and `reciprocal_checked` aliases have been removed.
  Scalar and complex reciprocal operations are unchanged. See the
  [matrix migration](../../docs/MIGRATIONS.md#hyperlattice-matrix-inversion-2026-12-26)
  for the corresponding benchmark names and estimate lookup rules.

- The scalar free functions are removed in favour of the native
  `hyperreal::Real` methods: the constants `zero`, `one`, `e`, `pi`, `tau`
  and `i`; `sqrt`, `exp`, `ln`, `log10`, `pow`, `powi`, `sin`, `cos`, `tan`,
  `sinh`, `cosh`, `tanh`, `asin`, `acos`, `atan`, `asinh`, `acosh`, `atanh`;
  `reciprocal`, `reciprocal_ref` and `zero_status`; and every `*_with_abort`
  variant of them. Use `Real::sqrt`, `Real::pi`, `Complex::i`,
  `Real::inverse`, `Real::inverse_ref`, `Real::powi_i64`,
  `Real::zero_status` and so on, and attach cancellation with `Real::abort`
  before the operation. `reciprocal_checked` and `reciprocal_ref_checked`
  remain because they reject unknown-zero divisors without refinement;
  `reciprocal_checked_with_abort` is removed.
- Re-exported Hyperreal types now use Hyperreal's own names: `ZeroStatus` is
  `ZeroKnowledge`, `RealFacts` is `RealStructuralFacts`, `RealDomainFacts`
  is `DomainFacts`, `RealDomainStatus` is `DomainStatus`,
  `RealExpressionDegree` is `ExpressionDegree`, `RealMagnitudeBits` is
  `MagnitudeBits`, `RealSymbolicDependencyMask` is `SymbolicDependencyMask`,
  `RealZeroOneMinusOneStatus` is `ZeroOneMinusOneStatus`, and
  `ExactRealSetFacts` is `RealExactSetFacts`. Public fields and return types
  of the `*Facts` structs change accordingly.
- The prepared-matrix API is replaced by immediate operations.
  `PreparedMatrix3`, `PreparedMatrix4`, `PreparedRightDivisor3`,
  `PreparedRightDivisor4`, `MatrixPreparedCacheState`, and
  `Matrix3`/`Matrix4::{prepare, prepare_right_divisor,
  div_matrix_with_prepared, div_matrix_checked_with_prepared,
  div_matrix_checked_with_prepared_with_abort}` (plus
  `Matrix4::div_exact_rational_matrix_with_prepared`) are removed; call
  `inverse`, `inverse_checked`, `div_matrix_checked` or
  `div_matrix_checked_with_abort` on the matrix directly.
- The transform-handle API is removed: `Matrix3::transform_vec3_handle`,
  `Matrix3::transform_vec3_with`, `Matrix4::transform_vec4_handle` and
  `Matrix4::transform_vec4_with`. Use `Matrix3::transform_vec3`,
  `Matrix3::transform_vec3_batch`, `Matrix4::transform_vec4`,
  `Matrix4::transform_vec4_batch` and the `transform_vec4_point*` and
  `transform_vec4_direction*` methods.
- `Matrix3`/`Matrix4::{upper,lower}_triangular_inverse_checked_with_abort`
  and `div_{upper,lower}_triangular_checked_with_abort` are removed. They
  never refined, so the corresponding `*_checked` methods are equivalent.
- `SharedScaleVec` no longer has public `exact` and `facts` fields; read them
  through `SharedScaleVec::facts()`, whose `exact` field holds the exact-set
  summary.
- `Complex::powi(0)` and `Complex::powi_checked(0)` return
  `Err(Problem::UnknownZero)` when cheap component facts leave zero
  unresolved. A known zero still returns `Err(Problem::NotANumber)` and a
  known nonzero base returns one. Version 0.6.0 also returned one for an
  unresolved base.
- `Real`, `Rational` and the other re-exported types come from Hyperreal
  0.14.

### Added

- Add exact translated parameter boxes for authored center/radius vectors,
  with affine composition, offset restrictions and validated native replay.

- Re-export independently authored `CenteredVector` and `CenteredMatrix`
  definitions through the interval feature, with validated component replay.

- Re-export exact `AffineMap`, `AffineImage`, `AffineBox` and `AffineSource`
  through the optional interval features. Subsequent maps retain correlations.

- Add optional Cartesian `IntervalVector`, `IntervalMatrix` and `BoxN`
  re-exports from the Rust 1.88 `no_std` `hyperlattice-interval` companion.
  Backend features are additive; existing no-default Real APIs remain available.

- `Complex::jacobi_sncndn` and `Complex::jacobi_epsilon` evaluate Jacobi's
  sn, cn, dn and epsilon at complex arguments for a real parameter `m < 1`,
  including negative parameters. Poles return `Problem::DivideByZero` and an
  unresolved denominator returns `Problem::UnknownZero`.
- `Complex::atanh` evaluates the principal inverse hyperbolic tangent off the
  real cuts `(-∞,-1]` and `[1,∞)`. Recognized endpoints return
  `Problem::Infinity` and proved exterior real points return
  `Problem::NotANumber`. An unresolved cut test returns `Problem::Exhausted`.
  Real-axis evaluation can also propagate `Problem::UnknownZero` if it
  cannot establish that `1-x` is nonzero.
- `Matrix3::transform_vec3`, `Matrix4::transform_vec4`,
  `Matrix4::transform_point3_batch` and `Matrix4::transform_direction3_batch`.
- A `serde` feature that derives `Serialize` and `Deserialize` for `Point2`
  and enables `hyperreal/serde`.
- `Matrix4::rotation_between_unit_vectors` builds the minimal rotation
  between caller-certified unit vectors. Antipodal inputs return
  `Problem::DivideByZero`; a divisor that cannot be certified nonzero
  returns `Problem::UnknownZero`.

### Changed

- `Matrix4::rotation_axis_angle` with an axis along a coordinate axis (any
  nonzero length, either direction) now returns the same matrix as
  `rotation_x`, `rotation_y` or `rotation_z`, keeping the exact zero entries,
  instead of normalizing the axis.
- Exact scalar, vector, complex and matrix kernels were reworked for speed.
  Each retained change and its measurement is recorded in
  [`PERFORMANCE.md`](PERFORMANCE.md).
- Declares a minimum supported Rust version (MSRV) of 1.95.0; 0.6.0 declared
  none.
- Development moved to the
  [csgrs repository](https://github.com/timschmidt/csgrs), which the
  `repository` field now names.

### Fixed

- Resolve exact zero and π angles for vectors related by a recognized
  rational scale. Preserve right angles when the original dot product
  has a structural zero certificate and the normalized cosine is symbolic.
  Both checked normalizations still have to succeed.

- `ProductSum2Facts::all_terms_known_zero` now recognizes all-zero packets
  longer than `u32::MAX`. Counts no longer wrap at 2³².

- Shared-scale point and vector constructors decline arrays longer than 128
  coordinates. These could panic in checked builds or produce incomplete
  support masks in release builds. Lane 127 remains representable.

- `Matrix4::rotation_between_vectors` no longer returns `Problem::UnknownZero`
  for non-parallel vectors whose cross product has no structural nonzero
  certificate. It builds the same rotation as `c I + [k]x + k kᵀ / (1 + c)`
  instead. Inputs that already succeeded return the same matrix.

For 0.6.0 and earlier, see [crates.io](https://crates.io/crates/hyperlattice/versions).
