//! Linear algebra and coordinate expressions over exact native Hyperreal scalars.
//!
//! [`Complex`], [`Vector2`]/[`Vector3`]/[`Vector4`], [`Matrix3`]/[`Matrix4`],
//! and Cartesian points store [`Real`] coordinates. Matrix storage is row-major
//! and transforms act on column vectors. Raw homogeneous point/line/plane carriers
//! and [`Aabb`] also accept degenerate data; constructing them does not establish
//! geometric validity, incidence, topology, or a selected intersection solution.
//!
//! Scalar arithmetic and domain decisions remain with Hyperreal. Fallible lattice
//! operations return [`BlasResult`] when they propagate [`Problem`] directly.
//! Each operation documents which domain proofs it requires or may refine.
//! Checked entry points guard selected divisors using structural/cached
//! [`ZeroKnowledge`]. Where such a guard runs, zero gives [`Problem::DivideByZero`]
//! and unknown gives [`Problem::UnknownZero`] without starting refinement there.
//! Exact shortcuts and later native reciprocal operations have their own contracts.
//! [`AbortSignal`] is cooperative and path-dependent, not a deadline or total-work bound.
//!
//! Exact expressions remain authoritative without eager canonicalization. Native
//! scalar equality, and coordinatewise equality of these carriers, is structural;
//! unequal representations need not mean unequal mathematical values. Scheduling
//! facts about sparsity, shared denominators and transform kinds describe queried
//! coordinates, not proof of filled-set equality or topology. Publicly editable
//! fact packets are not self-validating and detached facts must be reconsidered
//! after input changes. This crate adds no geometry policy or provenance receipt.
//!
//! # Exact ingress and explicit projections
//!
//! Finite `f32`/`f64` inputs are imported as their exact binary values through checked
//! conversions; NaN and infinity fail. In particular, `0.1_f64` is not one tenth.
//! Use [`Rational::fraction`] for an exact ratio. Named lossy exports such as
//! [`Real::to_f64_lossy`] are intended for display and external numeric interfaces;
//! diagnostic formatting is not a lossless interchange contract.
//!
//! ```
//! use hyperlattice::{Rational, Real};
//!
//! let tenth = Real::new(Rational::fraction(1, 10).unwrap());
//! let binary_tenth = Real::try_from(0.1_f64).unwrap();
//! assert_ne!(binary_tenth, tenth); // Both are exact rational values.
//! assert!(Real::try_from(f64::NAN).is_err());
//! ```
//!
//! # Features
//!
//! No optional features are enabled by default. Hyperreal remains a required
//! dependency; this facade is not the companion's primitive `no_std` build.
//!
//! | Feature | Effect |
//! | --- | --- |
//! | `arbitrary` | Fuzz generation for Complex, Vector2/3/4 and Matrix3/4 using finite binary64 or integer seeds; nonfinite float seeds are sanitized to zero. |
//! | `serde` | Enables native Real serialization and Point2 field derives; forwards Serde to the interval companion only when that dependency is enabled. It does not add serialization to every lattice carrier. |
//! | `hyperreal-dispatch-trace` | Enables forwarding to Hyperreal's opt-in, thread-local recorder; compiling the feature alone does not start recording. |
//! | `interval` | Reexports the companion's generic interval/affine carriers and error/backend traits, without selecting a scalar backend. |
//! | `interval-fixed` | Enables `interval` and the companion's fixed-point backend. |
//! | `interval-dyadic` | Enables `interval` and the companion's budgeted arbitrary-precision dyadic backend. |
//! | `interval-rational` | Enables `interval` and exact rational interval arithmetic. |
//! | `interval-hyperreal` | Enables `interval` and Hyperreal enclosure integration, including the companion's rational and dyadic dependencies. |
//! | `interval-float-enclosure` | Enables `interval` and primitive floating enclosures, subject to Hyperinterval's environment qualification. |
//!
//! Interval vectors/matrices denote Cartesian products; their arithmetic returns
//! enclosures. Retained affine-image carriers preserve source/map dependence for
//! further affine composition. Use the companion package directly for its primitive
//! allocation-free `no_std` configuration; rational/Hyperreal backends have different
//! dependency and resource contracts. Backend details belong to the companion docs.
//!
//! Private implementation documentation can be generated from the workspace with
//! `cargo doc -p hyperlattice --all-features --no-deps --document-private-items`.
//!
//! # Examples
//!
//! ```
//! use hyperlattice::{Matrix3, Real, Vector3};
//!
//! /// Import the integer fixture without a floating-point intermediate.
//! fn r(value: i32) -> Real {
//!     value.into()
//! }
//!
//! let v = Vector3::new([r(3), r(4), r(0)]);
//! assert_eq!(v.dot(&v), r(25));
//! assert_eq!(Real::sqrt(v.dot(&v)).unwrap(), r(5));
//!
//! let identity = Matrix3::identity();
//! assert_eq!(identity * v.clone(), v);
//! ```

#![warn(missing_docs)]

/// The companion's Cartesian interval algebra and retained affine-image carriers.
///
/// This reexport preserves type identity and backend contracts. Depend directly on
/// the companion for its primitive allocation-free no_std configuration; enabling
/// this facade feature retains Hyperlattice's required Real/std dependencies.
#[cfg(feature = "interval")]
pub use hyperlattice_interval as interval;
#[cfg(feature = "interval")]
/// Retains the dependence of transformed coordinates on one Cartesian source box.
///
pub use hyperlattice_interval::AffineBox;
#[cfg(feature = "interval")]
/// Stores a bounded sequence of square maps in application order.
///
pub use hyperlattice_interval::AffineChain;
#[cfg(feature = "interval")]
/// Carries source parameters through successive maps before requesting an enclosure.
///
pub use hyperlattice_interval::AffineImage;
#[cfg(feature = "interval")]
/// Acts on interval sources with exact, singleton linear and translation entries.
///
pub use hyperlattice_interval::AffineMap;
#[cfg(feature = "interval")]
/// Lets affine operations restrict the original parameters of a retained source.
///
pub use hyperlattice_interval::AffineSource;
#[cfg(feature = "interval")]
/// Names an interval vector as an axis-aligned box, including the empty case.
///
pub use hyperlattice_interval::BoxN;
#[cfg(feature = "interval")]
/// Stores authored center and radius matrices before projecting endpoint bounds.
///
pub use hyperlattice_interval::CenteredMatrix;
#[cfg(feature = "interval")]
/// Stores authored centers and nonnegative radii even when bounds would overflow.
///
pub use hyperlattice_interval::CenteredVector;
#[cfg(feature = "interval")]
/// Connects Cartesian operations to a sealed scalar backend and its shared context.
///
pub use hyperlattice_interval::IntervalArithmetic;
#[cfg(feature = "interval")]
/// Preserves scalar causes alongside Cartesian shape, index and capacity errors.
///
pub use hyperlattice_interval::IntervalLatticeError;
#[cfg(feature = "interval")]
/// Represents independently varying matrix entries in row-major order.
///
pub use hyperlattice_interval::IntervalMatrix;
#[cfg(feature = "interval")]
/// Collects independent real interval coordinates into one Cartesian set.
///
pub use hyperlattice_interval::IntervalVector;
#[cfg(feature = "interval")]
/// Defines centers and radii from retained matrix bounds without rounding them.
///
pub use hyperlattice_interval::MidpointRadiusMatrix;
#[cfg(feature = "interval")]
/// Keeps interval lanes for exact reconstruction from a midpoint and radius view.
///
pub use hyperlattice_interval::MidpointRadiusVector;
#[cfg(feature = "interval")]
/// Keeps a center fixed while restrictions narrow the permitted offsets.
///
pub use hyperlattice_interval::TranslatedBox;

/// Summarizes structural evidence about the domains of common scalar functions.
///
pub use hyperreal::DomainFacts;
/// Distinguishes a proved domain violation from a check that needs further work.
///
pub use hyperreal::DomainStatus;
/// Distinguishes structurally constant expressions from those of unknown degree.
///
pub use hyperreal::ExpressionDegree;
/// Describes a leading binary position. Check `exact_msd` before treating it as exact.
///
pub use hyperreal::MagnitudeBits;
/// Supplies exact ratios for coordinates and transforms, including decimal fractions.
///
pub use hyperreal::Rational;
/// Classifies the storage cost of an exposed ratio for planning repeated arithmetic.
///
pub use hyperreal::RationalStorageClass;
/// Carries exact coordinate expressions even when a comparison remains undecided.
///
pub use hyperreal::Real;
/// Distinguishes dyadic denominators from a shared non-dyadic denominator.
///
pub use hyperreal::RealExactSetDenominatorKind;
/// Groups dyadic coordinate sets by their largest denominator exponent.
///
pub use hyperreal::RealExactSetDyadicExponentClass;
/// Summarizes exact rational structure across a borrowed group of coordinates.
///
pub use hyperreal::RealExactSetFacts;
/// Describes conservative sign information for scheduling work over a scalar set.
///
pub use hyperreal::RealExactSetSignPattern;
/// Names a known scalar sign when inspection or refinement has decided it.
///
pub use hyperreal::RealSign;
/// Collects available sign, zero, rational and magnitude evidence for a scalar.
///
pub use hyperreal::RealStructuralFacts;
/// Tracks symbolic families shared by an expression without identifying individual nodes.
///
pub use hyperreal::SymbolicDependencyMask;
/// Keeps an unresolved structural zero test distinct from either definite answer.
///
pub use hyperreal::ZeroKnowledge;
/// Recognizes zero and signed units, leaving other or unresolved values together.
///
pub use hyperreal::ZeroOneMinusOneStatus;

/// Feature-gated forwarding of lattice dispatch events to the native scalar recorder.
mod trace;
/// Route lattice dispatch labels to the feature-selected recorder or empty expansion.
pub(crate) use trace::trace_dispatch;

/// Native scalar result/error aliases and a shared cooperative cancellation handle.
mod error;
/// Shares a cooperative cancellation flag with operations that poll it.
///
pub use error::AbortSignal;
/// Propagates native scalar errors through fallible lattice arithmetic.
///
pub use error::BlasResult;
/// Carries the original scalar diagnostic through checked vector and matrix operations.
///
pub use error::Problem;

/// Private arithmetic adapters and rational-storage dispatch, retaining scalar-owned authority.
mod kernels;
/// Select a rational or dyadic schedule from the scalar’s recognized representation.
pub(crate) use kernels::ExactRationalKind;
/// Provide fixed-shape arithmetic schedules over borrowed native operands.
pub(crate) use kernels::RealKernelExt;

/// Exact planar expressions and conservative support facts, without geometric sign decisions.
mod algebra2;
/// Reports known zero components and any certified axis of a planar displacement.
///
pub use algebra2::Displacement2Facts;
/// Describes determinant support without deciding the orientation of a triangle.
///
pub use algebra2::Orient2Facts;
/// Stores zero knowledge per product. Counts cover every term and masks cover the first 64.
///
pub use algebra2::ProductSum2Facts;
/// Infers a product’s zero status from structural facts about its factors.
///
pub use algebra2::ProductTerm2Facts;
/// Subtracts the start point from the end point to produce a reusable coordinate pair.
///
pub use algebra2::displacement2;
/// Inspects planar differences for structural zeros and discards the expressions.
///
pub use algebra2::displacement2_facts;
/// Forms the inner product of two borrowed planar coordinate pairs.
///
pub use algebra2::dot2;
/// Constructs twice the signed triangle area for a later sign decision.
///
pub use algebra2::orient2_expr;
/// Inspects the two anchor displacements and determinant terms before expansion.
///
pub use algebra2::orient2_expr_facts;
/// Adds every product with a plus sign, even when a product is negative.
///
pub use algebra2::positive_product_sum2;
/// Examines term support in array order without evaluating the sum.
///
pub use algebra2::product_sum2_facts;
/// Checks both factors for known zeros without multiplying them.
///
pub use algebra2::product_term2_facts;
/// Adds or subtracts each pairwise product according to the supplied signs.
///
pub use algebra2::signed_product_sum2;
/// Returns the squared Euclidean separation without a square root or comparison.
///
pub use algebra2::squared_distance2;
/// Sums the squares of two existing coordinates, preserving their exact expressions.
///
pub use algebra2::squared_norm2;
/// Constructs the signed parallelogram area spanned by two planar vectors.
///
pub use algebra2::wedge2;

/// Structural divisor guards and cooperative abort attachment used by lattice arithmetic.
mod scalar;
/// Consumes a scalar to invert it only when its nonzero status is known.
///
pub use scalar::reciprocal_checked;
/// Borrows the divisor and rejects zero or unresolved zero status before inversion.
///
pub use scalar::reciprocal_ref_checked;

/// Complex expression pairs, arithmetic and elementary/Jacobi continuation over native Reals.
mod complex;
/// Pairs real and imaginary expressions without attempting to normalize them.
///
pub use complex::Complex;

/// Fixed-size vector arithmetic, structural metadata and equal-denominator coordinate views.
mod vector;
/// Identifies the X or Y coordinate for planar support queries.
///
pub use vector::Axis2;
/// Owns exact rational coordinates with equal reduced denominators and retained facts.
///
pub use vector::SharedScaleVec;
/// Identifies a planar unit basis vector together with its orientation.
///
pub use vector::SignedAxis2;
/// Retains exact unit length through normalization and read-only access.
pub use vector::UnitVector3;
/// Holds an editable pair of exact scalars for planar arithmetic.
///
pub use vector::Vector2;
/// Summarizes support and signed-axis information for the queried coordinate pair.
///
pub use vector::Vector2Facts;
/// Holds three exact coordinates for spatial vector arithmetic.
///
pub use vector::Vector3;
/// Describes known coordinate structure without deciding spatial relations.
///
pub use vector::Vector3Facts;
/// Uses all four coordinates in vector arithmetic, including the homogeneous lane.
///
pub use vector::Vector4;
/// Combines coordinate support with structural information about the fourth lane.
///
pub use vector::Vector4Facts;
/// Recognizes zero or unit weight and leaves other homogeneous weights unclassified.
///
pub use vector::Vector4HomogeneousKind;
/// Summarizes common rational scale and known coordinate support for dispatch.
///
pub use vector::VectorSharedScaleFacts;
/// Borrows vector coordinates that expose equal reduced rational denominators.
///
pub use vector::VectorSharedScaleView;

/// Cartesian point carriers, vector conversions and borrowed coordinate-fact snapshots.
mod point;
/// Stores planar coordinates without certifying incidence on any curve.
///
pub use point::Point2;
/// Records known planar coordinate support and symbolic dependency families.
///
pub use point::Point2Facts;
/// Stores spatial coordinates independently of mesh identity and incidence.
///
pub use point::Point3;
/// Records the structure of three point coordinates at the time of inspection.
///
pub use point::Point3Facts;
/// Describes the rational scale and coordinate support of a point snapshot.
///
pub use point::PointSharedScaleFacts;
/// Borrows point coordinates after checking for a common reduced denominator.
///
pub use point::PointSharedScaleView;

/// Raw minimum/maximum corner storage without ordering, emptiness or containment validation.
mod aabb;
/// Stores two spatial corners without checking their order or certifying enclosure.
///
pub use aabb::Aabb;

/// Unnormalized homogeneous carriers and division-free intersection expressions.
mod projective;
/// Pairs direction and moment without checking the Plücker relation.
///
pub use projective::HomogeneousLine3;
/// Stores a homogeneous tuple whose affine interpretation requires nonzero weight.
///
pub use projective::HomogeneousPoint3;
/// Supplies a borrowed normal and offset for homogeneous plane calculations.
///
pub use projective::Plane3Coefficients;
/// Retains an unnormalized plane equation that may lack an affine solution.
///
pub use projective::ProjectivePlane3;
/// Constructs the incidence expression without deciding whether it vanishes.
///
pub use projective::homogeneous_point_plane_expression;
/// Builds a candidate homogeneous point that can vanish for a contained line.
///
pub use projective::intersect_homogeneous_line_plane;
/// Returns signed minors without testing rank or a unique affine intersection.
///
pub use projective::intersect_three_planes;
/// Forms line coordinates that can all vanish for dependent plane equations.
///
pub use projective::intersect_two_planes;

/// Row-major fixed-size matrices, arithmetic dispatch and column-vector transforms.
mod matrix;
/// Applies a three-by-three matrix to column vectors, including planar homogeneous data.
///
pub use matrix::Matrix3;
/// Snapshots entry masks and scalar structure for three-by-three arithmetic.
///
pub use matrix::Matrix3StructuralFacts;
/// Identifies recognized planar transform structure for dispatch.
///
pub use matrix::Matrix3TransformKind;
/// Acts on four-component columns, including homogeneous points and directions.
///
pub use matrix::Matrix4;
/// Snapshots entry and transform structure before further matrix edits.
///
pub use matrix::Matrix4StructuralFacts;
/// Classifies spatial transform structure without determining orientation.
///
pub use matrix::Matrix4TransformKind;
/// Suggests a determinant evaluation order without predicting its sign.
///
pub use matrix::MatrixDeterminantScheduleHint;
/// Selects one of four coordinates with a positive or negative unit coefficient.
///
pub use matrix::SignedAxis4;
/// Retains four signed coordinate choices whose input indices are distinct.
pub use matrix::SignedPermutation4;

/// Optional fuzz generators for complex/vector/matrix carriers using sanitized numeric seeds.
#[cfg(feature = "arbitrary")]
mod arbitrary_impls;
