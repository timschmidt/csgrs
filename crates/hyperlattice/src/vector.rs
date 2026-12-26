//! Fixed-size vectors and shared-scale scheduling facts over exact native [`Real`].
//!
//! Vector2/3/4 expose editable coordinates, structural equality and scalar-owned
//! arithmetic. Fact packets describe the coordinates when queried; they are not
//! mutation-tracked predicate proofs. Hyperlimit owns topology decisions and policy.
//! Shared-scale carriers retain equal reduced denominators without exposing scalar
//! storage, while private dispatch keeps dimension-specific product-sum shapes.
//! Cancellation is cooperative and path-dependent; precision, total work, retained
//! memory and deadlines are separate, and no new global resource bound is added.

use std::array::from_fn;
use std::fmt;
use std::ops::{Add, Div, Index, IndexMut, Mul, Neg, Sub};
use std::sync::atomic::Ordering;

use crate::scalar::{clone_with_abort, reject_definite_zero, require_known_nonzero, with_abort};
use crate::{
    AbortSignal, BlasResult, Problem, Real, RealExactSetFacts, RealKernelExt,
    SymbolicDependencyMask, ZeroKnowledge, ZeroOneMinusOneStatus,
};

/// Coordinate axis in a 2D vector.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Axis2 {
    /// The x axis.
    X,
    /// The y axis.
    Y,
}

/// Signed 2D basis axis certified by vector structural facts.
///
/// This is a compact object-level certificate for vectors whose coordinates
/// are exactly one signed unit and one exact zero. It lets sparse linear
/// algebra, curve, and predicate preparation code choose signed-axis schedules
/// without repeating scalar identity probes. This structural fact remains
/// separate from geometric decisions.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SignedAxis2 {
    /// Positive X axis.
    PosX,
    /// Negative X axis.
    NegX,
    /// Positive Y axis.
    PosY,
    /// Negative Y axis.
    NegY,
}

impl SignedAxis2 {
    /// Returns the unsigned coordinate axis.
    pub const fn axis(self) -> Axis2 {
        match self {
            Self::PosX | Self::NegX => Axis2::X,
            Self::PosY | Self::NegY => Axis2::Y,
        }
    }

    /// Returns whether this signed axis has negative orientation.
    pub const fn is_negative(self) -> bool {
        matches!(self, Self::NegX | Self::NegY)
    }

    /// Returns `1` for positive axes and `-1` for negative axes.
    pub fn sign_real(self) -> Real {
        if self.is_negative() {
            -Real::one()
        } else {
            Real::one()
        }
    }
}

impl Axis2 {
    /// Return component index zero for X and one for Y.
    pub const fn index(self) -> usize {
        match self {
            Self::X => 0,
            Self::Y => 1,
        }
    }

    /// Returns a one-bit mask for this axis.
    pub const fn bit(self) -> u8 {
        1 << self.index()
    }
}

/// Borrowed view of vector coordinates that share an exact rational scale.
///
/// The view keeps references to the original [`Real`] coordinates and exposes
/// only conservative object facts: exact-set schedule eligibility,
/// denominator kind, coarse rational storage class, plus zero/nonzero masks. It
/// intentionally does not expose numerators or the common denominator;
/// `hyperreal::Rational` remains responsible for scalar storage and reduction.
/// This is the first borrowed common-scale object in the vector layer and
/// preserves rational object structure before scalar expansion.
///
/// Constructed views require a nonempty exact-rational set with equal reduced
/// denominators, including integers and dyadics. Coordinates are not rescaled to
/// find a common denominator. More than 128 lanes return `None` before the scan.
/// Fact queries trust the public, editable masks. Arithmetic uses the private,
/// originally validated coordinate references.
#[derive(Clone, Copy, Debug)]
pub struct VectorSharedScaleView<'a, const N: usize> {
    /// Original coordinate references; construction certifies their exact-rational shape without rescaling.
    components: [&'a Real; N],
    /// Exact-rational representation facts for all borrowed coordinates.
    pub exact: RealExactSetFacts,
    /// Bit mask of coordinates known to be exactly zero.
    pub known_zero_mask: u128,
    /// Bit mask of coordinates known to be nonzero.
    pub known_nonzero_mask: u128,
    /// Bit mask of coordinates whose zero status is unknown.
    pub unknown_zero_mask: u128,
}

/// Conservative fact packet for a shared-scale vector object.
///
/// This is the stable scheduling surface for common-scale vector storage and
/// borrowed common-scale views. It groups exact-set facts, sparse masks, and
/// count helpers without exposing rational numerators or denominators. Keeping
/// this object-level packet separate from scalar storage lets geometric objects
/// choose arithmetic packages before expanding into big-number operations.
///
/// Meaningful certificates require a matching, unmodified packet from a vector
/// or view. All fields are public: manually inconsistent masks are not validated,
/// counts include every set bit, and queries do not re-prove coordinate facts.
/// Whole-mask comparisons return false for N>128; zero masks at N=0 make both all-zero and
/// all-nonzero comparisons true, although shared-scale constructors reject empties.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct VectorSharedScaleFacts<const N: usize> {
    /// Exact-rational representation facts for all coordinates.
    pub exact: RealExactSetFacts,
    /// Bit mask of coordinates known to be exactly zero.
    pub known_zero_mask: u128,
    /// Bit mask of coordinates known to be nonzero.
    pub known_nonzero_mask: u128,
    /// Bit mask of coordinates whose zero status is unknown.
    pub unknown_zero_mask: u128,
}

impl<const N: usize> VectorSharedScaleFacts<N> {
    /// Returns true when every coordinate is known to be exactly zero.
    pub fn is_known_zero(self) -> bool {
        crate::kernels::coordinate_mask::<N>() == Some(self.known_zero_mask)
    }

    /// Returns true when every coordinate is known to be nonzero.
    pub fn is_known_dense(self) -> bool {
        crate::kernels::coordinate_mask::<N>() == Some(self.known_nonzero_mask)
    }

    /// Counts coordinates known to be exactly zero.
    pub fn known_zero_count(self) -> u32 {
        self.known_zero_mask.count_ones()
    }

    /// Counts coordinates known to be nonzero.
    pub fn known_nonzero_count(self) -> u32 {
        self.known_nonzero_mask.count_ones()
    }

    /// Counts coordinates whose zero status is not structurally certified.
    pub fn unknown_zero_count(self) -> u32 {
        self.unknown_zero_mask.count_ones()
    }

    /// Returns true when the retained facts select a dyadic exact schedule.
    pub fn has_dyadic_schedule(self) -> bool {
        self.exact.has_dyadic_schedule()
    }

    /// Return whether the retained exact-set facts select equal reduced denominators, including integer and dyadic cases; no coordinate rescan occurs.
    pub fn has_shared_denominator_schedule(self) -> bool {
        self.exact.has_shared_denominator_schedule()
    }

    /// Returns true when every coordinate is an exact integer.
    pub fn has_integer_grid_schedule(self) -> bool {
        self.exact.has_integer_grid_schedule()
    }

    /// Returns true when every coordinate is a known signed unit or zero.
    pub fn has_signed_unit_schedule(self) -> bool {
        self.exact.has_signed_unit_schedule()
    }
}

impl<'a, const N: usize> VectorSharedScaleView<'a, N> {
    /// Attempts to build a borrowed shared-scale view from coordinate refs.
    ///
    /// This returns `None` unless every coordinate is an exact rational and all
    /// reduced denominators match. Empty coordinate sets are rejected because no
    /// concrete exact shared-scale schedule can be selected from them.
    ///
    /// More than 128 coordinates return None before scanning because the
    /// scheduling packet stores one bit per coordinate in a u128.
    /// No rescaling or least-common-denominator conversion is performed.
    pub fn from_components(components: [&'a Real; N]) -> Option<Self> {
        crate::trace_dispatch!(
            "hyperlattice_vector",
            "query",
            "shared-scale-view-from-components"
        );
        crate::kernels::coordinate_mask::<N>()?;
        let exact = crate::kernels::exact_real_set_facts(components.iter().copied());
        if !exact.has_shared_denominator_schedule() {
            return None;
        }
        let facts = vector_shared_scale_facts(exact, components);
        Some(Self {
            components,
            exact,
            known_zero_mask: facts.known_zero_mask,
            known_nonzero_mask: facts.known_nonzero_mask,
            unknown_zero_mask: facts.unknown_zero_mask,
        })
    }

    /// Returns the borrowed coordinates.
    pub fn components(self) -> [&'a Real; N] {
        self.components
    }

    /// Returns the number of coordinates in this view.
    pub const fn len(self) -> usize {
        N
    }

    /// Returns whether the view has no coordinates.
    ///
    /// Successfully constructed shared-scale views/owners are nonempty; this generic query tests only N.
    pub const fn is_empty(self) -> bool {
        N == 0
    }

    /// Returns the retained common-scale fact packet for this view.
    pub fn facts(self) -> VectorSharedScaleFacts<N> {
        VectorSharedScaleFacts {
            exact: self.exact,
            known_zero_mask: self.known_zero_mask,
            known_nonzero_mask: self.known_nonzero_mask,
            unknown_zero_mask: self.unknown_zero_mask,
        }
    }

    /// Returns true when every coordinate is known to be exactly zero.
    pub fn is_known_zero(self) -> bool {
        self.facts().is_known_zero()
    }

    /// Returns true when every coordinate is known to be nonzero.
    pub fn is_known_dense(self) -> bool {
        self.facts().is_known_dense()
    }

    /// Counts coordinates known to be exactly zero.
    ///
    /// Callers should prefer this helper over reading the bit-mask layout
    /// directly when choosing sparse exact kernels. This keeps mask encoding
    /// local to `hyperlattice` while preserving object-level structural facts
    /// before scalar expansion.
    pub fn known_zero_count(self) -> u32 {
        self.facts().known_zero_count()
    }

    /// Counts coordinates known to be nonzero.
    pub fn known_nonzero_count(self) -> u32 {
        self.facts().known_nonzero_count()
    }

    /// Counts coordinates whose zero status is not structurally certified.
    pub fn unknown_zero_count(self) -> u32 {
        self.facts().unknown_zero_count()
    }

    /// Returns the dot product with another shared-scale view.
    ///
    /// Both views certify that every lane is already an exact rational, so this
    /// method jumps directly to the known-exact fused product-sum route instead
    /// of asking every factor to prove exactness again. The reducer itself
    /// remains in `hyperreal`, preserving the scalar abstraction boundary. The
    /// fused reduction delays normalization across the product sum.
    pub fn dot(self, rhs: Self) -> Real {
        crate::trace_dispatch!(
            "hyperlattice_vector",
            "method",
            "shared-scale-view-dot-known-exact"
        );
        Real::exact_rational_signed_product_sum_known_exact(
            [true; N],
            from_fn(|index| [self.components[index], rhs.components[index]]),
        )
    }

    /// Returns the squared Euclidean norm using the known-exact dot route.
    ///
    /// This is an algebraic value, not a geometric predicate. Callers that use
    /// the sign of the result for topology must still go through `hyperlimit`.
    pub fn squared_norm(self) -> Real {
        self.dot(self)
    }
}

impl<'a> VectorSharedScaleView<'a, 2> {
    /// Returns the 2D exterior product `self.x * rhs.y - self.y * rhs.x`.
    ///
    /// This is the algebraic determinant behind planar orientation, not an
    /// orientation predicate. The method consumes the retained exact-rational
    /// certificate and dispatches directly to the known-exact product-sum
    /// reducer, preserving object-level common-scale information before scalar
    /// expansion and delaying normalization across the signed sum.
    pub fn wedge(self, rhs: Self) -> Real {
        crate::trace_dispatch!(
            "hyperlattice_vector",
            "method",
            "shared-scale-view-wedge-known-exact"
        );
        Real::exact_rational_signed_product_sum_known_exact(
            [true, false],
            [
                [self.components[0], rhs.components[1]],
                [self.components[1], rhs.components[0]],
            ],
        )
    }
}

impl<'a> VectorSharedScaleView<'a, 3> {
    /// Returns the 3D cross product as an ordinary [`Vector3`].
    ///
    /// Each component is a two-term determinant, so this method uses the
    /// retained exact-rational certificate to call the known-exact fused
    /// product-sum reducer for each lane. The result is not wrapped in
    /// [`SharedScaleVec`] because reduced output coordinates may lose a common
    /// reduced denominator after cancellation or zero components. This keeps
    /// the current abstraction honest while preserving exact object structure
    /// for arithmetic-package selection. Short determinant reductions delay
    /// normalization across each signed sum.
    pub fn cross(self, rhs: Self) -> Vector3 {
        crate::trace_dispatch!(
            "hyperlattice_vector",
            "method",
            "shared-scale-view-cross-known-exact"
        );
        let determinant = |a: &Real, b: &Real, c: &Real, d: &Real| {
            Real::exact_rational_signed_product_sum_known_exact([true, false], [[a, b], [c, d]])
        };
        Vector3::new([
            determinant(
                self.components[1],
                rhs.components[2],
                self.components[2],
                rhs.components[1],
            ),
            determinant(
                self.components[2],
                rhs.components[0],
                self.components[0],
                rhs.components[2],
            ),
            determinant(
                self.components[0],
                rhs.components[1],
                self.components[1],
                rhs.components[0],
            ),
        ])
    }
}

/// Owned vector coordinates certified to share one exact rational scale.
///
/// `SharedScaleVec` is the first owning common-scale carrier in
/// `hyperlattice`. It stores ordinary [`Real`] coordinates and cached
/// storage-free exact facts, rather than exposing rational numerators or the
/// common denominator. That keeps scalar representation and reduction in
/// `hyperreal`, while letting matrix, predicate, and triangulation code retain
/// object structure across API boundaries.
///
/// Coordinates and the retained packet are private; returned fact copies may be
/// edited without changing this owner. Clone follows native Real sharing, and
/// derived PartialEq compares stored structure/facts, not arbitrary value equality.
/// Empty and oversized arrays are declined. The support masks have 128 lanes.
#[derive(Clone, Debug, PartialEq)]
pub struct SharedScaleVec<const N: usize> {
    /// Owned original coordinates, with no mutable accessor that could invalidate the retained facts.
    components: [Real; N],
    /// Retained common-scale and sparse-support fact packet.
    ///
    /// The exact-set summary lives only in this packet; facts and borrowed views
    /// reuse it without reclassifying the stored coordinates.
    facts: VectorSharedScaleFacts<N>,
}

impl<const N: usize> SharedScaleVec<N> {
    /// Attempts to construct an owned shared-scale vector.
    ///
    /// This returns `None` unless every coordinate is an exact rational and all
    /// reduced denominators match. The object is a semantic carrier for future
    /// common-denominator kernels; it deliberately does not expose the shared
    /// denominator.
    ///
    /// More than 128 coordinates return None before scanning because the
    /// scheduling packet stores one bit per coordinate in a u128.
    /// No rescaling or least-common-denominator conversion is performed.
    pub fn from_components(components: [Real; N]) -> Option<Self> {
        crate::trace_dispatch!(
            "hyperlattice_vector",
            "constructor",
            "shared-scale-vec-from-components"
        );
        crate::kernels::coordinate_mask::<N>()?;
        let exact = crate::kernels::exact_real_set_facts(components.iter());
        if !exact.has_shared_denominator_schedule() {
            return None;
        }
        let refs = from_fn(|index| &components[index]);
        let facts = vector_shared_scale_facts(exact, refs);
        Some(Self { components, facts })
    }

    /// Returns the owned coordinates by reference.
    pub fn components(&self) -> &[Real; N] {
        &self.components
    }

    /// Consumes the object and returns the owned coordinates.
    pub fn into_components(self) -> [Real; N] {
        self.components
    }

    /// Returns a borrowed shared-scale view over the owned coordinates.
    ///
    /// The view reuses the retained exact-set summary and masks without
    /// rescanning the coordinates.
    pub fn as_view(&self) -> VectorSharedScaleView<'_, N> {
        VectorSharedScaleView {
            components: from_fn(|index| &self.components[index]),
            exact: self.facts.exact,
            known_zero_mask: self.facts.known_zero_mask,
            known_nonzero_mask: self.facts.known_nonzero_mask,
            unknown_zero_mask: self.facts.unknown_zero_mask,
        }
    }

    /// Returns the number of coordinates.
    pub const fn len(&self) -> usize {
        N
    }

    /// Returns whether this vector contains no coordinates.
    ///
    /// Successfully constructed shared-scale views/owners are nonempty; this generic query tests only N.
    pub const fn is_empty(&self) -> bool {
        N == 0
    }

    /// Returns the cached common-scale fact packet for this owned vector.
    ///
    /// The packet is collected once at construction and then reused by borrowed
    /// views, sparse dispatch, and exact algebra helpers. Missing facts remain
    /// only missed optimizations; topological predicates must still be decided
    /// in `hyperlimit`.
    pub fn facts(&self) -> VectorSharedScaleFacts<N> {
        self.facts
    }

    /// Count coordinates known to be exactly zero.
    ///
    /// This forwards the borrowed view's mask-derived count without exposing
    /// the mask layout. Keeping count queries stable gives callers a cheap
    /// sparse-kernel dispatch signal while preserving the common-scale storage
    /// boundary.
    pub fn known_zero_count(&self) -> u32 {
        self.facts.known_zero_count()
    }

    /// Count coordinates known to be nonzero.
    pub fn known_nonzero_count(&self) -> u32 {
        self.facts.known_nonzero_count()
    }

    /// Count coordinates whose zero status is unknown.
    pub fn unknown_zero_count(&self) -> u32 {
        self.facts.unknown_zero_count()
    }

    /// Returns the dot product with another owned shared-scale vector.
    ///
    /// The owned vectors retain their common-scale certificate across
    /// lifetimes. This method consumes that certificate through borrowed views
    /// and uses the known-exact scalar product-sum path without exposing
    /// numerators or denominators.
    pub fn dot(&self, rhs: &Self) -> Real {
        self.as_view().dot(rhs.as_view())
    }

    /// Returns the squared Euclidean norm using the retained exact certificate.
    pub fn squared_norm(&self) -> Real {
        self.as_view().squared_norm()
    }
}

impl SharedScaleVec<2> {
    /// Returns the 2D exterior product with another owned shared-scale vector.
    ///
    /// The result is an exact algebraic scalar expression. Topological
    /// orientation decisions remain in `hyperlimit`; this method only preserves
    /// and consumes the common-scale arithmetic certificate.
    pub fn wedge(&self, rhs: &Self) -> Real {
        self.as_view().wedge(rhs.as_view())
    }
}

impl SharedScaleVec<3> {
    /// Returns the 3D cross product with another owned shared-scale vector.
    ///
    /// The result is an ordinary [`Vector3`] because reduction may erase the
    /// common-scale shape in some lanes. Use [`Vector3::into_shared_scale`] if
    /// the caller wants to recover that certificate opportunistically.
    pub fn cross(&self, rhs: &Self) -> Vector3 {
        self.as_view().cross(rhs.as_view())
    }
}

/// Scan lanes in order and partition their current scalar zero_status into zero, nonzero and unknown masks.
///
/// Requires N<=128 so each lane fits in u128. No separate size check or refinement
/// is added; an oversized shift can panic. Unknown lanes are retained as unknown.
#[inline]
fn vector_zero_status_masks<const N: usize>(components: [&Real; N]) -> (u128, u128, u128) {
    let mut known_zero_mask = 0_u128;
    let mut known_nonzero_mask = 0_u128;
    let mut unknown_zero_mask = 0_u128;
    for (index, component) in components.into_iter().enumerate() {
        let bit = 1_u128 << index;
        match component.zero_status() {
            ZeroKnowledge::Zero => known_zero_mask |= bit,
            ZeroKnowledge::NonZero => known_nonzero_mask |= bit,
            ZeroKnowledge::Unknown => unknown_zero_mask |= bit,
        }
    }
    (known_zero_mask, known_nonzero_mask, unknown_zero_mask)
}

/// Pair the supplied exact-set summary with a fresh ordered zero-status mask scan.
///
/// The caller must supply exact facts for these same coordinates and N<=128;
/// this helper does not check that correspondence or rebuild the exact-set facts.
#[inline]
fn vector_shared_scale_facts<const N: usize>(
    exact: RealExactSetFacts,
    components: [&Real; N],
) -> VectorSharedScaleFacts<N> {
    let (known_zero_mask, known_nonzero_mask, unknown_zero_mask) =
        vector_zero_status_masks(components);
    VectorSharedScaleFacts {
        exact,
        known_zero_mask,
        known_nonzero_mask,
        unknown_zero_mask,
    }
}

/// Scan lanes in order for definitely_one and set their bits; N<=128 is required, and missing structural proof leaves the bit clear.
#[inline]
fn vector_one_mask<const N: usize>(components: [&Real; N]) -> u128 {
    let mut mask = 0_u128;
    for (index, component) in components.into_iter().enumerate() {
        if component.definitely_one() {
            mask |= 1_u128 << index;
        }
    }
    mask
}

/// Return the trailing-zero count for a mask containing exactly one bit; a debug assertion checks that precondition, without a release-mode typed failure.
#[inline]
fn single_bit_index(mask: u128) -> usize {
    debug_assert_eq!(mask.count_ones(), 1);
    mask.trailing_zeros() as usize
}

/// Query x then y for scalar zero/one/minus-one status and recognize the four signed unit axes; all other or unresolved combinations return None.
#[inline]
fn signed_axis2_from_components(values: &[Real; 2]) -> Option<SignedAxis2> {
    // The combined signed-unit query is scalar-owned, so the vector layer can
    // carry a signed-axis certificate without depending on rational storage.
    // Retain cheap shape before expanding into algebra, but leave predicate
    // decisions to `hyperlimit`.
    match (
        values[0].zero_one_or_minus_one(),
        values[1].zero_one_or_minus_one(),
    ) {
        (ZeroOneMinusOneStatus::One, ZeroOneMinusOneStatus::Zero) => Some(SignedAxis2::PosX),
        (ZeroOneMinusOneStatus::MinusOne, ZeroOneMinusOneStatus::Zero) => Some(SignedAxis2::NegX),
        (ZeroOneMinusOneStatus::Zero, ZeroOneMinusOneStatus::One) => Some(SignedAxis2::PosY),
        (ZeroOneMinusOneStatus::Zero, ZeroOneMinusOneStatus::MinusOne) => Some(SignedAxis2::NegY),
        _ => None,
    }
}

/// Union detailed scalar dependency-family masks in coordinate order, starting from NONE; this is a family summary, not an expression graph or equality proof.
fn vector_symbolic_dependency_mask<const N: usize>(values: [&Real; N]) -> SymbolicDependencyMask {
    values
        .into_iter()
        .fold(SymbolicDependencyMask::NONE, |mask, value| {
            mask.union(value.detailed_facts().symbolic.dependencies)
        })
}

/// Cheap structural facts known for a [`Vector2`].
///
/// This is a snapshot from the query, not a live view of a mutable Vector2.
/// Public fields can be changed or constructed inconsistently; methods trust them
/// and do not revalidate their relation to any vector. Re-query after mutation.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Vector2Facts {
    /// Zero status for `[x, y]` components.
    pub component_zero: [ZeroKnowledge; 2],
    /// Exact-rational representation facts for the coordinate set.
    ///
    /// This gives predicate, triangulation, and transform callers a stable way
    /// to select dyadic or shared-denominator exact kernels without peeking
    /// into `hyperreal::Rational` internals. It is structural metadata only;
    /// topological decisions still belong in `hyperlimit`.
    pub exact: RealExactSetFacts,
    /// Union of scalar symbolic dependency families across all components.
    ///
    /// This summary lets transform, predicate-preparation, and future solver
    /// code schedule constant-family or opaque-expression paths without
    /// inspecting `Real` internals. It is deliberately a dependency-family
    /// certificate, not a CAS expression graph. Expression structure remains
    /// separate from geometric decisions.
    pub symbolic_dependencies: SymbolicDependencyMask,
    /// Axis occupied by a known nonzero component when the other component is
    /// known zero.
    pub known_axis: Option<Axis2>,
    /// Signed unit axis when one component is exactly `1` or `-1` and the other
    /// component is exactly zero.
    ///
    /// This is a conservative structural certificate only. It is useful for
    /// sparse and signed-permutation schedules, but orientation and incidence
    /// decisions still belong in `hyperlimit`.
    pub known_signed_axis: Option<SignedAxis2>,
    /// Whether both components are known zero.
    pub known_zero: bool,
}

impl Vector2Facts {
    /// Return the zero status for one component.
    pub fn component_zero(self, axis: Axis2) -> ZeroKnowledge {
        self.component_zero[axis.index()]
    }

    /// Return a bit mask of components known to be exactly zero.
    ///
    /// Bit 0 is x and bit 1 is y. This is structural metadata for choosing
    /// sparse exact kernels; it is not a geometric degeneracy predicate by
    /// itself.
    pub fn known_zero_mask(self) -> u8 {
        let mut mask = 0;
        if matches!(self.component_zero[0], ZeroKnowledge::Zero) {
            mask |= Axis2::X.bit();
        }
        if matches!(self.component_zero[1], ZeroKnowledge::Zero) {
            mask |= Axis2::Y.bit();
        }
        mask
    }

    /// Return a bit mask of components known to be nonzero.
    ///
    /// Carrying this mask lets callers avoid repeated scalar fact probes when
    /// choosing sparse product-sum or axis-aligned exact paths. The caller must
    /// still route sidedness and incidence decisions through `hyperlimit`.
    pub fn known_nonzero_mask(self) -> u8 {
        let mut mask = 0;
        if matches!(self.component_zero[0], ZeroKnowledge::NonZero) {
            mask |= Axis2::X.bit();
        }
        if matches!(self.component_zero[1], ZeroKnowledge::NonZero) {
            mask |= Axis2::Y.bit();
        }
        mask
    }

    /// Return a bit mask of components whose zero status is unknown.
    pub fn unknown_zero_mask(self) -> u8 {
        let mut mask = 0;
        if matches!(self.component_zero[0], ZeroKnowledge::Unknown) {
            mask |= Axis2::X.bit();
        }
        if matches!(self.component_zero[1], ZeroKnowledge::Unknown) {
            mask |= Axis2::Y.bit();
        }
        mask
    }

    /// Returns whether any component has unknown zero status.
    pub fn has_unknown_zero(self) -> bool {
        self.unknown_zero_mask() != 0
    }

    /// Count components known to be exactly zero.
    pub fn known_zero_count(self) -> u32 {
        self.known_zero_mask().count_ones()
    }

    /// Count components known to be nonzero.
    pub fn known_nonzero_count(self) -> u32 {
        self.known_nonzero_mask().count_ones()
    }

    /// Count components with unknown zero status.
    ///
    /// Structural-dispatch note: count helpers keep higher crates from
    /// reinterpreting the mask layout. This lets later `hyperlattice` versions
    /// grow richer vector facts while callers still select sparse exact
    /// product-sum paths from stable public metadata.
    pub fn unknown_zero_count(self) -> u32 {
        self.unknown_zero_mask().count_ones()
    }

    /// Return the zero status of the squared Euclidean norm.
    ///
    /// This is a structural certificate about `x*x + y*y`, not the norm value
    /// itself. If any coordinate is known nonzero, the squared norm is known
    /// nonzero over the exact ordered `Real` field; if all coordinates are
    /// known zero it is zero; otherwise it remains unknown. Carrying this fact
    /// at the vector boundary follows the object-structure-first exact
    /// computation model and lets normalization or distance code reject
    /// zero/unknown cases before building a product-sum.
    pub fn squared_norm_zero_status(self) -> ZeroKnowledge {
        squared_norm_zero_status_from_counts(self.known_nonzero_count(), self.unknown_zero_count())
    }

    /// Returns whether this vector is a certified signed unit axis.
    pub fn is_signed_unit_axis(self) -> bool {
        self.known_signed_axis.is_some()
    }
}

/// Cheap structural facts known for a [`Vector3`].
///
/// The masks are conservative object metadata for exact-kernel dispatch. They
/// intentionally do not decide collinearity, orientation, incidence, or
/// containment; those combinatorial questions belong in `hyperlimit`. Carrying
/// the masks at the vector boundary preserves object structure before scalar
/// expansion and supports sparse exact-kernel scheduling.
///
/// This is a snapshot, not a mutation-tracked proof. Public fields can be made
/// inconsistent; methods trust the retained masks, including bits outside the
/// three coordinate lanes. Re-query the vector after changing its coordinates.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Vector3Facts {
    /// Zero status for `[x, y, z]` components.
    pub component_zero: [ZeroKnowledge; 3],
    /// Exact-rational representation facts for the coordinate set.
    pub exact: RealExactSetFacts,
    /// Union of scalar symbolic dependency families across all components.
    ///
    /// This is structural metadata for algorithm selection only. Incidence,
    /// orientation, and containment still belong in `hyperlimit`.
    pub symbolic_dependencies: SymbolicDependencyMask,
    /// Bit mask of components known to be exactly zero.
    pub known_zero_mask: u8,
    /// Bit mask of components known to be nonzero.
    pub known_nonzero_mask: u8,
    /// Bit mask of components whose zero status is unknown.
    pub unknown_zero_mask: u8,
    /// Bit mask of components known to be exactly one.
    pub one_mask: u8,
    /// Component index of a known one-hot vector, when exactly one component is
    /// nonzero and all other components are known zero.
    pub known_axis_index: Option<usize>,
    /// Whether all components are known zero.
    pub known_zero: bool,
}

impl Vector3Facts {
    /// Count components known to be exactly zero.
    pub fn known_zero_count(self) -> u32 {
        self.known_zero_mask.count_ones()
    }

    /// Count components known to be nonzero.
    pub fn known_nonzero_count(self) -> u32 {
        self.known_nonzero_mask.count_ones()
    }

    /// Count components with unknown zero status.
    pub fn unknown_zero_count(self) -> u32 {
        self.unknown_zero_mask.count_ones()
    }

    /// Return the zero status of the squared Euclidean norm.
    ///
    /// This structural certificate lets callers avoid constructing a self-dot
    /// expression just to discover definite zero or definite nonzero norm
    /// status. It is conservative metadata only; exact distance comparisons
    /// still belong in predicate code.
    pub fn squared_norm_zero_status(self) -> ZeroKnowledge {
        squared_norm_zero_status_from_counts(self.known_nonzero_count(), self.unknown_zero_count())
    }
}

/// Cheap structural facts known for a [`Vector4`].
///
/// In addition to sparse masks, this carries the homogeneous point/direction
/// classification used by projective transform pipelines. The classification is
/// exact structural metadata only: `w = 0` is a direction, `w = 1` is a point,
/// and every other or unknown weight remains [`Vector4HomogeneousKind::Unknown`]
/// so generic projective algebra is preserved.
///
/// This is a snapshot, not a mutation-tracked proof. Public fields can be made
/// inconsistent; methods trust the retained masks, including bits outside the
/// four coordinate lanes. Re-query after coordinate mutation. Direction here
/// includes the all-zero tuple and is not projective validity certification.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Vector4Facts {
    /// Zero status for `[x, y, z, w]` components.
    pub component_zero: [ZeroKnowledge; 4],
    /// Exact-rational representation facts for the coordinate set.
    pub exact: RealExactSetFacts,
    /// Union of scalar symbolic dependency families across all components.
    ///
    /// Homogeneous transform pipelines can use this to keep symbolic constants
    /// and opaque computable lanes visible at the vector-object boundary
    /// without exposing scalar representation details.
    pub symbolic_dependencies: SymbolicDependencyMask,
    /// Bit mask of components known to be exactly zero.
    pub known_zero_mask: u8,
    /// Bit mask of components known to be nonzero.
    pub known_nonzero_mask: u8,
    /// Bit mask of components whose zero status is unknown.
    pub unknown_zero_mask: u8,
    /// Bit mask of components known to be exactly one.
    pub one_mask: u8,
    /// Component index of a known one-hot vector, when exactly one component is
    /// nonzero and all other components are known zero.
    pub known_axis_index: Option<usize>,
    /// Whether all components are known zero.
    pub known_zero: bool,
    /// Homogeneous point/direction classification for the `w` coordinate.
    pub homogeneous: Vector4HomogeneousKind,
}

impl Vector4Facts {
    /// Count components known to be exactly zero.
    pub fn known_zero_count(self) -> u32 {
        self.known_zero_mask.count_ones()
    }

    /// Count components known to be nonzero.
    pub fn known_nonzero_count(self) -> u32 {
        self.known_nonzero_mask.count_ones()
    }

    /// Count components with unknown zero status.
    pub fn unknown_zero_count(self) -> u32 {
        self.unknown_zero_mask.count_ones()
    }

    /// Return the zero status of the squared Euclidean norm.
    ///
    /// For homogeneous vectors this is still only an algebraic norm fact over
    /// the four stored components. It does not classify projective points or
    /// directions topologically.
    pub fn squared_norm_zero_status(self) -> ZeroKnowledge {
        squared_norm_zero_status_from_counts(self.known_nonzero_count(), self.unknown_zero_count())
    }
}

/// Two-dimensional vector.
///
/// The public array and IndexMut allow coordinate mutation. Clone retains native
/// scalar sharing; derived PartialEq is structural, not general value equality.
/// Constructors do not normalize or attach a topology/uncertainty receipt.
#[derive(Clone, Debug, PartialEq)]
pub struct Vector2(
    /// Components stored in `[x, y]` order.
    pub [Real; 2],
);

/// Three-dimensional vector.
///
/// The public array and IndexMut allow coordinate mutation. Clone retains native
/// scalar sharing; derived PartialEq is structural, not general value equality.
/// Constructors do not normalize or attach a topology/uncertainty receipt.
#[derive(Clone, Debug, PartialEq)]
pub struct Vector3(
    /// Components stored in `[x, y, z]` order.
    pub [Real; 3],
);

/// An exact spatial direction with Euclidean length one.
///
/// Normalization establishes the invariant by construction, even when
/// symbolic coordinates make a later squared-length test inconclusive.
/// The coordinates stay read-only. Editing a copy of the original vector
/// cannot change this direction. Equality compares scalar representations.
///
/// ```compile_fail
/// use hyperlattice::{Real, UnitVector3};
/// let mut unit = UnitVector3::x();
/// unit.as_vector()[0] = Real::zero();
/// ```
#[derive(Clone, Debug, PartialEq)]
pub struct UnitVector3(
    /// Owned unit coordinates in X, Y, Z order.
    Vector3,
);

impl UnitVector3 {
    /// Normalize a nonzero direction once for reuse in frame transport.
    ///
    /// First use [`Vector3::normalize_checked`]. Only [`Problem::UnknownZero`]
    /// retries through [`Vector3::normalize`], which can refine scalar
    /// evidence. A proved zero length gives [`Problem::DivideByZero`].
    /// Unresolved nonzeroness, exhaustion and other scalar failures
    /// propagate. There is no independent work bound or tolerance here.
    pub fn from_direction(direction: &Vector3) -> BlasResult<Self> {
        match direction.normalize_checked() {
            Err(Problem::UnknownZero) => direction.normalize(),
            result => result,
        }
        .map(Self)
    }

    /// Positive X direction with exact coordinates `(1, 0, 0)` and no norm calculation.
    pub fn x() -> Self {
        Self(Vector3::x())
    }

    /// Positive Y direction with exact coordinates `(0, 1, 0)` and no norm calculation.
    pub fn y() -> Self {
        Self(Vector3::y())
    }

    /// Positive Z direction with exact coordinates `(0, 0, 1)` and no norm calculation.
    pub fn z() -> Self {
        Self(Vector3::z())
    }

    /// Borrow the normalized coordinates for vector arithmetic without copying them.
    pub fn as_vector(&self) -> &Vector3 {
        &self.0
    }
}

/// Four-dimensional vector.
///
/// The public array and IndexMut allow coordinate mutation. All four lanes enter
/// Euclidean arithmetic even when interpreted homogeneously. Clone follows native
/// scalar sharing; PartialEq is structural. Construction does not validate a
/// nonzero projective representative or normalize its weight.
#[derive(Clone, Debug, PartialEq)]
pub struct Vector4(
    /// Components stored in `[x, y, z, w]` order.
    pub [Real; 4],
);

/// Exact structural classification of a 4D homogeneous coordinate.
///
/// This is an object fact for projective transform dispatch: `w = 0` is a
/// direction, `w = 1` is an affine point, and every other or undecidable value
/// remains unknown so generic homogeneous algebra is preserved.
///
/// Only the stored w lane is classified. Direction includes an all-zero tuple;
/// Point denotes w=1, not every finite projective representative. This enum does
/// not validate a projective point or carry a geometric predicate receipt.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Vector4HomogeneousKind {
    /// A vector lies on the implicit vector subspace in homogeneous coordinates.
    Direction,
    /// A point has unit homogeneous coordinate in projective form.
    Point,
    /// `w` is neither provably zero nor one from structural facts.
    Unknown,
}

/// Small crate-private snapshot of the w-lane classification used by matrix transform dispatch, without full vector exact-set or dependency scans.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) struct Vector4GeometricFacts {
    /// Whether this 4-vector is structurally a point, direction, or unknown.
    pub(crate) homogeneous: Vector4HomogeneousKind,
}

/// Classify only w through zero_one_or_minus_one: zero gives Direction, one gives Point, and minus one or unresolved/neither gives Unknown; the other lanes are not inspected.
#[inline]
fn vector4_geometric_facts(values: &[Real; 4]) -> Vector4GeometricFacts {
    // Homogeneous geometry kernels in exact computation benefit from keeping
    // `w`-classification as retained structure; this is the projective split
    // used throughout 3D affine pipelines and lets robust kernels specialize
    // direction and point paths before exact reductions.
    let homogeneous = match values[3].zero_one_or_minus_one() {
        ZeroOneMinusOneStatus::Zero => Vector4HomogeneousKind::Direction,
        ZeroOneMinusOneStatus::One => Vector4HomogeneousKind::Point,
        ZeroOneMinusOneStatus::MinusOne | ZeroOneMinusOneStatus::NeitherOrUnknown => {
            Vector4HomogeneousKind::Unknown
        }
    };
    Vector4GeometricFacts { homogeneous }
}

/// Infer a real sum-of-squares status from consistent counts: any known nonzero dominates, otherwise any unknown gives Unknown, otherwise Zero; count consistency is trusted.
#[inline(always)]
fn squared_norm_zero_status_from_counts(known_nonzero: u32, unknown_zero: u32) -> ZeroKnowledge {
    if known_nonzero > 0 {
        ZeroKnowledge::NonZero
    } else if unknown_zero > 0 {
        ZeroKnowledge::Unknown
    } else {
        ZeroKnowledge::Zero
    }
}

/// Scan scalar zero statuses in lane order for the sum-of-squares domain certificate.
///
/// Return immediately at the first known nonzero, even after an earlier unknown.
/// If no nonzero is found, report Unknown if any lane was unknown, else Zero.
/// Does not construct products, full structural_facts, or start sign refinement.
#[inline]
fn squared_norm_zero_status<const N: usize>(values: &[Real; N]) -> ZeroKnowledge {
    // In an ordered real field, a sum of squares is nonzero exactly when at
    // least one component is nonzero. Checked normalization only needs that
    // certificate, so avoid constructing the vector's broader structural
    // facts (exact-set summaries, dependency masks, and geometric metadata).
    // A known nonzero component also decides the result immediately, even if
    // an earlier component's zero status was unknown.
    let mut unknown_zero = false;
    for value in values {
        match value.zero_status() {
            ZeroKnowledge::NonZero => {
                crate::trace_dispatch!(
                    "hyperlattice_vector",
                    "norm-certificate",
                    "component-nonzero"
                );
                return ZeroKnowledge::NonZero;
            }
            ZeroKnowledge::Unknown => unknown_zero = true,
            ZeroKnowledge::Zero => {}
        }
    }

    if unknown_zero {
        crate::trace_dispatch!(
            "hyperlattice_vector",
            "norm-certificate",
            "component-unknown"
        );
        ZeroKnowledge::Unknown
    } else {
        crate::trace_dispatch!(
            "hyperlattice_vector",
            "norm-certificate",
            "all-components-zero"
        );
        ZeroKnowledge::Zero
    }
}

/// Map Zero to DivideByZero, Unknown to UnknownZero, and NonZero to success without arithmetic or refinement; used before checked normalization builds its norm.
#[inline(always)]
fn require_known_nonzero_status(status: ZeroKnowledge) -> BlasResult<()> {
    match status {
        ZeroKnowledge::Zero => {
            crate::trace_dispatch!("hyperlattice_vector", "norm-facts", "checked-zero-rejected");
            Err(Problem::DivideByZero)
        }
        ZeroKnowledge::NonZero => {
            crate::trace_dispatch!("hyperlattice_vector", "norm-facts", "checked-nonzero");
            Ok(())
        }
        ZeroKnowledge::Unknown => {
            crate::trace_dispatch!(
                "hyperlattice_vector",
                "norm-facts",
                "checked-unknown-rejected"
            );
            Err(Problem::UnknownZero)
        }
    }
}

/// Dimension-specific self-dot dispatch, retaining shared operand identity and scalar-owned reduction for 2D/3D/4D norms.
trait VectorSelfDot {
    /// Construct the exact sum of coordinate squares, preserving a dimension-specific scalar expression shape.
    fn self_dot(values: &Self) -> Real;
}

impl VectorSelfDot for [Real; 2] {
    /// Use a two-term positive signed product sum for x²+y² with each coordinate reference shared by both factors.
    #[inline]
    fn self_dot(values: &Self) -> Real {
        Real::signed_product_sum2(
            [true, true],
            [[&values[0], &values[0]], [&values[1], &values[1]]],
        )
    }
}

impl VectorSelfDot for [Real; 3] {
    /// Delegate x²+y²+z² to Real::dot3_same so the scalar owner can reuse self-dot facts and reduction.
    #[inline]
    fn self_dot(values: &Self) -> Real {
        Real::dot3_same([&values[0], &values[1], &values[2]])
    }
}

impl VectorSelfDot for [Real; 4] {
    /// Delegate the four-lane sum of squares to Real::dot4_same, preserving shared operand identity.
    #[inline]
    fn self_dot(values: &Self) -> Real {
        Real::dot4_same([&values[0], &values[1], &values[2], &values[3]])
    }
}

/// Map an owned left array against borrowed right coordinates in lane order.
///
/// The common const length proves that right.next cannot run out; expect checks
/// that internal invariant. The supplied FnMut determines the scalar operation.
fn map_array_ref<const N: usize, F>(left: [Real; N], right: &[Real; N], mut op: F) -> [Real; N]
where
    F: FnMut(Real, &Real) -> Real,
{
    let mut right = right.iter();
    left.map(|lhs| op(lhs, right.next().expect("arrays have equal length")))
}

/// Borrowed array negation dispatch for the three vector widths, keeping scalar negation on references.
trait VectorNegRefs: Sized {
    /// Negate each borrowed coordinate in array order and return an owned array; native scalar sharing follows borrowed negation.
    fn neg_refs(&self) -> Self;
}

/// Owned array negation dispatch for the three vector widths, moving each component into scalar negation.
trait VectorNegOwned: Sized {
    /// Destructure the owned array and negate each coordinate in lane order without cloning the array.
    fn neg_owned(self) -> Self;
}

impl VectorNegOwned for [Real; 2] {
    /// Destructure the owned array and negate each coordinate in lane order without cloning the array.
    #[inline]
    fn neg_owned(self) -> Self {
        let [x, y] = self;
        [-x, -y]
    }
}

impl VectorNegOwned for [Real; 3] {
    /// Destructure the owned array and negate each coordinate in lane order without cloning the array.
    #[inline]
    fn neg_owned(self) -> Self {
        let [x, y, z] = self;
        [-x, -y, -z]
    }
}

impl VectorNegOwned for [Real; 4] {
    /// Destructure the owned array and negate each coordinate in lane order without cloning the array.
    #[inline]
    fn neg_owned(self) -> Self {
        let [x, y, z, w] = self;
        [-x, -y, -z, -w]
    }
}

impl VectorNegRefs for [Real; 2] {
    /// Negate each borrowed coordinate in array order and return an owned array; native scalar sharing follows borrowed negation.
    #[inline]
    fn neg_refs(&self) -> Self {
        [-&self[0], -&self[1]]
    }
}

impl VectorNegRefs for [Real; 3] {
    /// Negate each borrowed coordinate in array order and return an owned array; native scalar sharing follows borrowed negation.
    #[inline]
    fn neg_refs(&self) -> Self {
        [-&self[0], -&self[1], -&self[2]]
    }
}

impl VectorNegRefs for [Real; 4] {
    /// Negate each borrowed coordinate in array order and return an owned array; native scalar sharing follows borrowed negation.
    #[inline]
    fn neg_refs(&self) -> Self {
        [-&self[0], -&self[1], -&self[2], -&self[3]]
    }
}

/// Generate the shared API and owned/borrowed operator implementations for Vector2/3/4.
///
/// Expansions preserve per-width norm/negation kernels, scalar ingress/export,
/// cooperative abort paths and ownership-specific arithmetic schedules. Output
/// arrays remain native Real values; this macro adds no predicate policy or receipt.
macro_rules! impl_vector {
    ($name:ident, $n:expr) => {
        impl $name {
            /// Constructs a vector from its component array.
            ///
            /// Coordinates are stored directly; no normalization, geometric validation or predicate receipt is added.
            pub fn new(values: [Real; $n]) -> Self {
                crate::trace_dispatch!("hyperlattice_vector", "constructor", "new");
                Self(values)
            }

            /// Lifts a finite `f64` component array into a hyperreal-backed vector.
            ///
            /// This is the explicit primitive boundary for downstream crates
            /// that still receive renderer, file-format, physics, or FFI
            /// coordinates as `f64`. Keeping the checked lift in `hyperlattice`
            /// lets geometry crates compose with the vector type directly
            /// instead of reimplementing scalar promotion. This follows the
            /// exact-geometric-computation boundary discipline: finite
            /// coordinates may enter at APIs, but topology-sensitive algebra is
            /// then carried by exact-aware geometric objects.
            ///
            /// Finite values enter as their exact binary rationals: 0.1_f64 is not 1/10.
            /// Use an exact Rational ratio when that decimal value is intended. NaN/infinity
            /// produce native Problem errors. The array map attempts every lane in order
            /// before collection returns its first error; no vector is published on failure.
            pub fn try_from_f64_array(values: [f64; $n]) -> BlasResult<Self> {
                crate::trace_dispatch!("hyperlattice_vector", "constructor", "from-f64-array");
                Ok(Self(
                    values
                        .map(Real::try_from)
                        .into_iter()
                        .collect::<Result<Vec<_>, _>>()?
                        .try_into()
                        .expect("mapped array length is fixed"),
                ))
            }

            /// Lifts a finite `f32` component array into a hyperreal-backed vector.
            ///
            /// Each finite value becomes its exact binary rational; NaN/infinity give native
            /// Problem errors. All lanes are converted before the first collected error is
            /// returned. No decimal rounding or approximate authoritative coordinate is used.
            pub fn try_from_f32_array(values: [f32; $n]) -> BlasResult<Self> {
                crate::trace_dispatch!("hyperlattice_vector", "constructor", "from-f32-array");
                Ok(Self(
                    values
                        .map(Real::try_from)
                        .into_iter()
                        .collect::<Result<Vec<_>, _>>()?
                        .try_into()
                        .expect("mapped array length is fixed"),
                ))
            }

            /// Lossily exports this vector to finite `f64` components.
            ///
            /// Returns `None` if any component cannot be represented as a
            /// finite primitive value. This makes mesh, renderer, and
            /// serialization boundaries explicit while keeping native vector
            /// ownership in hyperreal coordinates.
            ///
            /// Scan lanes in order and stop at the first missing or nonfinite conversion.
            /// Rounding, cancellation and conversion limits are delegated to Real; Some does
            /// not guarantee an exact round trip, a topology bound, or source fidelity.
            pub fn to_f64_array_lossy(&self) -> Option<[f64; $n]> {
                crate::trace_dispatch!("hyperlattice_vector", "export", "to-f64-array-lossy");
                let mut out = [0.0_f64; $n];
                for i in 0..$n {
                    out[i] = self.0[i].to_f64_lossy().filter(|value| value.is_finite())?;
                }
                Some(out)
            }

            /// Lossily exports this vector to finite `f32` components.
            ///
            /// Scan lanes in order and stop at a missing/nonfinite conversion. Real owns
            /// rounding and conversion limits; finite output alone supplies no exact-value,
            /// topology or source-fidelity guarantee.
            pub fn to_f32_array_lossy(&self) -> Option<[f32; $n]> {
                crate::trace_dispatch!("hyperlattice_vector", "export", "to-f32-array-lossy");
                let mut out = [0.0_f32; $n];
                for i in 0..$n {
                    out[i] = self.0[i].to_f32_lossy().filter(|value| value.is_finite())?;
                }
                Some(out)
            }

            /// Returns the zero vector.
            pub fn zero() -> Self {
                crate::trace_dispatch!("hyperlattice_vector", "constructor", "zero");
                Self(from_fn(|_| Real::zero()))
            }

            /// Returns the zero vector.
            pub fn zeros() -> Self {
                Self::zero()
            }

            /// Construct the squared Euclidean norm through the self-dot kernel, then take its nonnegative scalar square root; native construction/refinement errors propagate.
            pub fn magnitude(&self) -> BlasResult<Real> {
                crate::trace_dispatch!("hyperlattice_vector", "method", "magnitude");
                self.magnitude_squared_fast().sqrt()
            }

            /// Return magnitude by unwrapping its scalar result.
            ///
            /// The mathematical norm exists for real coordinates, but this convenience method
            /// panics if magnitude returns a Problem. Use magnitude to retain that failure;
            /// this method supplies neither a resource bound nor an uncertainty receipt.
            pub fn norm(&self) -> Real {
                self.magnitude()
                    .expect("hyperlattice vector norm should be defined for exact coordinates")
            }

            /// Returns the squared Euclidean norm.
            pub fn norm_squared(&self) -> Real {
                self.magnitude_squared_fast()
            }

            /// Build an abort-aware self-dot, attach the flag to that result, then take its square root.
            ///
            /// The final attachment occurs even if the flag was clear when dot_with_abort
            /// sampled it. Native scalar shortcuts and cooperative cancellation still govern
            /// which later work consults the flag; there is no preemptive deadline.
            pub fn magnitude_with_abort(&self, signal: &AbortSignal) -> BlasResult<Real> {
                crate::trace_dispatch!("hyperlattice_vector", "method", "magnitude-with-abort");
                with_abort(self.dot_with_abort(self, signal), signal).sqrt()
            }

            /// Route the stored array through its dimension-specific self-dot kernel, retaining shared operand identity and avoiding the broader structural-fact scan.
            #[inline]
            fn magnitude_squared_fast(&self) -> Real {
                // Magnitude is a self-dot, so each structural zero fact is
                // shared by both multiplicands. Use the dedicated self-dot
                // kernels to avoid redundant fact probes while keeping dense
                // inputs on the Real dot hook; that preserves hyperreal's
                // deferred exact-rational reduction strategy.
                <[Real; $n] as VectorSelfDot>::self_dot(&self.0)
            }

            /// Return the exact vector divided by its Euclidean magnitude, preserving native scalar failures.
            ///
            /// If all coordinates expose exact rational references and at least one is not
            /// dyadic, use the scalar common-denominator normalization kernel. This does not
            /// require already equal reduced denominators. Otherwise build magnitude, invert
            /// it once, then multiply each borrowed component by that inverse. Zero fails at
            /// the scalar domain boundary; no checked structural-nonzero gate is added here.
            pub fn normalize(&self) -> BlasResult<Self> {
                crate::trace_dispatch!("hyperlattice_vector", "method", "normalize");
                if self
                    .0
                    .iter()
                    .all(|value| value.exact_rational_ref().is_some())
                    && self.0.iter().any(|value| !value.is_exact_dyadic_rational())
                {
                    crate::trace_dispatch!(
                        "hyperlattice_vector",
                        "normalize",
                        "exact-rational-common-scale"
                    );
                    let values = from_fn(|index| &self.0[index]);
                    return Real::exact_rational_normalize_known_exact(values).map(Self);
                }
                let mag = self.magnitude()?;
                let inv_mag = mag.inverse()?;
                // Keep the borrowed `Mul` form here. A `mul_cached` prototype
                // reused the reciprocal magnitude like matrix inverse scaling,
                // but Criterion regressed hyperreal and hyperreal-rational
                // normalize rows. For 3/4 component vectors,
                // preserving the Real kernel's direct borrowed multiply is cheaper
                // than forcing the matrix shared-scale path.
                Ok(Self(from_fn(|i| &self.0[i] * &inv_mag)))
            }

            /// Require a structural nonzero squared norm before constructing the unit vector.
            ///
            /// The ordered zero-status scan returns at the first known nonzero; all zero gives
            /// DivideByZero and unresolved-only input gives UnknownZero without refinement.
            /// Then use the same exact-rational/non-dyadic specialization as normalize, or a
            /// self-dot, square root, shared inverse and direct borrowed lane multiplications.
            /// Subsequent scalar errors propagate; checked does not add a policy receipt.
            pub fn normalize_checked(&self) -> BlasResult<Self> {
                crate::trace_dispatch!("hyperlattice_vector", "method", "normalize-checked");
                let norm_status = squared_norm_zero_status(&self.0);
                require_known_nonzero_status(norm_status)?;
                if self
                    .0
                    .iter()
                    .all(|value| value.exact_rational_ref().is_some())
                    && self.0.iter().any(|value| !value.is_exact_dyadic_rational())
                {
                    crate::trace_dispatch!(
                        "hyperlattice_vector",
                        "normalize-checked",
                        "exact-rational-common-scale"
                    );
                    let values = from_fn(|index| &self.0[index]);
                    return Real::exact_rational_normalize_known_exact(values).map(Self);
                }
                let mag_squared = self.magnitude_squared_fast();
                let mag = mag_squared.sqrt()?;
                let inv_mag = mag.inverse()?;
                // See `normalize`: direct borrowed multiply benchmarks faster
                // than forcing the matrix shared-scale helper for vectors.
                Ok(Self(from_fn(|i| &self.0[i] * &inv_mag)))
            }

            /// Apply the checked structural norm gate, then build and attach an abort-aware self-dot before square root and inversion.
            ///
            /// This path does not use normalize_checked's rational denominator-clearing
            /// specialization. It multiplies the original coordinates by the shared inverse;
            /// cooperative cancellation and later scalar failures remain native responsibilities.
            pub fn normalize_checked_with_abort(&self, signal: &AbortSignal) -> BlasResult<Self> {
                crate::trace_dispatch!(
                    "hyperlattice_vector",
                    "method",
                    "normalize-checked-with-abort"
                );
                let norm_status = squared_norm_zero_status(&self.0);
                require_known_nonzero_status(norm_status)?;
                let mag_squared = with_abort(self.dot_with_abort(self, signal), signal);
                let mag = mag_squared.sqrt()?;
                let inv_mag = mag.inverse()?;
                // See `normalize`: direct borrowed multiply keeps this vector
                // path faster after abort-aware magnitude construction.
                Ok(Self(from_fn(|i| &self.0[i] * &inv_mag)))
            }

            /// Form self+t*(to-self) with native vector arithmetic; t is not restricted to the unit interval, so extrapolation is allowed.
            pub fn lerp(&self, to: &Self, t: &Real) -> Self {
                crate::trace_dispatch!("hyperlattice_vector", "method", "lerp");
                self.clone() + ((to - self) * t)
            }

            /// Form self+distance*direction; direction is not normalized, so distance is a multiplier rather than necessarily a Euclidean travel length.
            pub fn step(&self, direction: &Self, distance: &Real) -> Self {
                crate::trace_dispatch!("hyperlattice_vector", "method", "step");
                self.clone() + direction.clone() * distance
            }

            /// Sum a nonempty slice left-to-right from zero and divide by its length.
            ///
            /// Return None for empty input, a length that cannot convert to u64, or a scalar
            /// division failure. Those reasons are collapsed by Option. No streaming/work cap
            /// or compensated approximation is introduced; components remain native Real.
            pub fn mean(values: &[Self]) -> Option<Self> {
                crate::trace_dispatch!("hyperlattice_vector", "method", "mean");
                if values.is_empty() {
                    return None;
                }
                let sum = values
                    .iter()
                    .cloned()
                    .fold(Self::zero(), |acc, value| acc + value);
                let count = Real::from(u64::try_from(values.len()).ok()?);
                (sum / count).ok()
            }

            /// Accumulate value*weight left-to-right from zero for equally sized, nonempty slices.
            ///
            /// Return None for mismatched lengths or empty input. Weights need not be positive
            /// or sum to one; no division/normalization is performed. The result is an exact
            /// native expression, with no added work bound or predicate receipt.
            pub fn weighted_sum(values: &[Self], weights: &[Real]) -> Option<Self> {
                crate::trace_dispatch!("hyperlattice_vector", "method", "weighted-sum");
                if values.len() != weights.len() || values.is_empty() {
                    return None;
                }
                Some(
                    values
                        .iter()
                        .cloned()
                        .zip(weights.iter())
                        .fold(Self::zero(), |acc, (value, weight)| acc + value * weight),
                )
            }

            /// Reject Zero/Unknown divisor status as DivideByZero/UnknownZero before one native inverse.
            ///
            /// Consume the vector and scale lanes in order. Vector3 uses direct borrowed
            /// multiplication; Vector2/4 use mul_cached. Native inverse failures propagate;
            /// the checked guard itself starts no refinement.
            pub fn div_scalar_checked(self, rhs: Real) -> BlasResult<Self> {
                crate::trace_dispatch!("hyperlattice_vector", "method", "div-scalar-checked");
                require_known_nonzero(&rhs)?;
                let inv_rhs = rhs.inverse()?;
                if $n == 3 {
                    // Keep this vec3 path aligned with normalize: for three
                    // lanes, borrowed multiply can be cheaper than
                    // forcing the shared-scale helper used by matrices.
                    Ok(Self(self.0.map(|value| &value * &inv_rhs)))
                } else {
                    // Vec4 still benchmarks faster through the cached scalar
                    // multiply path because it amortizes the shared scale over
                    // one extra lane.
                    Ok(Self(self.0.map(|value| value.mul_cached(&inv_rhs))))
                }
            }

            /// Attach the flag to the owned divisor before the checked zero-status gate and shared inverse.
            ///
            /// Coordinates are not independently rewrapped. Scale lanes in order, using direct
            /// borrowed multiplication for Vector3 and mul_cached for Vector2/4. Zero/Unknown
            /// status and scalar failures retain their errors; cancellation stays cooperative.
            pub fn div_scalar_checked_with_abort(
                self,
                rhs: Real,
                signal: &AbortSignal,
            ) -> BlasResult<Self> {
                crate::trace_dispatch!(
                    "hyperlattice_vector",
                    "method",
                    "div-scalar-checked-with-abort"
                );
                let rhs = with_abort(rhs, signal);
                require_known_nonzero(&rhs)?;
                let inv_rhs = rhs.inverse()?;
                if $n == 3 {
                    Ok(Self(self.0.map(|value| &value * &inv_rhs)))
                } else {
                    Ok(Self(self.0.map(|value| value.mul_cached(&inv_rhs))))
                }
            }
        }

        impl Index<usize> for $name {
            /// Native scalar returned by coordinate indexing.
            type Output = Real;

            /// Borrow the indexed coordinate; out-of-range indices panic through array indexing.
            fn index(&self, index: usize) -> &Self::Output {
                &self.0[index]
            }
        }

        impl IndexMut<usize> for $name {
            /// Mutably borrow the indexed coordinate; out-of-range indices panic, and any previously copied fact packet becomes the caller’s responsibility.
            fn index_mut(&mut self, index: usize) -> &mut Self::Output {
                &mut self.0[index]
            }
        }

        impl fmt::Display for $name {
            /// Write bracketed comma-separated coordinates using scalar display.
            ///
            /// Alternate formatting calls diagnostic_decimal(-256) on each lane and can
            /// produce diagnostic markers. Other outer width/precision/sign flags are not
            /// forwarded to scalar formatting. This is presentation, not exact interchange;
            /// formatter errors propagate and no total-time guarantee is added.
            fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str("[")?;
                for i in 0..$n {
                    if i > 0 {
                        f.write_str(", ")?;
                    }
                    if f.alternate() {
                        write!(f, "{}", self.0[i].diagnostic_decimal(-256))?;
                    } else {
                        write!(f, "{}", self.0[i])?;
                    }
                }
                f.write_str("]")
            }
        }

        impl Add for $name {
            /// Owned native vector carrying the componentwise result.
            type Output = Self;

            /// Add owned right coordinates in lane order through assignment on the consumed left vector.
            fn add(mut self, rhs: Self) -> Self::Output {
                crate::trace_dispatch!("hyperlattice_vector", "op", "add-owned-owned");
                for i in 0..$n {
                    self.0[i] += &rhs.0[i];
                }
                self
            }
        }

        impl Add<&$name> for $name {
            /// Owned native vector carrying the componentwise result.
            type Output = Self;

            /// Add borrowed right coordinates to the owned left array in lane order through the cached scalar adapter.
            fn add(self, rhs: &$name) -> Self::Output {
                crate::trace_dispatch!("hyperlattice_vector", "op", "add-owned-ref");
                Self(map_array_ref(self.0, &rhs.0, Real::add_cached))
            }
        }

        impl Add<$name> for &$name {
            /// Owned native vector carrying the componentwise result.
            type Output = $name;

            /// Add owned right coordinates using borrowed left coordinates in lane order; equal fixed lengths justify the iterator expect.
            fn add(self, rhs: $name) -> Self::Output {
                crate::trace_dispatch!("hyperlattice_vector", "op", "add-ref-owned");
                let mut left = self.0.iter();
                $name(
                    rhs.0
                        .map(|rhs| left.next().expect("vectors have equal length") + rhs),
                )
            }
        }

        impl Add<&$name> for &$name {
            /// Owned native vector carrying the componentwise result.
            type Output = $name;

            /// Add matching borrowed coordinates in lane order and return a new owned vector.
            fn add(self, rhs: &$name) -> Self::Output {
                crate::trace_dispatch!("hyperlattice_vector", "op", "add-ref-ref");
                $name(from_fn(|i| &self.0[i] + &rhs.0[i]))
            }
        }

        impl Add<Real> for $name {
            /// Owned native vector carrying the componentwise result.
            type Output = Self;

            /// Add the scalar to each consumed coordinate through add_cached; the owned scalar is borrowed across the lane map.
            fn add(self, rhs: Real) -> Self::Output {
                crate::trace_dispatch!("hyperlattice_vector", "op", "add-scalar-owned");
                let rhs = &rhs;
                Self(self.0.map(|value| value.add_cached(rhs)))
            }
        }

        impl Add<&Real> for $name {
            /// Owned native vector carrying the componentwise result.
            type Output = Self;

            /// Add the borrowed scalar to each consumed coordinate through add_cached in lane order.
            fn add(self, rhs: &Real) -> Self::Output {
                crate::trace_dispatch!("hyperlattice_vector", "op", "add-scalar-ref");
                Self(self.0.map(|value| value.add_cached(rhs)))
            }
        }

        impl Sub for $name {
            /// Owned native vector carrying the componentwise result.
            type Output = Self;

            /// Subtract owned right coordinates in lane order through assignment on the consumed left vector.
            fn sub(mut self, rhs: Self) -> Self::Output {
                crate::trace_dispatch!("hyperlattice_vector", "op", "sub-owned-owned");
                for i in 0..$n {
                    self.0[i] -= &rhs.0[i];
                }
                self
            }
        }

        impl Sub<&$name> for $name {
            /// Owned native vector carrying the componentwise result.
            type Output = Self;

            /// Subtract borrowed right coordinates from the owned left array in lane order through the cached scalar adapter.
            fn sub(self, rhs: &$name) -> Self::Output {
                crate::trace_dispatch!("hyperlattice_vector", "op", "sub-owned-ref");
                Self(map_array_ref(self.0, &rhs.0, Real::sub_cached))
            }
        }

        impl Sub<$name> for &$name {
            /// Owned native vector carrying the componentwise result.
            type Output = $name;

            /// Subtract owned right coordinates using borrowed left coordinates in lane order; equal fixed lengths justify the iterator expect.
            fn sub(self, rhs: $name) -> Self::Output {
                crate::trace_dispatch!("hyperlattice_vector", "op", "sub-ref-owned");
                let mut left = self.0.iter();
                $name(
                    rhs.0
                        .map(|rhs| left.next().expect("vectors have equal length") - rhs),
                )
            }
        }

        impl Sub<&$name> for &$name {
            /// Owned native vector carrying the componentwise result.
            type Output = $name;

            /// Subtract matching borrowed coordinates in lane order and return a new owned vector.
            fn sub(self, rhs: &$name) -> Self::Output {
                crate::trace_dispatch!("hyperlattice_vector", "op", "sub-ref-ref");
                $name(from_fn(|i| &self.0[i] - &rhs.0[i]))
            }
        }

        impl Sub<Real> for $name {
            /// Owned native vector carrying the componentwise result.
            type Output = Self;

            /// Negate the scalar once, then add it to each owned lane through add_cached; the borrowed scalar form clones before negating.
            fn sub(self, rhs: Real) -> Self::Output {
                crate::trace_dispatch!("hyperlattice_vector", "op", "sub-scalar-owned");
                let rhs = -rhs;
                let rhs = &rhs;
                Self(self.0.map(|value| value.add_cached(rhs)))
            }
        }

        impl Sub<&Real> for $name {
            /// Owned native vector carrying the componentwise result.
            type Output = Self;

            /// Negate the scalar once, then add it to each owned lane through add_cached; the borrowed scalar form clones before negating.
            fn sub(self, rhs: &Real) -> Self::Output {
                crate::trace_dispatch!("hyperlattice_vector", "op", "sub-scalar-ref");
                let rhs = -rhs.clone();
                Self(self.0.map(|value| value.add_cached(&rhs)))
            }
        }

        impl Neg for $name {
            /// Owned native vector carrying the componentwise result.
            type Output = Self;

            /// Negate every coordinate through the owned array helper.
            fn neg(self) -> Self::Output {
                crate::trace_dispatch!("hyperlattice_vector", "op", "neg-owned");
                Self(<[Real; $n] as VectorNegOwned>::neg_owned(self.0))
            }
        }

        impl Neg for &$name {
            /// Owned native vector carrying the componentwise result.
            type Output = $name;

            /// Negate every borrowed coordinate through the reference array helper and return an owned vector.
            fn neg(self) -> Self::Output {
                crate::trace_dispatch!("hyperlattice_vector", "op", "neg-ref");
                $name(<[Real; $n] as VectorNegRefs>::neg_refs(&self.0))
            }
        }

        impl Mul<Real> for $name {
            /// Owned native vector carrying the componentwise result.
            type Output = Self;

            /// Scale the consumed vector in lane order through scalar multiplication assignment, borrowing the owned scalar across lanes.
            fn mul(mut self, rhs: Real) -> Self::Output {
                crate::trace_dispatch!("hyperlattice_vector", "op", "mul-scalar-owned");
                for value in &mut self.0 {
                    *value *= &rhs;
                }
                self
            }
        }

        impl Mul<&Real> for $name {
            /// Owned native vector carrying the componentwise result.
            type Output = Self;

            /// Scale each consumed coordinate by the borrowed scalar through mul_cached and return the owned vector.
            fn mul(self, rhs: &Real) -> Self::Output {
                crate::trace_dispatch!("hyperlattice_vector", "op", "mul-scalar-ref");
                Self(self.0.map(|value| value.mul_cached(rhs)))
            }
        }

        // The shared reciprocal is computed once, then applied to every lane.
        #[allow(clippy::suspicious_arithmetic_impl)]
        impl Div<Real> for $name {
            /// Native vector result or the propagated scalar Problem.
            type Output = BlasResult<Self>;

            /// Reject a definitely-zero divisor, compute its inverse once, then scale all lanes; unknown zero proceeds to native inversion and its errors. Owned scalar division uses multiplication assignment.
            fn div(mut self, rhs: Real) -> Self::Output {
                crate::trace_dispatch!("hyperlattice_vector", "op", "div-scalar-owned");
                reject_definite_zero(&rhs)?;
                let inv_rhs = rhs.inverse()?;
                for value in &mut self.0 {
                    *value *= &inv_rhs;
                }
                Ok(self)
            }
        }

        #[allow(clippy::suspicious_arithmetic_impl)]
        impl Div<&Real> for $name {
            /// Native vector result or the propagated scalar Problem.
            type Output = BlasResult<Self>;

            /// Reject a definitely-zero divisor, compute its inverse once, then scale all lanes; unknown zero proceeds to native inversion and its errors. Borrowed scalar division uses inverse_ref, direct borrowed multiplication in Vector3, and mul_cached in Vector2/4.
            fn div(self, rhs: &Real) -> Self::Output {
                crate::trace_dispatch!("hyperlattice_vector", "op", "div-scalar-ref");
                reject_definite_zero(rhs)?;
                let inv_rhs = rhs.inverse_ref()?;
                if $n == 3 {
                    Ok(Self(self.0.map(|value| &value * &inv_rhs)))
                } else {
                    Ok(Self(self.0.map(|value| value.mul_cached(&inv_rhs))))
                }
            }
        }
    };
}

impl Vector2 {
    /// Constructs a vector from x/y components.
    ///
    /// This is a direct coordinate constructor, with the same storage semantics as new.
    pub fn from_xy(x: Real, y: Real) -> Self {
        Self::new([x, y])
    }

    /// Returns the positive x basis vector.
    pub fn x() -> Self {
        Self::new([Real::one(), Real::zero()])
    }

    /// Returns the positive y basis vector.
    pub fn y() -> Self {
        Self::new([Real::zero(), Real::one()])
    }
}

impl Vector3 {
    /// Constructs a vector from x/y/z components.
    ///
    /// This is a direct coordinate constructor, with the same storage semantics as new.
    pub fn from_xyz(x: Real, y: Real, z: Real) -> Self {
        Self::new([x, y, z])
    }

    /// Returns the positive x basis vector.
    pub fn x() -> Self {
        Self::new([Real::one(), Real::zero(), Real::zero()])
    }

    /// Returns the positive y basis vector.
    pub fn y() -> Self {
        Self::new([Real::zero(), Real::one(), Real::zero()])
    }

    /// Returns the positive z basis vector.
    pub fn z() -> Self {
        Self::new([Real::zero(), Real::zero(), Real::one()])
    }
}

impl Vector4 {
    /// Constructs a vector from x/y/z/w components.
    ///
    /// This stores all four coordinates directly without validating a projective representative.
    pub fn from_xyzw(x: Real, y: Real, z: Real, w: Real) -> Self {
        Self::new([x, y, z, w])
    }
}

impl_vector!(Vector2, 2);
impl_vector!(Vector3, 3);
impl_vector!(Vector4, 4);

impl Vector4 {
    /// Return a fresh w-only classification for matrix transform dispatch; previously retained snapshots are not updated after mutation.
    #[inline]
    pub(crate) fn geometric_facts(&self) -> Vector4GeometricFacts {
        // Keep geometric classification on the vector object itself so matrix
        // handles can avoid re-reading `zero_or_one` for mixed batches.
        vector4_geometric_facts(&self.0)
    }
}

impl Vector2 {
    /// Converts this vector into an owned shared-scale carrier when possible.
    ///
    /// This preserves the common-denominator certificate across ownership
    /// boundaries without exposing scalar numerator or denominator storage.
    ///
    /// Failure returns None after consuming the input; no fallback vector is returned and no coordinate rescaling is attempted.
    pub fn into_shared_scale(self) -> Option<SharedScaleVec<2>> {
        SharedScaleVec::from_components(self.0)
    }

    /// Returns a borrowed shared-scale view when both coordinates are exact
    /// rationals with one reduced denominator.
    ///
    /// The returned view lets predicate and geometry layers carry the
    /// common-scale fact as object metadata without exposing numerator or
    /// denominator storage. Use `hyperlimit` for topology decisions; this view
    /// is only an exact-kernel scheduling hint.
    pub fn shared_scale_view(&self) -> Option<VectorSharedScaleView<'_, 2>> {
        crate::trace_dispatch!("hyperlattice_vector", "query", "vector2-shared-scale-view");
        VectorSharedScaleView::from_components([&self.0[0], &self.0[1]])
    }

    /// Returns cheap structural facts for this vector.
    ///
    /// This method preserves coordinate zero masks at the vector boundary so
    /// higher crates can select sparse exact kernels without re-probing every
    /// scalar lane. It remains algebraic metadata, not a topology predicate:
    /// orientation, incidence, and containment decisions still belong in
    /// `hyperlimit`. It exposes geometric object structure before lower-level
    /// exact arithmetic.
    ///
    /// This query constructs a fresh packet. Returned public fields are not mutation-tracked or revalidated; callers must preserve their relation to the coordinates.
    pub fn structural_facts(&self) -> Vector2Facts {
        crate::trace_dispatch!("hyperlattice_vector", "query", "vector2-structural-facts");
        let component_zero = [self.0[0].zero_status(), self.0[1].zero_status()];
        let known_zero = matches!(component_zero, [ZeroKnowledge::Zero, ZeroKnowledge::Zero]);
        let known_axis = match component_zero {
            [ZeroKnowledge::NonZero, ZeroKnowledge::Zero] => Some(Axis2::X),
            [ZeroKnowledge::Zero, ZeroKnowledge::NonZero] => Some(Axis2::Y),
            _ => None,
        };

        Vector2Facts {
            component_zero,
            exact: crate::kernels::exact_real_set_facts(self.0.iter()),
            symbolic_dependencies: vector_symbolic_dependency_mask([&self.0[0], &self.0[1]]),
            known_axis,
            known_signed_axis: signed_axis2_from_components(&self.0),
            known_zero,
        }
    }

    /// Returns the dot product with `rhs`.
    pub fn dot(&self, rhs: &Self) -> Real {
        crate::trace_dispatch!("hyperlattice_vector", "method", "dot2");
        crate::dot2([&self.0[0], &self.0[1]], [&rhs.0[0], &rhs.0[1]])
    }

    /// Construct the dot product using an entry-time sample of the shared cancellation flag.
    ///
    /// If the relaxed load is false, delegate to ordinary dot without attaching this
    /// flag; setting it later need not cancel that result. If true, scan lane pairs
    /// in order with left-then-right, short-circuit definitely_zero tests. Unknown
    /// factors survive. No surviving products returns exact zero without attachment.
    /// One surviving product uses attached clones; multiple survivors use one active
    /// scalar product-sum after attaching each retained operand once. This method
    /// returns a Real, not a cancellation Result, and exact shortcuts may still finish.
    pub fn dot_with_abort(&self, rhs: &Self, signal: &AbortSignal) -> Real {
        crate::trace_dispatch!("hyperlattice_vector", "method", "dot2-with-abort");
        if !signal.load(Ordering::Relaxed) {
            crate::trace_dispatch!("hyperlattice_vector", "abort", "dot2-inactive-signal");
            return self.dot(rhs);
        }

        let has0 = !self.0[0].definitely_zero() && !rhs.0[0].definitely_zero();
        let has1 = !self.0[1].definitely_zero() && !rhs.0[1].definitely_zero();

        if !has0 && !has1 {
            crate::trace_dispatch!("hyperlattice_vector", "abort", "dot2-sparse-all-zero");
            return Real::zero();
        }

        let product = |lhs: &Real, rhs: &Real, signal: &AbortSignal| {
            clone_with_abort(lhs, signal) * clone_with_abort(rhs, signal)
        };

        if has0 && has1 {
            crate::trace_dispatch!("hyperlattice_vector", "abort", "dot2-sparse-two-nonzero");
            let lhs0 = clone_with_abort(&self.0[0], signal);
            let rhs0 = clone_with_abort(&rhs.0[0], signal);
            let lhs1 = clone_with_abort(&self.0[1], signal);
            let rhs1 = clone_with_abort(&rhs.0[1], signal);
            return Real::active_signed_product_sum2(
                [true, true],
                [[&lhs0, &rhs0], [&lhs1, &rhs1]],
            );
        }

        crate::trace_dispatch!("hyperlattice_vector", "abort", "dot2-sparse-single");
        if has0 {
            product(&self.0[0], &rhs.0[0], signal)
        } else {
            product(&self.0[1], &rhs.0[1], signal)
        }
    }

    /// Returns the 2D exterior product with `rhs`.
    ///
    /// This is an exact scalar expression, not an orientation predicate. Use
    /// `hyperlimit` to decide its sign when topology is affected.
    pub fn wedge(&self, rhs: &Self) -> Real {
        crate::trace_dispatch!("hyperlattice_vector", "method", "wedge2");
        crate::wedge2([&self.0[0], &self.0[1]], [&rhs.0[0], &rhs.0[1]])
    }

    /// Returns the squared distance to `rhs`.
    pub fn squared_distance(&self, rhs: &Self) -> Real {
        crate::trace_dispatch!("hyperlattice_vector", "method", "squared-distance2");
        crate::squared_distance2([&self.0[0], &self.0[1]], [&rhs.0[0], &rhs.0[1]])
    }
}

impl Vector3 {
    /// Converts this vector into an owned shared-scale carrier when possible.
    ///
    /// The resulting object stores the original [`Real`] coordinates plus
    /// cached exact-set facts, giving downstream exact kernels a stable
    /// common-scale signal without a dependency on rational internals.
    ///
    /// Failure returns None after consuming the input; no fallback vector is returned and no coordinate rescaling is attempted.
    pub fn into_shared_scale(self) -> Option<SharedScaleVec<3>> {
        SharedScaleVec::from_components(self.0)
    }

    /// Returns a borrowed shared-scale view when all coordinates are exact
    /// rationals with one reduced denominator.
    ///
    /// This is an opt-in bridge toward common-scale geometry kernels. It keeps
    /// vector provenance at the object layer while leaving scalar storage and
    /// reduction in `hyperreal`.
    pub fn shared_scale_view(&self) -> Option<VectorSharedScaleView<'_, 3>> {
        crate::trace_dispatch!("hyperlattice_vector", "query", "vector3-shared-scale-view");
        VectorSharedScaleView::from_components([&self.0[0], &self.0[1], &self.0[2]])
    }

    /// Returns cheap structural facts for this vector.
    ///
    /// This preserves zero, one, one-hot, and exact-set facts on the vector
    /// object. Callers can select sparse or shared-denominator algebra kernels
    /// from these facts, but geometric predicates remain the responsibility of
    /// `hyperlimit`.
    ///
    /// This query constructs a fresh packet. Returned public fields are not mutation-tracked or revalidated; callers must preserve their relation to the coordinates.
    pub fn structural_facts(&self) -> Vector3Facts {
        crate::trace_dispatch!("hyperlattice_vector", "query", "vector3-structural-facts");
        let component_zero = [
            self.0[0].zero_status(),
            self.0[1].zero_status(),
            self.0[2].zero_status(),
        ];
        let (known_zero_mask, known_nonzero_mask, unknown_zero_mask) =
            vector_zero_status_masks([&self.0[0], &self.0[1], &self.0[2]]);
        Vector3Facts {
            component_zero,
            exact: crate::kernels::exact_real_set_facts(self.0.iter()),
            symbolic_dependencies: vector_symbolic_dependency_mask([
                &self.0[0], &self.0[1], &self.0[2],
            ]),
            known_zero_mask: known_zero_mask as u8,
            known_nonzero_mask: known_nonzero_mask as u8,
            unknown_zero_mask: unknown_zero_mask as u8,
            one_mask: vector_one_mask([&self.0[0], &self.0[1], &self.0[2]]) as u8,
            known_axis_index: if known_zero_mask.count_ones() == 2
                && known_nonzero_mask.count_ones() == 1
                && unknown_zero_mask == 0
            {
                Some(single_bit_index(known_nonzero_mask))
            } else {
                None
            },
            known_zero: crate::kernels::coordinate_mask::<3>() == Some(known_zero_mask),
        }
    }

    /// Returns exact-rational representation facts for the three coordinates.
    ///
    /// The facts are intentionally coarse and storage-free. They let higher
    /// crates carry a common-scale signal while keeping exact determinant and
    /// predicate decisions routed through the appropriate kernel layer.
    ///
    /// The result is freshly queried metadata, not a live packet maintained after coordinate mutation.
    pub fn exact_facts(&self) -> RealExactSetFacts {
        crate::trace_dispatch!("hyperlattice_vector", "query", "vector3-exact-facts");
        crate::kernels::exact_real_set_facts(self.0.iter())
    }

    /// Returns the 3D cross product with `rhs`.
    ///
    /// This is an exact algebraic vector expression, not a topology predicate.
    /// Each lane is a short determinant routed through the fixed product-sum
    /// reducer so exact rational inputs can delay normalization. Callers that
    /// already carry common-scale certificates should prefer
    /// [`SharedScaleVec<3>::cross`] to bypass repeated scalar exactness probes
    /// and preserve object-level structure.
    pub fn cross(&self, rhs: &Self) -> Self {
        crate::trace_dispatch!("hyperlattice_vector", "method", "cross3");
        Self::new([
            Real::signed_product_sum2(
                [true, false],
                [[&self.0[1], &rhs.0[2]], [&self.0[2], &rhs.0[1]]],
            ),
            Real::signed_product_sum2(
                [true, false],
                [[&self.0[2], &rhs.0[0]], [&self.0[0], &rhs.0[2]]],
            ),
            Real::signed_product_sum2(
                [true, false],
                [[&self.0[0], &rhs.0[1]], [&self.0[1], &rhs.0[0]]],
            ),
        ])
    }

    /// Construct self cross rhs and checked-normalize it; parallel/zero inputs or unresolved norm status keep the native DivideByZero/UnknownZero distinctions.
    pub fn unit_cross_checked(&self, rhs: &Self) -> BlasResult<Self> {
        crate::trace_dispatch!("hyperlattice_vector", "method", "unit-cross-checked");
        self.cross(rhs).normalize_checked()
    }

    /// Construct a right-handed perpendicular pair for this direction.
    ///
    /// Check the original coordinates for an attached cancellation request
    /// before and after construction. An observed request gives
    /// [`Problem::Cancelled`], even if a derived value lost the attachment.
    /// These checks cannot detect a flag set and cleared between polls.
    ///
    /// First [normalize the direction](Self::normalize_checked). When exactly
    /// two input coordinates have rational storage and at least one of those
    /// is nonzero, cross the remaining positive coordinate axis with the
    /// original direction. This gives a nonzero rational tangent independent
    /// of refinement of the omitted coordinate. Normalize that tangent once.
    /// Its cross with the unit direction (direction first) is already unit.
    ///
    /// Fully rational inputs try positive X, Y, Z crossed with the unit
    /// direction in order. Remaining directions prefer Y when the unit
    /// X coordinate squared provably exceeds 1/2. Compare original
    /// squared coordinates using structural ties and certified bounds
    /// at precision −8, then, on overlap, try a unit-scale sign query
    /// down to −16. Neither limit bounds child work or allocation.
    /// Otherwise prefer X, including on an unresolved comparison. Try the
    /// other axis next, then Z. A decided comparison gives the preferred
    /// cross product squared length at least 1/2. The comparison only
    /// schedules candidates. Each must pass checked normalization.
    ///
    /// Skip zero, unresolved or precision-exhausted first tangents.
    /// If all fail, report exhaustion if encountered, otherwise unknown zero.
    /// For a perpendicular unit pair the squared cross length is one by
    /// Lagrange's identity. Symbolic inputs keep this construction directly.
    /// Fully rational inputs retain second normalization. Other errors
    /// propagate. Roll may depend on representation, evidence near the
    /// switching surface or a candidate failure. Supply an explicit
    /// reference direction when a particular roll matters.
    pub fn orthonormal_basis_checked(&self) -> BlasResult<(Self, Self)> {
        crate::trace_dispatch!("hyperlattice_vector", "method", "orthonormal-basis-checked");
        let cancelled = || {
            self.0
                .iter()
                .filter_map(Real::abort_signal)
                .any(|signal| signal.load(Ordering::Relaxed))
        };
        if cancelled() {
            return Err(Problem::Cancelled);
        }
        let frame = self
            .normalize_checked()
            .and_then(|axis| self.complete_basis(axis));
        if cancelled() {
            return Err(Problem::Cancelled);
        }
        frame
    }

    /// Complete the checked unit direction of `self`. Inspect the original
    /// storage for a rational projection before trying coordinate seeds
    /// on the normalized direction. Only retry first-tangent failures that
    /// another seed can resolve.
    fn complete_basis(&self, axis: Self) -> BlasResult<(Self, Self)> {
        let rational = self.0.each_ref().map(Real::exact_rational_ref);
        let seed = match rational {
            [None, Some(y), Some(z)] if !y.is_zero() || !z.is_zero() => Some(Self::x()),
            [Some(x), None, Some(z)] if !x.is_zero() || !z.is_zero() => Some(Self::y()),
            [Some(x), Some(y), None] if !x.is_zero() || !y.is_zero() => Some(Self::z()),
            _ => None,
        };
        if let Some(seed) = seed {
            let first = seed.cross(self).normalize_checked()?;
            let second = axis.cross(&first);
            return Ok((first, second));
        }
        let all_rational = rational.iter().all(Option::is_some);
        let mut seeds = [Self::x(), Self::y(), Self::z()];
        if !all_rational && self.prefers_y_seed(&axis) {
            seeds.swap(0, 1);
        }
        let mut refusal = Problem::UnknownZero;
        for seed in seeds {
            match seed.cross(&axis).normalize_checked() {
                Ok(first) => {
                    let second = axis.cross(&first);
                    let second = if all_rational {
                        second.normalize_checked()?
                    } else {
                        second
                    };
                    return Ok((first, second));
                }
                Err(Problem::DivideByZero | Problem::UnknownZero) => (),
                Err(Problem::Exhausted) => refusal = Problem::Exhausted,
                Err(error) => return Err(error),
            }
        }
        Err(refusal)
    }

    /// Prefer Y when x² exceeds y² + z². For a unit direction this
    /// gives `|Y × axis|² ≥ x² > 1/2`, while the opposite inequality
    /// gives `|X × axis|² ≥ 1/2`. Try the original coordinates before
    /// introducing a square root and reciprocal into the comparison.
    /// Compare on the unit scale if the coarse bounds overlap. Neither
    /// precision floor bounds total work or reuse of finer cached facts.
    fn prefers_y_seed(&self, axis: &Self) -> bool {
        let [x, y, z] = &self.0;
        if x == y || x == z || x.is_structural_negation_of(y) || x.is_structural_negation_of(z) {
            return false;
        }
        let [Some([xl, xh]), Some([yl, yh]), Some([zl, zh])] =
            self.0.each_ref().map(squared_coordinate_bounds)
        else {
            return false;
        };
        if xl > yh + zh {
            return true;
        }
        if xh <= yl + zl {
            return false;
        }
        let x = &axis.0[0];
        let difference = (x * x) * Real::from(2) - Real::one();
        matches!(
            difference.refine_sign_until(-16),
            Some(hyperreal::RealSign::Positive)
        )
    }

    /// Return the unsigned angle in radians in the closed interval from zero to π.
    ///
    /// Checked normalization of each argument, left first, must succeed even
    /// for identical inputs. For a symbolic cosine, a shared nonzero rational
    /// scale between the inputs proves an endpoint without refining a tie at
    /// the boundary of the inverse cosine domain. A structurally zero
    /// original dot product similarly proves π/2. Other cases use the native
    /// inverse cosine without clamping. Scalar and domain failures propagate.
    pub fn angle_to(&self, rhs: &Self) -> BlasResult<Real> {
        crate::trace_dispatch!("hyperlattice_vector", "method", "angle-to");
        let lhs = self.normalize_checked()?;
        let unit_rhs = rhs.normalize_checked()?;
        let cosine = lhs.dot(&unit_rhs);
        if cosine.exact_rational_ref().is_none() {
            match Real::structural_scale_sign(&self.0, &rhs.0) {
                Some(hyperreal::RealSign::Positive) => return Ok(Real::zero()),
                Some(hyperreal::RealSign::Negative) => return Ok(Real::pi()),
                _ if self.dot(rhs).definitely_zero() => return Real::zero().acos(),
                _ => {}
            }
        }
        cosine.acos()
    }

    /// Returns the dot product with `rhs`.
    pub fn dot(&self, rhs: &Self) -> Real {
        crate::trace_dispatch!("hyperlattice_vector", "method", "dot3");
        Real::dot3(
            [&self.0[0], &self.0[1], &self.0[2]],
            [&rhs.0[0], &rhs.0[1], &rhs.0[2]],
        )
    }

    /// Returns the squared distance to `rhs`.
    ///
    /// This keeps point-distance algebra in the hyper vector layer so CAD and
    /// mesh crates do not need to lower vectors to primitive floats just to
    /// compare distances. Use a predicate policy such as `hyperlimit` when the
    /// sign or ordering of this value drives topology.
    pub fn squared_distance(&self, rhs: &Self) -> Real {
        crate::trace_dispatch!("hyperlattice_vector", "method", "squared-distance3");
        let delta = self - rhs;
        delta.dot(&delta)
    }

    /// Construct the dot product using an entry-time sample of the shared cancellation flag.
    ///
    /// If the relaxed load is false, delegate to ordinary dot without attaching this
    /// flag; setting it later need not cancel that result. If true, scan lane pairs
    /// in order with left-then-right, short-circuit definitely_zero tests. Unknown
    /// factors survive. No surviving products returns exact zero without attachment.
    /// One surviving product uses attached clones; multiple survivors use one active
    /// scalar product-sum after attaching each retained operand once. This method
    /// returns a Real, not a cancellation Result, and exact shortcuts may still finish.
    pub fn dot_with_abort(&self, rhs: &Self, signal: &AbortSignal) -> Real {
        crate::trace_dispatch!("hyperlattice_vector", "method", "dot3-with-abort");
        if !signal.load(Ordering::Relaxed) {
            // 2026-05 trace-guided shortcut: inactive abort signals are the
            // common predicate benchmark case, and clone-and-attach bypasses
            // hyperreal's shared-denominator exact-rational dot path. Reuse
            // the ordinary dot unless a cancellation request is already set;
            // the active path below preserves abort-aware operand attachment.
            crate::trace_dispatch!("hyperlattice_vector", "abort", "dot3-inactive-signal");
            return self.dot(rhs);
        }
        let has0 = !self.0[0].definitely_zero() && !rhs.0[0].definitely_zero();
        let has1 = !self.0[1].definitely_zero() && !rhs.0[1].definitely_zero();
        let has2 = !self.0[2].definitely_zero() && !rhs.0[2].definitely_zero();

        if !has0 && !has1 && !has2 {
            crate::trace_dispatch!("hyperlattice_vector", "abort", "dot3-sparse-all-zero");
            return Real::zero();
        }

        let product = |lhs: &Real, rhs: &Real, signal: &AbortSignal| {
            clone_with_abort(lhs, signal) * clone_with_abort(rhs, signal)
        };
        let product_sum2 =
            |lhs0: &Real, rhs0: &Real, lhs1: &Real, rhs1: &Real, signal: &AbortSignal| {
                // The structural scan above has already reduced this active-abort
                // dot to exactly two contributing lanes. Attach the abort signal
                // once per surviving operand, then keep the pair as a product-sum
                // so exact Real kernels can reuse denominator/canonicalization work
                // rather than materializing two independent products plus an add.
                let lhs0 = clone_with_abort(lhs0, signal);
                let rhs0 = clone_with_abort(rhs0, signal);
                let lhs1 = clone_with_abort(lhs1, signal);
                let rhs1 = clone_with_abort(rhs1, signal);
                Real::active_signed_product_sum2([true, true], [[&lhs0, &rhs0], [&lhs1, &rhs1]])
            };
        let product_sum3 = |lhs0: &Real,
                            rhs0: &Real,
                            lhs1: &Real,
                            rhs1: &Real,
                            lhs2: &Real,
                            rhs2: &Real,
                            signal: &AbortSignal| {
            // All three lanes survived cheap structural-zero pruning. Keep the
            // active-abort dot as one exact product polynomial after operand
            // attachment instead of reducing three independent products. This
            // mirrors the vec4 sparse-three fast path and delays normalization
            // across the short exact sum.
            let lhs0 = clone_with_abort(lhs0, signal);
            let rhs0 = clone_with_abort(rhs0, signal);
            let lhs1 = clone_with_abort(lhs1, signal);
            let rhs1 = clone_with_abort(rhs1, signal);
            let lhs2 = clone_with_abort(lhs2, signal);
            let rhs2 = clone_with_abort(rhs2, signal);
            Real::active_signed_product_sum2(
                [true, true, true],
                [[&lhs0, &rhs0], [&lhs1, &rhs1], [&lhs2, &rhs2]],
            )
        };
        if has0 as u8 + has1 as u8 + has2 as u8 == 1 {
            crate::trace_dispatch!("hyperlattice_vector", "abort", "dot3-sparse-single");
            return if has0 {
                product(&self.0[0], &rhs.0[0], signal)
            } else if has1 {
                product(&self.0[1], &rhs.0[1], signal)
            } else {
                product(&self.0[2], &rhs.0[2], signal)
            };
        }

        if has0 as u8 + has1 as u8 + has2 as u8 == 2 {
            crate::trace_dispatch!("hyperlattice_vector", "abort", "dot3-sparse-two");
            return if has0 && has1 {
                product_sum2(&self.0[0], &rhs.0[0], &self.0[1], &rhs.0[1], signal)
            } else if has0 && has2 {
                product_sum2(&self.0[0], &rhs.0[0], &self.0[2], &rhs.0[2], signal)
            } else {
                product_sum2(&self.0[1], &rhs.0[1], &self.0[2], &rhs.0[2], signal)
            };
        }

        crate::trace_dispatch!("hyperlattice_vector", "abort", "dot3-sparse-three-nonzero");
        product_sum3(
            &self.0[0], &rhs.0[0], &self.0[1], &rhs.0[1], &self.0[2], &rhs.0[2], signal,
        )
    }
}

/// Enclose a squared coordinate for frame selection. If the scalar
/// interval straddles zero, the minimum is zero, even when neither
/// endpoint vanishes. An interrupted enclosure gives no scheduling hint.
fn squared_coordinate_bounds(value: &Real) -> Option<[crate::Rational; 2]> {
    if let Some(q) = value.exact_rational_ref() {
        let square = q * q;
        return Some([square.clone(), square]);
    }
    let [lo, hi] = value.certified_rational_interval(-8)?;
    let a = &lo * &lo;
    let b = &hi * &hi;
    Some(if !lo.is_negative() {
        [a, b]
    } else if !hi.is_positive() {
        [b, a]
    } else {
        [crate::Rational::zero(), if a > b { a } else { b }]
    })
}

impl Vector4 {
    /// Converts this vector into an owned shared-scale carrier when possible.
    ///
    /// This is useful for homogeneous transform paths that need to carry an
    /// object-level denominator schedule beyond a borrowed vector lifetime.
    ///
    /// Failure returns None after consuming the input; no fallback vector is returned and no coordinate rescaling is attempted.
    pub fn into_shared_scale(self) -> Option<SharedScaleVec<4>> {
        SharedScaleVec::from_components(self.0)
    }

    /// Returns a borrowed shared-scale view when all coordinates are exact
    /// rationals with one reduced denominator.
    ///
    /// Homogeneous transform and predicate code can carry this view to select
    /// shared-denominator exact schedules without rescanning every coordinate
    /// or depending on `Rational` internals.
    pub fn shared_scale_view(&self) -> Option<VectorSharedScaleView<'_, 4>> {
        crate::trace_dispatch!("hyperlattice_vector", "query", "vector4-shared-scale-view");
        VectorSharedScaleView::from_components([&self.0[0], &self.0[1], &self.0[2], &self.0[3]])
    }

    /// Returns cheap structural facts for this homogeneous vector.
    ///
    /// The returned facts combine sparse coordinate masks, exact-set facts, and
    /// the projective point/direction split used by matrix transform kernels.
    /// This follows the object-fact discipline while keeping all scalar
    /// representation details in `hyperreal`.
    ///
    /// This query constructs a fresh packet. Returned public fields are not mutation-tracked or revalidated; callers must preserve their relation to the coordinates.
    pub fn structural_facts(&self) -> Vector4Facts {
        crate::trace_dispatch!("hyperlattice_vector", "query", "vector4-structural-facts");
        let component_zero = [
            self.0[0].zero_status(),
            self.0[1].zero_status(),
            self.0[2].zero_status(),
            self.0[3].zero_status(),
        ];
        let (known_zero_mask, known_nonzero_mask, unknown_zero_mask) =
            vector_zero_status_masks([&self.0[0], &self.0[1], &self.0[2], &self.0[3]]);
        Vector4Facts {
            component_zero,
            exact: crate::kernels::exact_real_set_facts(self.0.iter()),
            symbolic_dependencies: vector_symbolic_dependency_mask([
                &self.0[0], &self.0[1], &self.0[2], &self.0[3],
            ]),
            known_zero_mask: known_zero_mask as u8,
            known_nonzero_mask: known_nonzero_mask as u8,
            unknown_zero_mask: unknown_zero_mask as u8,
            one_mask: vector_one_mask([&self.0[0], &self.0[1], &self.0[2], &self.0[3]]) as u8,
            known_axis_index: if known_zero_mask.count_ones() == 3
                && known_nonzero_mask.count_ones() == 1
                && unknown_zero_mask == 0
            {
                Some(single_bit_index(known_nonzero_mask))
            } else {
                None
            },
            known_zero: crate::kernels::coordinate_mask::<4>() == Some(known_zero_mask),
            homogeneous: self.geometric_facts().homogeneous,
        }
    }

    /// Returns exact-rational representation facts for the four coordinates.
    ///
    /// This is a retained structural fact for projective and affine pipelines:
    /// callers can detect dyadic grids or shared reduced denominators before
    /// choosing a fixed exact schedule, without exposing scalar storage.
    ///
    /// The result is freshly queried metadata, not a live packet maintained after coordinate mutation.
    pub fn exact_facts(&self) -> RealExactSetFacts {
        crate::trace_dispatch!("hyperlattice_vector", "query", "vector4-exact-facts");
        crate::kernels::exact_real_set_facts(self.0.iter())
    }

    /// Returns the dot product with `rhs`.
    pub fn dot(&self, rhs: &Self) -> Real {
        crate::trace_dispatch!("hyperlattice_vector", "method", "dot4");
        Real::dot4(
            [&self.0[0], &self.0[1], &self.0[2], &self.0[3]],
            [&rhs.0[0], &rhs.0[1], &rhs.0[2], &rhs.0[3]],
        )
    }

    /// Construct the dot product using an entry-time sample of the shared cancellation flag.
    ///
    /// If the relaxed load is false, delegate to ordinary dot without attaching this
    /// flag; setting it later need not cancel that result. If true, scan lane pairs
    /// in order with left-then-right, short-circuit definitely_zero tests. Unknown
    /// factors survive. No surviving products returns exact zero without attachment.
    /// One surviving product uses attached clones; multiple survivors use one active
    /// scalar product-sum after attaching each retained operand once. This method
    /// returns a Real, not a cancellation Result, and exact shortcuts may still finish.
    pub fn dot_with_abort(&self, rhs: &Self, signal: &AbortSignal) -> Real {
        crate::trace_dispatch!("hyperlattice_vector", "method", "dot4-with-abort");
        if !signal.load(Ordering::Relaxed) {
            // Same inactive-abort policy as `Vector3`: keep matrix/vector
            // benches on the Real dot specialization unless cancellation is
            // already requested.
            crate::trace_dispatch!("hyperlattice_vector", "abort", "dot4-inactive-signal");
            return self.dot(rhs);
        }
        let has0 = !self.0[0].definitely_zero() && !rhs.0[0].definitely_zero();
        let has1 = !self.0[1].definitely_zero() && !rhs.0[1].definitely_zero();
        let has2 = !self.0[2].definitely_zero() && !rhs.0[2].definitely_zero();
        let has3 = !self.0[3].definitely_zero() && !rhs.0[3].definitely_zero();
        let nonzero = has0 as u8 + has1 as u8 + has2 as u8 + has3 as u8;

        if nonzero == 0 {
            crate::trace_dispatch!("hyperlattice_vector", "abort", "dot4-sparse-all-zero");
            return Real::zero();
        }

        let product = |lhs: &Real, rhs: &Real, signal: &AbortSignal| {
            clone_with_abort(lhs, signal) * clone_with_abort(rhs, signal)
        };
        let product_sum2 =
            |lhs0: &Real, rhs0: &Real, lhs1: &Real, rhs1: &Real, signal: &AbortSignal| {
                // Keep the two active-abort lanes as one product-sum after operand
                // attachment. This mirrors the non-abort sparse-dot fast path and
                // preserves exact-rational sharing where abort wrappers still allow
                // the Real kernel to see through to exact structure and delay
                // normalization across the surviving products.
                let lhs0 = clone_with_abort(lhs0, signal);
                let rhs0 = clone_with_abort(rhs0, signal);
                let lhs1 = clone_with_abort(lhs1, signal);
                let rhs1 = clone_with_abort(rhs1, signal);
                Real::active_signed_product_sum2([true, true], [[&lhs0, &rhs0], [&lhs1, &rhs1]])
            };
        let product_sum3 = |lhs0: &Real,
                            rhs0: &Real,
                            lhs1: &Real,
                            rhs1: &Real,
                            lhs2: &Real,
                            rhs2: &Real,
                            signal: &AbortSignal| {
            // Three active sparse lanes are still a short exact polynomial, so
            // attach abort guards once per operand and keep the sum in the
            // Real kernel's fixed-product reducer instead of materializing three
            // products plus two adds. Keep exact products grouped until the
            // last responsible moment.
            let lhs0 = clone_with_abort(lhs0, signal);
            let rhs0 = clone_with_abort(rhs0, signal);
            let lhs1 = clone_with_abort(lhs1, signal);
            let rhs1 = clone_with_abort(rhs1, signal);
            let lhs2 = clone_with_abort(lhs2, signal);
            let rhs2 = clone_with_abort(rhs2, signal);
            Real::active_signed_product_sum2(
                [true, true, true],
                [[&lhs0, &rhs0], [&lhs1, &rhs1], [&lhs2, &rhs2]],
            )
        };
        let product_sum4 = |lhs0: &Real,
                            rhs0: &Real,
                            lhs1: &Real,
                            rhs1: &Real,
                            lhs2: &Real,
                            rhs2: &Real,
                            lhs3: &Real,
                            rhs3: &Real,
                            signal: &AbortSignal| {
            // The dense active-abort vec4 dot is a four-term exact polynomial.
            // Keeping all terms in the Real reducer avoids four separate
            // guarded products and three immediate additions, preserving shared
            // denominator and canonicalization work until the fused sum.
            let lhs0 = clone_with_abort(lhs0, signal);
            let rhs0 = clone_with_abort(rhs0, signal);
            let lhs1 = clone_with_abort(lhs1, signal);
            let rhs1 = clone_with_abort(rhs1, signal);
            let lhs2 = clone_with_abort(lhs2, signal);
            let rhs2 = clone_with_abort(rhs2, signal);
            let lhs3 = clone_with_abort(lhs3, signal);
            let rhs3 = clone_with_abort(rhs3, signal);
            Real::active_signed_product_sum2(
                [true, true, true, true],
                [
                    [&lhs0, &rhs0],
                    [&lhs1, &rhs1],
                    [&lhs2, &rhs2],
                    [&lhs3, &rhs3],
                ],
            )
        };

        if nonzero == 1 {
            crate::trace_dispatch!("hyperlattice_vector", "abort", "dot4-sparse-single");
            return if has0 {
                product(&self.0[0], &rhs.0[0], signal)
            } else if has1 {
                product(&self.0[1], &rhs.0[1], signal)
            } else if has2 {
                product(&self.0[2], &rhs.0[2], signal)
            } else {
                product(&self.0[3], &rhs.0[3], signal)
            };
        }

        if nonzero == 2 {
            crate::trace_dispatch!("hyperlattice_vector", "abort", "dot4-sparse-two");
            return if has0 && has1 {
                product_sum2(&self.0[0], &rhs.0[0], &self.0[1], &rhs.0[1], signal)
            } else if has0 && has2 {
                product_sum2(&self.0[0], &rhs.0[0], &self.0[2], &rhs.0[2], signal)
            } else if has0 && has3 {
                product_sum2(&self.0[0], &rhs.0[0], &self.0[3], &rhs.0[3], signal)
            } else if has1 && has2 {
                product_sum2(&self.0[1], &rhs.0[1], &self.0[2], &rhs.0[2], signal)
            } else if has1 && has3 {
                product_sum2(&self.0[1], &rhs.0[1], &self.0[3], &rhs.0[3], signal)
            } else {
                product_sum2(&self.0[2], &rhs.0[2], &self.0[3], &rhs.0[3], signal)
            };
        }

        if nonzero == 3 {
            crate::trace_dispatch!("hyperlattice_vector", "abort", "dot4-sparse-three");
            return if !has0 {
                product_sum3(
                    &self.0[1], &rhs.0[1], &self.0[2], &rhs.0[2], &self.0[3], &rhs.0[3], signal,
                )
            } else if !has1 {
                product_sum3(
                    &self.0[0], &rhs.0[0], &self.0[2], &rhs.0[2], &self.0[3], &rhs.0[3], signal,
                )
            } else if !has2 {
                product_sum3(
                    &self.0[0], &rhs.0[0], &self.0[1], &rhs.0[1], &self.0[3], &rhs.0[3], signal,
                )
            } else {
                product_sum3(
                    &self.0[0], &rhs.0[0], &self.0[1], &rhs.0[1], &self.0[2], &rhs.0[2], signal,
                )
            };
        }

        crate::trace_dispatch!("hyperlattice_vector", "abort", "dot4-sparse-four");
        product_sum4(
            &self.0[0], &rhs.0[0], &self.0[1], &rhs.0[1], &self.0[2], &rhs.0[2], &self.0[3],
            &rhs.0[3], signal,
        )
    }
}
