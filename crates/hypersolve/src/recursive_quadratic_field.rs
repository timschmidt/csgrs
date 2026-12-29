//! Recursive quadratic coefficient fields over selected algebraic roots.
//!
//! The base carries a dense selected-root tuple and two speed radicals.
//! A zero speed can occur when mapping or projecting base coefficients.
//! Each extension appends one positive square root of a value of
//! its parent, so depth grows linearly while every level shares its parent.
//! Values are `retained + radical * sqrt(radicand)` with the positive root.
//! Signs, orders and enclosures use certified STRICT predicates unless the
//! evaluation context permits and records an approximate terminal.

use std::sync::{Arc, Mutex, OnceLock};

use hyperreal::{Rational as HyperRational, Real, RealSign, ZeroKnowledge};

use crate::bivariate_arithmetic::*;
use crate::classification::{Classification, UncertaintyReason, product_sign};
use crate::radical_expression::TwoSquareRootExpression;
use crate::real_interval::{RealInterval, strict_real_sign};
use crate::represented_root::*;
use crate::tensor_support::*;
use crate::*;

/// Homogeneous polynomial substitution with coefficients in a shared tower.
mod polynomial;
/// Projective ratios over retained tower values and their denominator predicates.
mod projective_scalar;
/// Substitute three polynomial coordinates in one selected field, retaining homogeneous factors.
///
pub use polynomial::compose_bivariate_homogeneous_polynomial;
/// Evaluate a homogeneous equation at three coordinates in the same selected field.
///
pub use polynomial::evaluate_bivariate_homogeneous_polynomial;
/// A field quotient whose use as a curve parameter requires a certified positive denominator.
///
pub use projective_scalar::RecursiveQuadraticProjectiveScalar;

/// Observe scoped exhaustion before invoking a proof and before using its result.
fn with_sign_work<T, E>(
    prove: impl FnOnce() -> Result<Classification<T>, E>,
) -> Result<Classification<T>, E> {
    if crate::work_budget::exhaustion().is_some() {
        return Ok(Classification::Uncertain(
            UncertaintyReason::BudgetExhausted,
        ));
    }
    let result = prove();
    if crate::work_budget::exhaustion().is_some() {
        return Ok(Classification::Uncertain(
            UncertaintyReason::BudgetExhausted,
        ));
    }
    result
}

/// Extract only a certified interval sign. A geometric decline allows a
/// finer box or a separate proof. Refused work and storage are terminal.
fn source_box_sign(
    interval: Result<RealInterval, UncertaintyReason>,
) -> Classification<Option<RealSign>> {
    if crate::work_budget::exhaustion().is_some() {
        return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
    }
    match interval {
        Ok(interval) => Classification::Decided(dense_strict_interval_sign(&interval)),
        Err(reason) if reason.is_resource_failure() => Classification::Uncertain(reason),
        Err(_) => Classification::Decided(None),
    }
}

/// One exact coefficient field retained by recursively composed line/circle
/// contacts.  The base is the existing dense selected-root/two-speed-radical
/// authority.  Every later contact appends only its positive quadratic
/// discriminant, so depth grows linearly while each level shares its parent.
#[derive(Clone, Debug)]
pub enum RecursiveQuadraticField {
    /// Dense coefficients on the ordered source tuple and its two speed radicals.
    Base(
        /// Shared tuple, speed radicands and refinement cache.
        Arc<RecursiveQuadraticBaseField>,
    ),
    /// One additional positive square root over an existing field.
    Extension(
        /// Shared parent and defining radicand.
        Arc<RecursiveQuadraticExtension>,
    ),
}

/// Shared source selections and speed radicands for the four base coefficient terms.
///
/// Refinement and scalar witnesses belong to the ordered selections
/// supplied to [`RecursiveQuadraticField::base`]. Build a fresh base
/// to change an axis or either radicand. Even a sole owner cannot
/// replace a source underneath a previously refined bracket.
///
/// ```compile_fail,E0616
/// use hypersolve::recursive_quadratic_field::RecursiveQuadraticBaseField;
/// use hypersolve::AlgebraicRootRepresentation;
/// use std::sync::Arc;
///
/// fn replace_axis(base: &mut Arc<RecursiveQuadraticBaseField>, root: AlgebraicRootRepresentation) {
///     let _ = base.source_box(8).unwrap();
///     Arc::get_mut(base).unwrap().sources[0] = root;
/// }
/// ```
///
/// Compact witnesses are proved by the constructor. Callers may
/// inspect them without installing an unrelated scalar.
///
/// ```compile_fail,E0616
/// use hypersolve::recursive_quadratic_field::RecursiveQuadraticBaseField;
/// use hyperreal::Real;
///
/// fn replace_witness(base: &mut RecursiveQuadraticBaseField) {
///     base.source_real_witnesses[0] = Some(Real::zero());
/// }
/// ```
#[derive(Debug)]
pub struct RecursiveQuadraticBaseField {
    /// Ordered roots at which the dense tensor axes are evaluated.
    sources: Vec<AlgebraicRootRepresentation>,
    /// Exact scalar for each source when available directly or through a proved low-degree factor.
    source_real_witnesses: Vec<Option<Real>>,
    /// Shared per-axis isolation progress, allocated on the first positive refinement request.
    source_refinement: OnceLock<Mutex<RecursiveQuadraticSourceRefinement>>,
    /// Radicand of the first speed generator, expressed on the source axes.
    first_speed_squared: DenseTensorPolynomial,
    /// Radicand of the second speed generator on the same axes.
    second_speed_squared: DenseTensorPolynomial,
}

/// Refinement state reused by enclosures over the base tuple.
struct RecursiveQuadraticSourceRefinement {
    /// One slot per axis, initialized when a selected root needs refinement.
    sources: Vec<Option<RepresentedRootRefinement>>,
}

impl std::fmt::Debug for RecursiveQuadraticSourceRefinement {
    /// Report the number of refinement slots without traversing individual root states.
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter
            .debug_struct("RecursiveQuadraticSourceRefinement")
            .field("axes", &self.sources.len())
            .finish_non_exhaustive()
    }
}

/// A positive generator and its defining element of the parent field.
/// Construct through [`RecursiveQuadraticField::extension`], which checks
/// parent ownership. The caller must establish strict positivity.
///
/// ```compile_fail,E0616
/// use hypersolve::recursive_quadratic_field::{RecursiveQuadraticExtension, RecursiveQuadraticValue};
/// fn change_equation(extension: &mut RecursiveQuadraticExtension, other: RecursiveQuadraticValue) {
///     extension.radicand = other;
/// }
/// ```
#[derive(Debug)]
pub struct RecursiveQuadraticExtension {
    /// Field of the radicand and both coefficients of an extension value.
    parent: RecursiveQuadraticField,
    /// Defining square on the selected parent tuple.
    radicand: RecursiveQuadraticValue,
}

impl RecursiveQuadraticExtension {
    /// Build the positive basis element at its defining level. Both
    /// coefficients come from this exact parent, so their fields agree.
    fn generator(self: &Arc<Self>) -> Result<RecursiveQuadraticValue, UncertaintyReason> {
        RecursiveQuadraticValue::from_extension(
            self.clone(),
            self.parent.constant(Real::zero())?,
            self.parent.constant(Real::one())?,
        )
        .ok_or(UncertaintyReason::Unsupported)
    }

    /// Borrow the shared parent that owns the defining coefficients.
    pub fn parent(&self) -> &RecursiveQuadraticField {
        &self.parent
    }

    /// The original parent-field value whose positive square root was adjoined.
    pub fn radicand(&self) -> &RecursiveQuadraticValue {
        &self.radicand
    }
}

/// A proved correspondence between two positive generators. Tower
/// construction either transports the defining square or proves equality
/// on the selected sheet. The stored coefficients can differ.
///
/// Obtain pairs from a field join or rebase. A common parent alone
/// cannot authorize a substitution such as √2 for √3.
///
/// ```compile_fail,E0451
/// use hypersolve::recursive_quadratic_field::{
///     RecursiveQuadraticExtensionEmbedding as Pair, RecursiveQuadraticField as Field,
/// };
/// fn substitute(base: &Field) {
///     let two = base.extension(base.constant(2.into()).unwrap()).unwrap();
///     let three = base.extension(base.constant(3.into()).unwrap()).unwrap();
///     let (Field::Extension(source), Field::Extension(target)) = (two, three) else { return };
///     let _ = Pair { source, target };
/// }
/// ```
///
/// ```compile_fail,E0616
/// use hypersolve::recursive_quadratic_field::RecursiveQuadraticExtensionEmbedding as Pair;
/// fn redirect(pair: &mut Pair, other: &Pair) {
///     pair.target = other.target().clone();
/// }
/// ```
#[derive(Debug)]
pub struct RecursiveQuadraticExtensionEmbedding {
    /// Original extension whose positive generator is being transported.
    source: Arc<RecursiveQuadraticExtension>,
    /// Extension representing its image in the common tower.
    target: Arc<RecursiveQuadraticExtension>,
}

impl RecursiveQuadraticExtensionEmbedding {
    /// The original generator, identified by its shared extension handle.
    pub fn source(&self) -> &Arc<RecursiveQuadraticExtension> {
        &self.source
    }

    /// The corresponding positive generator in the receiving tower.
    pub fn target(&self) -> &Arc<RecursiveQuadraticExtension> {
        &self.target
    }
}

/// One normalized value in a retained recursive quadratic field.  Extension
/// values are `retained + radical * sqrt(radicand)` with the positive square
/// root.  Both coefficients live in the shared parent field.
///
/// Clones share a scalar cache derived from these coefficients. Only
/// exact evaluation and proven rescaling may populate it. A caller
/// cannot install an unrelated sign through a shared reference.
///
/// ```compile_fail
/// use hypersolve::recursive_quadratic_field::RecursiveQuadraticValue;
///
/// fn inject(value: &RecursiveQuadraticValue) {
///     value.clone().real_witness().set((-1).into()).unwrap();
/// }
/// ```
///
/// The shared coordinates and their evidence stay together even
/// when the caller owns the last handle.
///
/// ```compile_fail,E0616
/// use hypersolve::recursive_quadratic_field::RecursiveQuadraticValue;
///
/// fn edit_coordinates(value: &mut RecursiveQuadraticValue) {
///     let _ = std::sync::Arc::get_mut(&mut value.data).unwrap();
/// }
/// ```
#[derive(Clone, Debug)]
pub struct RecursiveQuadraticValue {
    /// Shared exact coordinates and their optional scalar witness.
    pub(crate) data: Arc<RecursiveQuadraticValueData>,
}

/// Coordinates of a value at its defining level of the radical tower.
#[derive(Debug)]
pub(crate) enum RecursiveQuadraticValueData {
    /// Four dense terms multiplying one, each speed radical and their product.
    Base {
        /// Source axes and both speed radicands for these coefficients.
        field: Arc<RecursiveQuadraticBaseField>,
        /// Coefficients of the constant, first, second and product terms.
        expression: TwoSquareRootExpression<DenseTensorPolynomial>,
        /// Cached exact scalar when a scalar expression can represent this value.
        real_witness: std::sync::OnceLock<Real>,
    },
    /// Parent-field coefficients of the constant and additional positive radical terms.
    Extension {
        /// Defining radicand and parent of this generator.
        field: Arc<RecursiveQuadraticExtension>,
        /// Coefficient independent of the new generator.
        retained: RecursiveQuadraticValue,
        /// Coefficient multiplying the positive square root.
        radical: RecursiveQuadraticValue,
        /// Cached exact scalar for the evaluated two-term extension expression.
        real_witness: std::sync::OnceLock<Real>,
    },
}

/// A checked change of axes that preserves both speed radicals.
/// Construct with [`RecursiveQuadraticField::rebase`]. Keep the bases,
/// indices and tower correspondences together when transporting values.
///
/// ```compile_fail,E0616
/// use hypersolve::recursive_quadratic_field::RecursiveQuadraticRebase;
/// fn redirect(map: &mut RecursiveQuadraticRebase) {
///     map.axes[0] = 0;
/// }
/// ```
#[derive(Debug)]
pub struct RecursiveQuadraticRebase {
    /// Base whose values this substitution accepts by shared identity.
    source_base: Arc<RecursiveQuadraticBaseField>,
    /// Common tuple on which mapped dense coefficients are reduced.
    target_base: Arc<RecursiveQuadraticBaseField>,
    /// Target index for each source axis, in original source order.
    axes: Vec<usize>,
    /// Generator correspondences above the base, in source construction order.
    extensions: Vec<RecursiveQuadraticExtensionEmbedding>,
}

/// Substitutions for evaluating a source tower over a different selected-root base.
/// [`recursive_embed_foreign_field`] binds the axes and radical images together.
/// An image can be inspected or cloned without changing later substitutions.
///
/// ```compile_fail,E0616
/// use hypersolve::recursive_quadratic_field::RecursiveQuadraticForeignBaseEmbedding;
/// fn change_speed(map: &mut RecursiveQuadraticForeignBaseEmbedding) {
///     map.first_root = map.second_root.clone();
/// }
/// ```
#[derive(Debug)]
pub struct RecursiveQuadraticForeignBaseEmbedding {
    /// Base whose values this substitution accepts by shared identity.
    source_base: Arc<RecursiveQuadraticBaseField>,
    /// Common tuple on which mapped dense coefficients are reduced.
    target_base: Arc<RecursiveQuadraticBaseField>,
    /// Target index for each source axis, in original source order.
    axes: Vec<usize>,
    /// Image of the source base’s first speed radical.
    first_root: RecursiveQuadraticValue,
    /// Image of the source base’s second speed radical.
    second_root: RecursiveQuadraticValue,
    /// Generator correspondences above the base, in source construction order.
    extensions: Vec<RecursiveQuadraticExtensionEmbedding>,
}

impl RecursiveQuadraticField {
    /// Build the two-radical base of an upstream-isolated root tuple.
    /// Each squared speed needs one axis per source, in source order.
    /// The caller supplies nonnegative squared speeds and establishes
    /// isolation for interval-only selections. This constructor checks local
    /// evidence and returns `Decided(None)` on a rank or evidence mismatch.
    ///
    /// Reuse an explicit point or seek a proved compact scalar witness for
    /// each remaining source. An absent witness leaves the original root and
    /// its isolator authoritative. A refused witness table or compact equation
    /// copy returns [`UncertaintyReason::StorageUnavailable`]. An unresolved
    /// source equation gives [`UncertaintyReason::Predicate`]. A stopped work
    /// scope gives [`UncertaintyReason::BudgetExhausted`]. No partial field
    /// escapes. These checks do not bound scalar arithmetic or shared allocation.
    pub fn base(
        sources: Vec<AlgebraicRootRepresentation>,
        first_speed_squared: DenseTensorPolynomial,
        second_speed_squared: DenseTensorPolynomial,
    ) -> Classification<Option<Self>> {
        use crate::classification::coefficient_storage;
        use crate::integer_interpolation::reserved_row;
        if crate::work_budget::exhaustion().is_some() {
            return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
        }
        let rank = sources.len();
        let replay = if first_speed_squared.dimensions().len() == rank
            && second_speed_squared.dimensions().len() == rank
        {
            replay_tensor_sources(&sources)
        } else {
            Err(UncertaintyReason::Unsupported)
        };
        if crate::work_budget::exhaustion().is_some() {
            return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
        }
        match replay {
            Ok(()) => {}
            Err(UncertaintyReason::Unsupported) => return Classification::Decided(None),
            Err(reason) => return Classification::Uncertain(reason),
        }
        let mut source_real_witnesses = decided!(coefficient_storage(reserved_row(rank)));
        for source in &sources {
            if crate::work_budget::exhaustion().is_some() {
                return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
            }
            let witness = if let Some(point) = source.exact_point_witness() {
                Some(point.clone())
            } else {
                decided!(coefficient_storage(
                    crate::algebraic_tensor_image::selected_root_compaction(source).transpose()
                ))
                .and_then(|root| root.exact_point_witness().cloned())
            };
            source_real_witnesses.push(witness);
        }
        if crate::work_budget::exhaustion().is_some() {
            return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
        }
        Classification::Decided(Some(Self::Base(Arc::new(RecursiveQuadraticBaseField {
            sources,
            source_real_witnesses,
            source_refinement: OnceLock::new(),
            first_speed_squared,
            second_speed_squared,
        }))))
    }

    /// Adjoins the positive square root of a caller-proved positive radicand.
    /// Returns `None` for a different field handle. This constructor checks ownership only.
    pub fn extension(&self, radicand: RecursiveQuadraticValue) -> Option<Self> {
        self.same_field(&radicand.field()).then(|| {
            Self::Extension(Arc::new(RecursiveQuadraticExtension {
                parent: self.clone(),
                radicand,
            }))
        })
    }

    /// Return the newest positive generator as `0 + 1 √r` in this field.
    /// A two-speed base has no extension generator. Use
    /// [`recursive_quadratic_base_generator`] for its two distinguished roots.
    /// Construction relies on the positivity proof required by [`Self::extension`].
    /// Refused coefficient storage and stopped work propagate as uncertainty.
    pub fn extension_generator(&self) -> Classification<Option<RecursiveQuadraticValue>> {
        generator_construction(|| {
            let Self::Extension(extension) = self else {
                return Ok(None);
            };
            extension.generator().map(Some)
        })
    }

    /// Find the oldest adjoined positive generator with this defining square
    /// and return it lifted into this tower. The radicand may belong to any
    /// shared ancestor. A foreign field or no structural match gives decided
    /// absence. Base speed radicals are outside this search.
    ///
    /// Lift each stored square into this field and compare in tower order.
    /// A difference must vanish coefficientwise. An equality that needs a selected-root
    /// predicate may therefore go unrecognized. A miss does not prove that
    /// the square root lies outside the field.
    ///
    /// The search uses stack space proportional to tower depth. Refused
    /// coefficient rows and stopped work remain uncertain, so a caller
    /// cannot mistake an interrupted lookup for permission to extend.
    /// Scalar arithmetic and shared node allocations are separately owned.
    pub fn retained_positive_square_root(
        &self,
        radicand: &RecursiveQuadraticValue,
    ) -> Classification<Option<RecursiveQuadraticValue>> {
        generator_construction(|| {
            if !self.contains_field(&radicand.field()) {
                return Ok(None);
            }
            let query = self.lift(radicand)?;
            let Some(extension) = query.matching_generator(self)? else {
                return Ok(None);
            };
            let generator = extension.generator()?;
            self.lift(&generator).map(Some)
        })
    }

    /// Whether both handles refer to the same retained base or extension.
    /// Arithmetic can then combine their coefficient representations directly.
    /// Independently constructed isomorphic fields need an explicit embedding.
    pub fn same_field(&self, other: &Self) -> bool {
        match (self, other) {
            (Self::Base(first), Self::Base(second)) => Arc::ptr_eq(first, second),
            (Self::Extension(first), Self::Extension(second)) => Arc::ptr_eq(first, second),
            (Self::Base(_), Self::Extension(_)) | (Self::Extension(_), Self::Base(_)) => false,
        }
    }

    /// Follow shared parent handles up this tower, including the current
    /// level. An independently allocated equivalent field needs an embedding.
    pub(crate) fn contains_field(&self, ancestor: &Self) -> bool {
        let mut field = self;
        while !field.same_field(ancestor) {
            let Self::Extension(extension) = field else {
                return false;
            };
            field = &extension.parent;
        }
        true
    }

    /// Borrow the dense tuple without allocating the path of positive
    /// generators. Source refinement and admission only need the base.
    pub(crate) fn retained_base(&self) -> &Arc<RecursiveQuadraticBaseField> {
        let mut current = self;
        loop {
            match current {
                Self::Base(base) => return base,
                Self::Extension(extension) => current = &extension.parent,
            }
        }
    }

    /// Returns the shared base and the extensions in parent-before-child order.
    pub fn base_and_extension_path(
        &self,
    ) -> (
        Arc<RecursiveQuadraticBaseField>,
        Vec<Arc<RecursiveQuadraticExtension>>,
    ) {
        let mut extensions = Vec::new();
        let mut field = self.clone();
        loop {
            match field {
                Self::Base(base) => {
                    extensions.reverse();
                    return (base, extensions);
                }
                Self::Extension(extension) => {
                    extensions.push(extension.clone());
                    field = extension.parent.clone();
                }
            }
        }
    }

    /// Rebuilds this tower over an independently allocated but structurally
    /// identical dense base. Every positive extension generator is replayed
    /// in order, preserving its authored root sheet and correlations.
    /// A changed base gives `Unsupported`. A refused map or coefficient
    /// copy and a work stop propagate without publishing a partial tower.
    pub fn rebased_to_equivalent_base(
        &self,
        target_base: Arc<RecursiveQuadraticBaseField>,
    ) -> Result<(Self, Vec<RecursiveQuadraticExtensionEmbedding>), UncertaintyReason> {
        check_arithmetic_work()?;
        let (source_base, source_path) = self.base_and_extension_path();
        if !recursive_quadratic_bases_equivalent(&source_base, &target_base) {
            return Err(UncertaintyReason::Unsupported);
        }
        let mut target = Self::Base(target_base.clone());
        let mut embeddings = crate::integer_interpolation::reserved_row(source_path.len())?;
        for source in source_path {
            let radicand = source
                .radicand
                .rebased_to_equivalent_base(target_base.clone(), &embeddings)?;
            let target_field = target
                .extension(radicand)
                .ok_or(UncertaintyReason::Unsupported)?;
            let Self::Extension(target_extension) = &target_field else {
                unreachable!("replaying a quadratic generator creates an extension")
            };
            embeddings.push(RecursiveQuadraticExtensionEmbedding {
                source,
                target: target_extension.clone(),
            });
            target = target_field;
        }
        Ok((target, embeddings))
    }

    /// Maps this tower into an already-existing structurally equivalent
    /// target tower. Every extension denotes the authored positive square
    /// root of its radicand, so equal recursively embedded radicands name the
    /// same generator; adjoining a second copy would introduce a spurious
    /// negative conjugate and can make a nonzero norm vanish identically.
    /// A missing prefix or a radicand difference that is not structurally
    /// zero gives `Unsupported`. Preserve arithmetic and resource failures.
    pub fn extension_embeddings_to_equivalent_tower(
        &self,
        target: &Self,
    ) -> Result<
        (
            Arc<RecursiveQuadraticBaseField>,
            Vec<RecursiveQuadraticExtensionEmbedding>,
        ),
        UncertaintyReason,
    > {
        check_arithmetic_work()?;
        let (source_base, source_path) = self.base_and_extension_path();
        let (target_base, target_path) = target.base_and_extension_path();
        if !recursive_quadratic_bases_equivalent(&source_base, &target_base)
            || source_path.len() > target_path.len()
        {
            return Err(UncertaintyReason::Unsupported);
        }
        let mut embeddings = crate::integer_interpolation::reserved_row(source_path.len())?;
        for (source, target) in source_path.into_iter().zip(target_path) {
            let mapped_radicand = source
                .radicand
                .rebased_to_equivalent_base(target_base.clone(), &embeddings)?;
            if !mapped_radicand
                .subtract(&target.radicand)?
                .is_structurally_zero()
            {
                return Err(UncertaintyReason::Unsupported);
            }
            embeddings.push(RecursiveQuadraticExtensionEmbedding { source, target });
        }
        Ok((target_base, embeddings))
    }

    /// Transport a value along a generator correspondence, then lift it
    /// through the remaining target levels. Ancestor values lift directly.
    ///
    /// For a shared base, supply the generator pairs proved by
    /// [`Self::joined_with`]. For separately allocated equivalent bases,
    /// supply the nonempty ordered map from [`Self::rebased_to_equivalent_base`]
    /// or [`Self::extension_embeddings_to_equivalent_tower`]. Pairs from
    /// [`RecursiveQuadraticForeignBaseEmbedding::extensions`] also work
    /// when they cover corresponding prefixes of equivalent bases. Check
    /// both chains and the destination before reusing the proved generator
    /// equalities. Missing correspondences or incompatible bases give
    /// `Unsupported`. Coefficient failures and work stops propagate.
    ///
    /// An empty map cannot identify a foreign base. To move between two
    /// bases without extensions, explicitly select the target with
    /// [`RecursiveQuadraticValue::rebased_to_equivalent_base`].
    pub fn embed_value(
        &self,
        value: &RecursiveQuadraticValue,
        embeddings: &[RecursiveQuadraticExtensionEmbedding],
    ) -> Result<RecursiveQuadraticValue, UncertaintyReason> {
        check_arithmetic_work()?;
        if self.contains_field(&value.field()) {
            return self.lift(value);
        }
        if let Some(first) = embeddings.first()
            && let (Self::Base(source), Self::Base(target)) =
                (&first.source.parent, &first.target.parent)
            && !Arc::ptr_eq(source, target)
        {
            // Each pair already proves equality. A slice can still splice
            // unrelated towers or end at a different target extension.
            let last = embeddings.last().ok_or(UncertaintyReason::Unsupported)?;
            if !recursive_quadratic_bases_equivalent(source, target)
                || !self.contains_field(&Self::Extension(last.target.clone()))
                || !embeddings.windows(2).all(|pair| {
                    matches!((&pair[1].source.parent, &pair[1].target.parent),
                        (Self::Extension(left), Self::Extension(right))
                            if Arc::ptr_eq(left, &pair[0].source)
                                && Arc::ptr_eq(right, &pair[0].target))
                })
            {
                return Err(UncertaintyReason::Unsupported);
            }
            if let RecursiveQuadraticValueData::Base { field, .. } = value.data.as_ref()
                && !Arc::ptr_eq(source, field)
            {
                return Err(UncertaintyReason::Unsupported);
            }
            return self.lift(&value.rebased_to_equivalent_base(target.clone(), embeddings)?);
        }
        let RecursiveQuadraticValueData::Extension {
            field,
            retained,
            radical,
            ..
        } = value.data.as_ref()
        else {
            return Err(UncertaintyReason::Unsupported);
        };
        let target = embeddings
            .iter()
            .rev()
            .find(|embedding| Arc::ptr_eq(&embedding.source, field))
            .ok_or(UncertaintyReason::Unsupported)?
            .target
            .clone();
        let retained = target.parent.embed_value(retained, embeddings)?;
        let radical = target.parent.embed_value(radical, embeddings)?;
        let mapped = RecursiveQuadraticValue::from_extension(target.clone(), retained, radical)
            .ok_or(UncertaintyReason::Unsupported)?;
        self.lift(&mapped)
    }

    /// Builds a transient tower containing both fields. Shared ancestors are
    /// retained by identity; each divergent generator of `other` is appended
    /// with its radicand embedded in the accumulating target field. A different
    /// base handle gives decided absence. Generator comparison preserves resource
    /// refusals and only reuses an existing generator after exact equality.
    #[track_caller]
    #[allow(clippy::type_complexity)]
    pub fn joined_with<C: SelectedAlgebraContext>(
        &self,
        other: &Self,
        policy: &C,
    ) -> Result<Classification<Option<(Self, Vec<RecursiveQuadraticExtensionEmbedding>)>>, C::Error>
    {
        let (first_base, first_path) = self.base_and_extension_path();
        let (second_base, second_path) = other.base_and_extension_path();
        if !Arc::ptr_eq(&first_base, &second_base) {
            return Ok(Classification::Decided(None));
        }
        let shared = first_path
            .iter()
            .zip(&second_path)
            .take_while(|(first, second)| Arc::ptr_eq(first, second))
            .count();
        let mut joined = self.clone();
        let mut embeddings = decided!(
            crate::classification::coefficient_storage(crate::integer_interpolation::reserved_row(
                second_path.len().saturating_sub(shared)
            )),
            Ok
        );
        'source_extensions: for source in second_path.into_iter().skip(shared) {
            let (_, candidates) = joined.base_and_extension_path();
            for target in candidates {
                let Some(radicand) = decided!(
                    optional_recursive_image(
                        target.parent.embed_value(&source.radicand, &embeddings)
                    ),
                    Ok
                ) else {
                    continue;
                };
                if radicand.is_stored_equivalent_to(&target.radicand) {
                    #[cfg(test)]
                    if std::env::var_os("HYPERCURVE_DEBUG_CHORD_PAIR_SIDES").is_some() {
                        let caller = std::panic::Location::caller();
                        eprintln!(
                            "recursive field join bounded equality caller={}:{} source-depth={} target-depth={}",
                            caller.file(),
                            caller.line(),
                            source.parent.base_and_extension_path().1.len() + 1,
                            target.parent.base_and_extension_path().1.len() + 1,
                        );
                    }
                    embeddings.push(RecursiveQuadraticExtensionEmbedding { source, target });
                    continue 'source_extensions;
                }
                let Some(difference) = decided!(
                    optional_recursive_image(radicand.subtract(&target.radicand)),
                    Ok
                ) else {
                    continue;
                };
                #[cfg(test)]
                if std::env::var_os("HYPERCURVE_DEBUG_CHORD_PAIR_SIDES").is_some()
                    && !difference.is_structurally_zero()
                {
                    let caller = std::panic::Location::caller();
                    let interval = |value: &RecursiveQuadraticValue| {
                        value.interval(64, Some(-128)).map(|interval| {
                            (interval.lower.to_f64_lossy(), interval.upper.to_f64_lossy())
                        })
                    };
                    eprintln!(
                        "recursive field join equality caller={}:{} source-depth={} target-depth={} source={:?} target={:?} difference={:?}",
                        caller.file(),
                        caller.line(),
                        source.parent.base_and_extension_path().1.len() + 1,
                        target.parent.base_and_extension_path().1.len() + 1,
                        interval(&radicand),
                        interval(&target.radicand),
                        interval(&difference),
                    );
                }
                // An approximate equality may answer a terminal predicate, but
                // cannot identify generators in a reusable exact field.
                let sign = crate::decided!(difference.generator_difference_sign(policy)?, Ok);
                if sign == RealSign::Zero {
                    embeddings.push(RecursiveQuadraticExtensionEmbedding { source, target });
                    continue 'source_extensions;
                }
            }
            let Some(radicand) = decided!(
                optional_recursive_image(joined.embed_value(&source.radicand, &embeddings)),
                Ok
            ) else {
                return Ok(Classification::Decided(None));
            };
            let Some(target_field) = joined.extension(radicand) else {
                return Ok(Classification::Decided(None));
            };
            let Self::Extension(target) = &target_field else {
                unreachable!("adjoining a quadratic generator returns an extension field")
            };
            embeddings.push(RecursiveQuadraticExtensionEmbedding {
                source,
                target: target.clone(),
            });
            joined = target_field;
        }
        Ok(Classification::Decided(Some((joined, embeddings))))
    }

    /// Embed the scalar with zero radical coefficients at every level.
    /// A stored rational zero shares one parent value between the two
    /// coefficients at each extension. Other scalars keep a separate
    /// zero radical coefficient. Propagate refused rows and stopped work.
    pub fn constant(&self, value: Real) -> Result<RecursiveQuadraticValue, UncertaintyReason> {
        check_arithmetic_work()?;
        match self {
            Self::Base(field) => {
                let polynomial = constant_coefficient(field.sources.len(), value)
                    .ok_or(UncertaintyReason::StorageUnavailable)?;
                // A constant has no selected-axis factor to reduce. Sending
                // every zero coefficient introduced by a tower lift through
                // dense tuple reduction can dominate an otherwise linear
                // recursive predicate without changing its normal form.
                Ok(RecursiveQuadraticValue {
                    data: Arc::new(RecursiveQuadraticValueData::Base {
                        field: field.clone(),
                        expression: TwoSquareRootExpression::from_rational(polynomial)?,
                        real_witness: std::sync::OnceLock::new(),
                    }),
                })
            }
            Self::Extension(field) => {
                let is_zero = value
                    .exact_rational_ref()
                    .is_some_and(|value| value.is_zero());
                let retained = field.parent.constant(value)?;
                let radical = if is_zero {
                    retained.clone()
                } else {
                    field.parent.constant(Real::zero())?
                };
                RecursiveQuadraticValue::from_extension(field.clone(), retained, radical)
                    .ok_or(UncertaintyReason::Unsupported)
            }
        }
    }

    /// Includes a value from this field or a shared ancestor with zero coefficients
    /// on every added generator. An unrelated tower gives `Unsupported`.
    /// Preserve denied work and zero coefficient storage. A value already here shares its storage.
    pub fn lift(
        &self,
        value: &RecursiveQuadraticValue,
    ) -> Result<RecursiveQuadraticValue, UncertaintyReason> {
        check_arithmetic_work()?;
        if self.same_field(&value.field()) {
            return Ok(value.clone());
        }
        let Self::Extension(field) = self else {
            return Err(UncertaintyReason::Unsupported);
        };
        let retained = field.parent.lift(value)?;
        let radical = field.parent.constant(Real::zero())?;
        RecursiveQuadraticValue::from_extension(field.clone(), retained, radical)
            .ok_or(UncertaintyReason::Unsupported)
    }

    /// Import the first matching base axis, keeping all repeated axes
    /// and positive radicals in their original order. Match source identities
    /// as in [`recursive_quadratic_source_union`]. When that proof supplies
    /// a point missing from the base, retain it on the imported value.
    /// The original field, its source intervals and other values stay unchanged.
    ///
    /// Only a missing axis gives decided absence. Preserve a failed
    /// source union, a refused power or lift row, an unresolved reduction
    /// or stopped work as uncertainty.
    pub fn retained_root_value(
        &self,
        source: &AlgebraicRootRepresentation,
    ) -> Classification<Option<RecursiveQuadraticValue>> {
        let base = self.retained_base();
        let (sources, source_axes, target_axes) = decided!(recursive_quadratic_source_union(
            &base.sources,
            std::slice::from_ref(source),
        ));
        let Some(axis) = source_axes.iter().position(|axis| *axis == target_axes[0]) else {
            return Classification::Decided(None);
        };
        // A matching source gives a valid axis. Only row storage can fail.
        let Some(polynomial) = DenseTensorPolynomial::from_axis_polynomial(
            base.sources.len(),
            axis,
            &[Real::zero(), Real::one()],
        ) else {
            return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
        };
        let value = decided!(lift_base_polynomial(self, polynomial));
        if base.source_real_witnesses[axis].is_none()
            && let Some(point) = sources[target_axes[0]].exact_point_witness()
        {
            let _ = value.witness_cache().set(point.clone());
        }
        if crate::work_budget::exhaustion().is_some() {
            return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
        }
        Classification::Decided(Some(value))
    }

    /// Forms a retained term plus a multiple of the extension generator. Both
    /// coefficients must belong to its immediate parent. A base or mismatched coefficient gives `None`.
    pub fn element(
        &self,
        retained: RecursiveQuadraticValue,
        radical: RecursiveQuadraticValue,
    ) -> Option<RecursiveQuadraticValue> {
        let Self::Extension(field) = self else {
            return None;
        };
        RecursiveQuadraticValue::from_extension(field.clone(), retained, radical)
    }
}

impl RecursiveQuadraticValue {
    /// Search a shared prefix of the query's tower from oldest to newest.
    /// The square of the basis element is its defining radicand lifted into
    /// the query field. Compare there to preserve the order of coefficient
    /// zero checks. Subtraction within this field preserves the reduced
    /// degree bounds on every source axis.
    fn matching_generator<'a>(
        &self,
        prefix: &'a RecursiveQuadraticField,
    ) -> Result<Option<&'a Arc<RecursiveQuadraticExtension>>, UncertaintyReason> {
        let RecursiveQuadraticField::Extension(extension) = prefix else {
            return Ok(None);
        };
        if let Some(found) = self.matching_generator(&extension.parent)? {
            return Ok(Some(found));
        }
        crate::work_budget::check_work().map_err(|_| UncertaintyReason::BudgetExhausted)?;
        let difference = self
            .field()
            .lift(&extension.radicand)
            .and_then(|square| square.subtract(self))?;
        Ok(difference.is_structurally_zero().then_some(extension))
    }

    /// Removes a positive common rational coefficient scale from a tuple
    /// used projectively or for signs. Selected fields and radical generators
    /// remain identical; existing scalar witnesses receive the same scale.
    /// If normalization is unavailable, every value stays unchanged,
    /// including its shared identity and cached scalar witness.
    /// A refused reservation for coefficient rows, sharing tables or the
    /// replacement tuple returns an error before any input is replaced.
    /// Scalar arithmetic and shared node allocation remain infallible APIs.
    pub fn normalize_positive_scale(
        values: &mut [Self],
    ) -> Result<(), std::collections::TryReserveError> {
        use crate::integer_interpolation::reserved_row;
        use crate::root_isolation::copy_row;
        use std::collections::TryReserveError;

        /// Collect exact rational coefficients once per shared value node in traversal order.
        fn collect<'a>(
            value: &'a RecursiveQuadraticValue,
            coefficients: &mut Vec<&'a HyperRational>,
            visited: &mut std::collections::HashSet<usize>,
        ) -> Result<bool, TryReserveError> {
            let identity = Arc::as_ptr(&value.data) as usize;
            if visited.contains(&identity) {
                return Ok(true);
            }
            visited.try_reserve(1)?;
            visited.insert(identity);
            match value.data.as_ref() {
                RecursiveQuadraticValueData::Base { expression, .. } => {
                    for polynomial in [
                        &expression.rational,
                        &expression.first,
                        &expression.second,
                        &expression.product,
                    ] {
                        for coefficient in polynomial.coefficients() {
                            let Some(rational) = coefficient.exact_rational_ref() else {
                                return Ok(false);
                            };
                            coefficients.try_reserve(1)?;
                            coefficients.push(rational);
                        }
                    }
                }
                RecursiveQuadraticValueData::Extension {
                    retained, radical, ..
                } => {
                    if collect(retained, coefficients, visited)? {
                        return collect(radical, coefficients, visited);
                    }
                    return Ok(false);
                }
            }
            Ok(true)
        }

        /// Rebuild each shared node once from normalized integer coefficients, rescaling any cached witness.
        fn rebuild(
            value: &RecursiveQuadraticValue,
            coefficients: &mut impl Iterator<Item = num::BigInt>,
            scale: &Real,
            memo: &mut std::collections::HashMap<usize, RecursiveQuadraticValue>,
        ) -> Result<RecursiveQuadraticValue, TryReserveError> {
            let identity = Arc::as_ptr(&value.data) as usize;
            if let Some(value) = memo.get(&identity) {
                return Ok(value.clone());
            }
            // Reuse only an already known scalar projection. Its positive
            // rescaling preserves selected-root identity and refinements;
            // absent witnesses remain demand-driven.
            let real_witness = value
                .cached_real_witness()
                .map(|witness| witness * scale)
                .map_or_else(OnceLock::new, OnceLock::from);
            let data = match value.data.as_ref() {
                RecursiveQuadraticValueData::Base {
                    field, expression, ..
                } => {
                    let mut polynomial =
                        |source: &DenseTensorPolynomial| -> Result<_, TryReserveError> {
                            let dimensions = copy_row(source.dimensions())?;
                            let count = source.coefficients().len();
                            let mut row = reserved_row(count)?;
                            row.extend(
                                coefficients
                                    .take(count)
                                    .map(HyperRational::from_bigint)
                                    .map(Real::new),
                            );
                            Ok(DenseTensorPolynomial::try_new(dimensions, row)
                            .expect("one primitive integer per coefficient preserves the validated tensor shape"))
                        };
                    // A scalar multiple preserves every existing source-
                    // quotient reduction; no new polynomial replay is needed.
                    RecursiveQuadraticValueData::Base {
                        field: field.clone(),
                        expression: TwoSquareRootExpression {
                            rational: polynomial(&expression.rational)?,
                            first: polynomial(&expression.first)?,
                            second: polynomial(&expression.second)?,
                            product: polynomial(&expression.product)?,
                        },
                        real_witness,
                    }
                }
                RecursiveQuadraticValueData::Extension {
                    field,
                    retained,
                    radical,
                    ..
                } => RecursiveQuadraticValueData::Extension {
                    field: field.clone(),
                    retained: rebuild(retained, coefficients, scale, memo)?,
                    radical: rebuild(radical, coefficients, scale, memo)?,
                    real_witness,
                },
            };
            let result = RecursiveQuadraticValue {
                data: Arc::new(data),
            };
            memo.try_reserve(1)?;
            memo.insert(identity, result.clone());
            Ok(result)
        }

        let mut coefficients = Vec::new();
        let mut visited = std::collections::HashSet::new();
        for value in values.iter() {
            if !collect(value, &mut coefficients, &mut visited)? {
                return Ok(());
            }
        }
        let mut normalized = Vec::new();
        HyperRational::write_primitive_bigint_ratio(&coefficients, &mut normalized)?;
        // A nonzero coefficient identifies the common scale. An unchanged
        // tuple keeps every shared value and its retained scalar witness.
        let Some((source, target)) = coefficients
            .iter()
            .zip(&normalized)
            .find(|(source, _)| !source.is_zero())
        else {
            return Ok(());
        };
        let target = HyperRational::from_bigint(target.clone());
        if **source == target {
            return Ok(());
        }
        let scale = Real::new(target / *source);
        let mut normalized = normalized.into_iter();
        let mut memo = std::collections::HashMap::new();
        let mut result = reserved_row(values.len())?;
        for value in values.iter() {
            result.push(rebuild(value, &mut normalized, &scale, &mut memo)?);
        }
        debug_assert!(normalized.next().is_none());
        values.clone_from_slice(&result);
        Ok(())
    }

    /// Embed four owned coefficient tensors in this selected base, reusing
    /// rows already reduced on every axis. Check all ranks before computing
    /// the first remainder. Incompatible ranks give [`UncertaintyReason::Unsupported`].
    /// A failed reduction preserves its original cause, including work or
    /// storage refusal. No partial value enters the field.
    pub fn from_base(
        field: Arc<RecursiveQuadraticBaseField>,
        expression: TwoSquareRootExpression<DenseTensorPolynomial>,
    ) -> Result<Self, UncertaintyReason> {
        let rank = field.sources.len();
        if ![
            &expression.rational,
            &expression.first,
            &expression.second,
            &expression.product,
        ]
        .iter()
        .all(|polynomial| polynomial.dimensions().len() == rank)
        {
            return Err(UncertaintyReason::Unsupported);
        }
        let expression = expression.reduced_at_source_tuple(&field.sources)?;
        Ok(Self {
            data: Arc::new(RecursiveQuadraticValueData::Base {
                field,
                expression,
                real_witness: std::sync::OnceLock::new(),
            }),
        })
    }

    /// Attach both coefficients to this generator only if they belong to its immediate parent.
    pub fn from_extension(
        field: Arc<RecursiveQuadraticExtension>,
        retained: Self,
        radical: Self,
    ) -> Option<Self> {
        (field.parent.same_field(&retained.field()) && field.parent.same_field(&radical.field()))
            .then(|| Self {
                data: Arc::new(RecursiveQuadraticValueData::Extension {
                    field,
                    retained,
                    radical,
                    real_witness: std::sync::OnceLock::new(),
                }),
            })
    }

    /// Clone the defining field handle, preserving identity for arithmetic and lifting.
    pub fn field(&self) -> RecursiveQuadraticField {
        match self.data.as_ref() {
            RecursiveQuadraticValueData::Base { field, .. } => {
                RecursiveQuadraticField::Base(field.clone())
            }
            RecursiveQuadraticValueData::Extension { field, .. } => {
                RecursiveQuadraticField::Extension(field.clone())
            }
        }
    }

    /// Try to certify equal values from shared storage, corresponding
    /// coefficients in one field, or exact scalar witnesses. The witness
    /// comparison can succeed across independently constructed fields.
    /// Use [`RecursiveQuadraticField::same_field`] to decide whether the
    /// coordinates can be combined directly. A negative result here leaves
    /// equality undecided. Work can include recursive coefficient comparisons
    /// and reconstruction of exact witnesses.
    pub fn is_stored_equivalent_to(&self, other: &Self) -> bool {
        if self.shares_storage(other) {
            return true;
        }
        let real_is_boundedly_equivalent = |first: &Real, second: &Real| {
            first == second
                || match (
                    first.exact_rational_normal_form(),
                    second.exact_rational_normal_form(),
                ) {
                    (Some(first), Some(second)) => first == second,
                    _ => (first - second)
                        .exact_rational_normal_form()
                        .is_some_and(|difference| difference.is_zero()),
                }
        };
        let polynomial_is_boundedly_equivalent =
            |first: &DenseTensorPolynomial, second: &DenseTensorPolynomial| {
                first.dimensions() == second.dimensions()
                    && first.coefficients().len() == second.coefficients().len()
                    && first
                        .coefficients()
                        .iter()
                        .zip(second.coefficients())
                        .all(|(first, second)| real_is_boundedly_equivalent(first, second))
            };
        let stored_equivalent = match (self.data.as_ref(), other.data.as_ref()) {
            (
                RecursiveQuadraticValueData::Base {
                    field, expression, ..
                },
                RecursiveQuadraticValueData::Base {
                    field: other_field,
                    expression: other,
                    ..
                },
            ) => {
                Arc::ptr_eq(field, other_field)
                    && polynomial_is_boundedly_equivalent(&expression.rational, &other.rational)
                    && polynomial_is_boundedly_equivalent(&expression.first, &other.first)
                    && polynomial_is_boundedly_equivalent(&expression.second, &other.second)
                    && polynomial_is_boundedly_equivalent(&expression.product, &other.product)
            }
            (
                RecursiveQuadraticValueData::Extension {
                    field,
                    retained,
                    radical,
                    ..
                },
                RecursiveQuadraticValueData::Extension {
                    field: other_field,
                    retained: other_retained,
                    radical: other_radical,
                    ..
                },
            ) => {
                Arc::ptr_eq(field, other_field)
                    && retained.is_stored_equivalent_to(other_retained)
                    && radical.is_stored_equivalent_to(other_radical)
            }
            _ => false,
        };
        if stored_equivalent {
            return true;
        }
        let (Some(first), Some(second)) = (
            self.exact_real_value_with_retained_witnesses(),
            other.exact_real_value_with_retained_witnesses(),
        ) else {
            return false;
        };
        let difference = &first - &second;
        let equivalent = first == second
            || difference
                .exact_rational_normal_form()
                .is_some_and(|difference| difference.is_zero())
            || difference.zero_status() == ZeroKnowledge::Zero;
        #[cfg(feature = "dispatch-trace")]
        if equivalent {
            hyperreal::dispatch_trace::record(
                "hypersolve",
                "recursive-field-generator-equality",
                "compact-real-witness",
            );
        }
        equivalent
    }

    /// Rebuild coordinates on a structurally equivalent base. Each occupied
    /// level needs a proved generator pair and its coefficients must map
    /// into the target generator's parent. Missing pairs, a different base
    /// or incompatible parent handles give `Unsupported`. Work and storage failures propagate. The returned value stays
    /// at its mapped level, without lifting to any later generator.
    pub fn rebased_to_equivalent_base(
        &self,
        target_base: Arc<RecursiveQuadraticBaseField>,
        embeddings: &[RecursiveQuadraticExtensionEmbedding],
    ) -> Result<Self, UncertaintyReason> {
        check_arithmetic_work()?;
        match self.data.as_ref() {
            RecursiveQuadraticValueData::Base {
                field, expression, ..
            } => {
                recursive_quadratic_bases_equivalent(field, &target_base)
                    .then_some(())
                    .ok_or(UncertaintyReason::Unsupported)?;
                Self::from_base(
                    target_base,
                    expression
                        .checked_copy()
                        .ok_or(UncertaintyReason::StorageUnavailable)?,
                )
            }
            RecursiveQuadraticValueData::Extension {
                field,
                retained,
                radical,
                ..
            } => {
                let target = embeddings
                    .iter()
                    .find(|embedding| Arc::ptr_eq(&embedding.source, field))
                    .ok_or(UncertaintyReason::Unsupported)?
                    .target
                    .clone();
                Self::from_extension(
                    target,
                    retained.rebased_to_equivalent_base(target_base.clone(), embeddings)?,
                    radical.rebased_to_equivalent_base(target_base, embeddings)?,
                )
                .ok_or(UncertaintyReason::Unsupported)
            }
        }
    }

    /// Compare magnitudes in a quadratic extension by forming
    /// `self² − radical² * radicand` in the common parent field.
    /// Its sign resolves opposing terms only after both signs and
    /// the selected positive root have been established.
    fn squared_magnitude_difference(
        &self,
        radical: &Self,
        radicand: &Self,
    ) -> Result<Self, UncertaintyReason> {
        self.square()?
            .subtract(&radical.square()?.multiply(radicand)?)
    }

    /// Add matching coordinates in a shared field. A stored zero preserves the other
    /// value handle. Incompatible fields give `Unsupported`. Preserve the first
    /// storage, work or source reduction failure.
    pub fn add(&self, other: &Self) -> Result<Self, UncertaintyReason> {
        check_arithmetic_work()?;
        if !self.field().same_field(&other.field()) {
            return Err(UncertaintyReason::Unsupported);
        }
        if self.is_coefficientwise_stored_zero() {
            return Ok(other.clone());
        }
        if other.is_coefficientwise_stored_zero() {
            return Ok(self.clone());
        }
        match (self.data.as_ref(), other.data.as_ref()) {
            (
                RecursiveQuadraticValueData::Base {
                    field, expression, ..
                },
                RecursiveQuadraticValueData::Base {
                    field: other_field,
                    expression: other,
                    ..
                },
            ) if Arc::ptr_eq(field, other_field) => {
                Self::from_base(field.clone(), expression.add(other)?)
            }
            (
                RecursiveQuadraticValueData::Extension {
                    field,
                    retained,
                    radical,
                    ..
                },
                RecursiveQuadraticValueData::Extension {
                    field: other_field,
                    retained: other_retained,
                    radical: other_radical,
                    ..
                },
            ) if Arc::ptr_eq(field, other_field) => Self::from_extension(
                field.clone(),
                retained.add(other_retained)?,
                radical.add(other_radical)?,
            )
            .ok_or(UncertaintyReason::Unsupported),
            _ => Err(UncertaintyReason::Unsupported),
        }
    }

    /// Subtract in a shared field, preserving the left value for a stored zero subtrahend.
    pub fn subtract(&self, other: &Self) -> Result<Self, UncertaintyReason> {
        check_arithmetic_work()?;
        if !self.field().same_field(&other.field()) {
            return Err(UncertaintyReason::Unsupported);
        }
        if other.is_coefficientwise_stored_zero() {
            return Ok(self.clone());
        }
        self.add(&other.scale(&Real::from(-1_i8))?)
    }

    /// Multiply every coefficient by the scalar. Rational zero yields the field zero
    /// and rational one preserves the original shared value. Both shortcuts
    /// poll work. A failed tensor scale or source reduction keeps its reason.
    pub fn scale(&self, scale: &Real) -> Result<Self, UncertaintyReason> {
        check_arithmetic_work()?;
        if scale
            .exact_rational_ref()
            .is_some_and(|value| value.is_zero())
        {
            return self.field().constant(Real::zero());
        }
        if scale
            .exact_rational_ref()
            .is_some_and(|value| value.is_one())
        {
            return Ok(self.clone());
        }
        match self.data.as_ref() {
            RecursiveQuadraticValueData::Base {
                field, expression, ..
            } => Self::from_base(field.clone(), expression.scale(scale)?),
            RecursiveQuadraticValueData::Extension {
                field,
                retained,
                radical,
                ..
            } => Self::from_extension(field.clone(), retained.scale(scale)?, radical.scale(scale)?)
                .ok_or(UncertaintyReason::Unsupported),
        }
    }

    /// Multiply in the shared field, reducing products of radical generators by their
    /// radicands. Incompatible fields give `Unsupported`. Preserve the first
    /// storage, work or source reduction failure.
    pub fn multiply(&self, other: &Self) -> Result<Self, UncertaintyReason> {
        check_arithmetic_work()?;
        if !self.field().same_field(&other.field()) {
            return Err(UncertaintyReason::Unsupported);
        }
        if self.is_coefficientwise_stored_zero() {
            return Ok(self.clone());
        }
        if other.is_coefficientwise_stored_zero() {
            return Ok(other.clone());
        }
        if self.is_coefficientwise_stored_one() {
            return Ok(other.clone());
        }
        if other.is_coefficientwise_stored_one() {
            return Ok(self.clone());
        }
        if self.shares_storage(other) {
            return self.square();
        }
        match (self.data.as_ref(), other.data.as_ref()) {
            (
                RecursiveQuadraticValueData::Base {
                    field, expression, ..
                },
                RecursiveQuadraticValueData::Base {
                    field: other_field,
                    expression: other,
                    ..
                },
            ) if Arc::ptr_eq(field, other_field) => Self::from_base(
                field.clone(),
                expression.multiply(
                    other,
                    &field.first_speed_squared,
                    &field.second_speed_squared,
                )?,
            ),
            (
                RecursiveQuadraticValueData::Extension {
                    field,
                    retained,
                    radical,
                    ..
                },
                RecursiveQuadraticValueData::Extension {
                    field: other_field,
                    retained: other_retained,
                    radical: other_radical,
                    ..
                },
            ) if Arc::ptr_eq(field, other_field) => {
                let retained_product = retained.multiply(other_retained)?;
                let radical_product = radical.multiply(other_radical)?.multiply(&field.radicand)?;
                let retained = retained_product.add(&radical_product)?;
                let radical = self.extension_cross_term(other)?;
                Self::from_extension(field.clone(), retained, radical)
                    .ok_or(UncertaintyReason::Unsupported)
            }
            _ => Err(UncertaintyReason::Unsupported),
        }
    }

    /// Return the parent-field coefficient of the generator in a product. Both
    /// factors must belong to the same extension. Base or unrelated values give `Unsupported`.
    /// Propagate the first failed parent operation.
    pub fn extension_cross_term(&self, other: &Self) -> Result<Self, UncertaintyReason> {
        check_arithmetic_work()?;
        let (
            RecursiveQuadraticValueData::Extension {
                field,
                retained,
                radical,
                ..
            },
            RecursiveQuadraticValueData::Extension {
                field: other_field,
                retained: other_retained,
                radical: other_radical,
                ..
            },
        ) = (self.data.as_ref(), other.data.as_ref())
        else {
            return Err(UncertaintyReason::Unsupported);
        };
        if !Arc::ptr_eq(field, other_field) {
            return Err(UncertaintyReason::Unsupported);
        }
        retained
            .multiply(other_radical)?
            .add(&radical.multiply(other_retained)?)
    }

    /// Square the two-term or four-term representation using its own radicands,
    /// retaining the original handle for a stored zero or unit. Check work
    /// before either shortcut and propagate the first coefficient failure.
    pub fn square(&self) -> Result<Self, UncertaintyReason> {
        check_arithmetic_work()?;
        if self.is_coefficientwise_stored_zero() || self.is_coefficientwise_stored_one() {
            return Ok(self.clone());
        }
        match self.data.as_ref() {
            RecursiveQuadraticValueData::Base {
                field, expression, ..
            } => Self::from_base(
                field.clone(),
                expression.square(&field.first_speed_squared, &field.second_speed_squared)?,
            ),
            RecursiveQuadraticValueData::Extension {
                field,
                retained,
                radical,
                ..
            } => Self::from_extension(
                field.clone(),
                retained
                    .square()?
                    .add(&radical.square()?.multiply(&field.radicand)?)?,
                retained.multiply(radical)?.scale(&Real::from(2_i8))?,
            )
            .ok_or(UncertaintyReason::Unsupported),
        }
    }

    /// Check retained coefficients before radical coefficients, stopping
    /// at the first failed base test. Identical sibling handles refer to
    /// the same immutable expression, so one check covers both positions.
    /// Follow this shared chain without recursion or a visited set. Distinct
    /// branches can still share deeper descendants and revisit them.
    fn all_base_expressions(
        &self,
        check: impl Fn(&TwoSquareRootExpression<DenseTensorPolynomial>) -> bool + Copy,
    ) -> bool {
        let mut value = self;
        loop {
            match value.data.as_ref() {
                RecursiveQuadraticValueData::Base { expression, .. } => return check(expression),
                RecursiveQuadraticValueData::Extension {
                    retained, radical, ..
                } => {
                    if !retained.shares_storage(radical) && !retained.all_base_expressions(check) {
                        return false;
                    }
                    value = radical;
                }
            }
        }
    }

    /// Require a zero proof from [`Real::zero_status`] for every scalar
    /// coefficient, including the four base terms. A shared pair needs
    /// only one proof. An unknown scalar or cancellation that depends
    /// on the selected roots can give `false` even when the value is zero.
    pub fn is_structurally_zero(&self) -> bool {
        self.all_base_expressions(|expression| {
            [
                &expression.rational,
                &expression.first,
                &expression.second,
                &expression.product,
            ]
            .into_iter()
            .all(|polynomial| {
                polynomial
                    .coefficients()
                    .iter()
                    .all(|coefficient| coefficient.zero_status() == ZeroKnowledge::Zero)
            })
        })
    }

    /// Check for stored rational zeros throughout the tower without
    /// consulting scalar sign or witness caches. For a shared constant
    /// zero this visits one node per level and checks the base once.
    /// A negative answer leaves structural and selected-root proofs open.
    pub fn is_coefficientwise_stored_zero(&self) -> bool {
        self.all_base_expressions(TwoSquareRootExpression::is_stored_zero)
    }

    /// Recognize a stored unit with zero radical terms recursively, without deciding other algebraic identities.
    pub fn is_coefficientwise_stored_one(&self) -> bool {
        match self.data.as_ref() {
            RecursiveQuadraticValueData::Base { expression, .. } => expression.is_stored_one(),
            RecursiveQuadraticValueData::Extension {
                retained, radical, ..
            } => {
                retained.is_coefficientwise_stored_one() && radical.is_coefficientwise_stored_zero()
            }
        }
    }

    /// Whether both handles share the same coefficients and scalar cache.
    /// Independently allocated values can still be mathematically equal.
    pub fn shares_storage(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.data, &other.data)
    }

    /// Borrow `(a, b)` for an extension value `a + b * sqrt(radicand)`.
    /// Both coefficients belong to the immediate parent. A base value
    /// has no such decomposition, even when one of its speed terms is zero.
    pub fn extension_coefficients(&self) -> Option<(&Self, &Self)> {
        match self.data.as_ref() {
            RecursiveQuadraticValueData::Base { .. } => None,
            RecursiveQuadraticValueData::Extension {
                retained, radical, ..
            } => Some((retained, radical)),
        }
    }

    /// Inspect the shared scalar witness without evaluating any coefficients.
    /// A vacant cache leaves representability open. To attempt reconstruction,
    /// use [`Self::exact_real_value_with_retained_witnesses`].
    pub fn cached_real_witness(&self) -> Option<&Real> {
        self.witness_cache().get()
    }

    /// Only publish scalars derived from these coordinates. Returning the
    /// cell to a caller would let it replace a proof on every clone.
    fn witness_cache(&self) -> &OnceLock<Real> {
        match self.data.as_ref() {
            RecursiveQuadraticValueData::Base { real_witness, .. }
            | RecursiveQuadraticValueData::Extension { real_witness, .. } => real_witness,
        }
    }

    /// Retains a canonical `Real` when every generator used by this value has
    /// an exact witness. Shared values reuse the same scalar construction and
    /// its refinements; unused generators impose no reconstruction requirement.
    /// The complete selected field remains available for algebraic replay.
    pub fn exact_real_value_with_retained_witnesses(&self) -> Option<Real> {
        let cache = self.witness_cache();
        if let Some(value) = cache.get() {
            return Some(value.clone());
        }
        let value = self.compute_exact_real_witness()?;
        let _ = cache.set(value);
        cache.get().cloned()
    }

    /// Recompute from the contributing axes and radicals, bypassing this
    /// value's own cache. A point proved only during a later axis import
    /// can be available through [`Self::exact_real_value_with_retained_witnesses`]
    /// even when the original base lacks it. Returns `None` if a required
    /// witness or real square root is unavailable.
    pub fn compute_exact_real_witness(&self) -> Option<Real> {
        /// Evaluate a dense row-major tensor using the scalar witnesses for its contributing axes.
        fn tensor_value(
            polynomial: &DenseTensorPolynomial,
            values: &[Option<Real>],
        ) -> Option<Real> {
            let dimensions = polynomial.dimensions();
            if dimensions.len() != values.len() {
                return None;
            }
            /// Apply Horner evaluation on one axis. An unwitnessed axis can be skipped
            /// when all its positive-power coefficient blocks contain only stored rational zeros.
            fn evaluate_axis(
                polynomial: &DenseTensorPolynomial,
                values: &[Option<Real>],
                axis: usize,
                base_index: usize,
            ) -> Option<Real> {
                if axis == values.len() {
                    return polynomial.coefficients().get(base_index).cloned();
                }
                if polynomial.dimensions()[axis] == 1 {
                    return evaluate_axis(polynomial, values, axis + 1, base_index);
                }
                let stride = polynomial.dimensions()[axis + 1..]
                    .iter()
                    .try_fold(1_usize, |stride, dimension| stride.checked_mul(*dimension))?;
                let Some(value) = values[axis].as_ref() else {
                    // Positive powers with stored zero coefficients do not
                    // depend on this generator, even when the tensor retains
                    // its full axis dimension after selected-root reduction.
                    let start = base_index.checked_add(stride)?;
                    let end = base_index
                        .checked_add(polynomial.dimensions()[axis].checked_mul(stride)?)?;
                    if polynomial
                        .coefficients()
                        .get(start..end)?
                        .iter()
                        .all(|coefficient| {
                            coefficient
                                .exact_rational_ref()
                                .is_some_and(|value| value.is_zero())
                        })
                    {
                        return evaluate_axis(polynomial, values, axis + 1, base_index);
                    }
                    return None;
                };
                let mut result = Real::zero();
                for power in (0..polynomial.dimensions()[axis]).rev() {
                    result = result * value
                        + evaluate_axis(
                            polynomial,
                            values,
                            axis + 1,
                            base_index.checked_add(power.checked_mul(stride)?)?,
                        )?;
                }
                Some(result)
            }
            evaluate_axis(polynomial, values, 0, 0)
        }

        match self.data.as_ref() {
            RecursiveQuadraticValueData::Base {
                field, expression, ..
            } => {
                let evaluate = |polynomial| tensor_value(polynomial, &field.source_real_witnesses);
                let mut value = evaluate(&expression.rational)?;
                let mut roots = [None, None];
                for (coefficient, generators) in [
                    (&expression.first, [true, false]),
                    (&expression.second, [false, true]),
                    (&expression.product, [true, true]),
                ] {
                    if dense_tensor_is_stored_zero(coefficient) {
                        continue;
                    }
                    let mut term = evaluate(coefficient)?;
                    if term
                        .exact_rational_ref()
                        .is_some_and(|value| value.is_zero())
                    {
                        continue;
                    }
                    for (index, (used, radicand)) in generators
                        .into_iter()
                        .zip([&field.first_speed_squared, &field.second_speed_squared])
                        .enumerate()
                    {
                        if used {
                            let root = match &roots[index] {
                                Some(root) => root,
                                None => roots[index].insert(evaluate(radicand)?.sqrt().ok()?),
                            };
                            term *= root;
                        }
                    }
                    value += term;
                }
                Some(value)
            }
            RecursiveQuadraticValueData::Extension {
                field,
                retained,
                radical,
                ..
            } => {
                let retained = retained.exact_real_value_with_retained_witnesses()?;
                let radical = radical.exact_real_value_with_retained_witnesses()?;
                if radical
                    .exact_rational_ref()
                    .is_some_and(|value| value.is_zero())
                {
                    return Some(retained);
                }
                Some(
                    retained
                        + radical
                            * field
                                .radicand
                                .exact_real_value_with_retained_witnesses()?
                                .sqrt()
                                .ok()?,
                )
            }
        }
    }

    /// Bound the value and its radicals over the same retained tuple.
    /// Request cumulative source bisections and optionally set the dyadic
    /// precision of the coefficient bounds. Use `None` for default bounds.
    /// An unavailable enclosure gives `Unsupported`. Refused work and
    /// storage retain their own reasons, including on a cached selection.
    pub fn interval(
        &self,
        refinement_steps: usize,
        coefficient_precision: Option<i32>,
    ) -> Result<RealInterval, UncertaintyReason> {
        let sources = self.field().retained_base().source_box(refinement_steps)?;
        self.interval_on_admitted_sources(&sources, coefficient_precision, false)
    }

    /// Enclose the value over an already refined box in base-axis order.
    /// Each supplied root must select the same value as its retained axis,
    /// even if their equations differ. A wrong rank or unproved match gives
    /// `Unsupported`. A refused comparison or enclosure keeps its own reason.
    ///
    /// With `use_real_witnesses`, correlated exact values may supply a
    /// singleton. Otherwise evaluate the coefficient intervals over the box.
    /// The optional precision exponent controls scalar enclosures only.
    pub fn interval_over_source_box(
        &self,
        sources: &[AlgebraicRootRepresentation],
        coefficient_precision: Option<i32>,
        use_real_witnesses: bool,
    ) -> Result<RealInterval, UncertaintyReason> {
        self.verify_source_box(sources)?;
        self.interval_on_admitted_sources(sources, coefficient_precision, use_real_witnesses)
    }

    /// Check the complete ordered base tuple before evaluating any component.
    /// Walk parent links without constructing the extension path. Reject a
    /// mismatched or unproved box, but preserve denied work and storage so
    /// callers cannot bypass either by falling back to the original tuple.
    fn verify_source_box(
        &self,
        sources: &[AlgebraicRootRepresentation],
    ) -> Result<(), UncertaintyReason> {
        if crate::work_budget::exhaustion().is_some() {
            return Err(UncertaintyReason::BudgetExhausted);
        }
        let field = self.field();
        let base = field.retained_base();
        if base.sources.len() != sources.len() {
            return Err(UncertaintyReason::Unsupported);
        }
        for (own, supplied) in base.sources.iter().zip(sources) {
            match represented_order(own, supplied) {
                Classification::Decided(std::cmp::Ordering::Equal) => {}
                Classification::Uncertain(reason) if reason.is_resource_failure() => {
                    return Err(reason);
                }
                _ => return Err(UncertaintyReason::Unsupported),
            }
        }
        Ok(())
    }

    /// Evaluate on the retained tuple, a checked equivalent box or a refinement
    /// of either. The same admission applies to every component and radicand.
    fn interval_on_admitted_sources(
        &self,
        sources: &[AlgebraicRootRepresentation],
        coefficient_precision: Option<i32>,
        use_real_witnesses: bool,
    ) -> Result<RealInterval, UncertaintyReason> {
        if use_real_witnesses && let Some(value) = self.exact_real_value_with_retained_witnesses() {
            // A scalar replay of the used terms preserves correlation through nested roots.
            return Ok(RealInterval {
                lower: value.clone(),
                upper: value,
            });
        }
        match self.data.as_ref() {
            RecursiveQuadraticValueData::Base {
                field, expression, ..
            } => {
                (field.sources.len() == sources.len())
                    .then_some(())
                    .ok_or(UncertaintyReason::Unsupported)?;
                dense_two_positive_square_root_interval(
                    expression,
                    &field.first_speed_squared,
                    &field.second_speed_squared,
                    sources,
                    DenseIntervalOptions {
                        source_real_witnesses: use_real_witnesses
                            .then_some(field.source_real_witnesses.as_slice()),
                        coefficient_precision,
                    },
                )
            }
            RecursiveQuadraticValueData::Extension {
                field,
                retained,
                radical,
                ..
            } => {
                let retained = retained.interval_on_admitted_sources(
                    sources,
                    coefficient_precision,
                    use_real_witnesses,
                )?;
                if radical.is_coefficientwise_stored_zero() {
                    return Ok(retained);
                }
                let radical = radical.interval_on_admitted_sources(
                    sources,
                    coefficient_precision,
                    use_real_witnesses,
                )?;
                let root = field
                    .radicand
                    .interval_on_admitted_sources(
                        sources,
                        coefficient_precision,
                        use_real_witnesses,
                    )?
                    .nonnegative_square_root(coefficient_precision)
                    .ok_or(UncertaintyReason::Unsupported)?;
                Ok(retained.add(
                    &radical
                        .multiply(&root)
                        .ok_or(UncertaintyReason::Unsupported)?,
                ))
            }
        }
    }

    /// Try a strict interval sign at coefficient precision −64, using
    /// retained witnesses. A geometric decline permits another proof.
    /// A resource refusal during admission or evaluation stops the caller.
    pub fn sign_over_source_box(
        &self,
        sources: &[AlgebraicRootRepresentation],
    ) -> Classification<Option<RealSign>> {
        source_box_sign(self.interval_over_source_box(sources, Some(-64), true))
    }

    /// Check the ordered tuple once, then try cumulative bisection counts
    /// 0, 2, 4, …, 512 within the inclusive range. Use the first certified
    /// interval sign. An inadmissible box, empty schedule or inconclusive
    /// enclosures supply no sign. A refused comparison, table or enclosure
    /// stops the schedule. Scalar and selector internals can still allocate.
    pub fn sign_over_progressively_refined_source_box(
        &self,
        sources: &[AlgebraicRootRepresentation],
        refinement_range: std::ops::RangeInclusive<usize>,
        use_real_witnesses: bool,
    ) -> Classification<Option<RealSign>> {
        if let Err(reason) = self.verify_source_box(sources) {
            return source_box_sign(Err(reason));
        }
        let mut refinements = crate::decided!(Self::source_refinements(sources));
        for refinement_steps in [0_usize, 2, 4, 8, 16, 32, 64, 128, 256, 512] {
            if !refinement_range.contains(&refinement_steps) {
                continue;
            }
            let refined =
                crate::decided!(Self::advance_sources(&mut refinements, refinement_steps));
            let coefficient_bits = refinement_steps.max(64) as i32;
            let interval = self.interval_on_admitted_sources(
                &refined,
                Some(-coefficient_bits),
                use_real_witnesses,
            );
            if let Some(sign) = crate::decided!(source_box_sign(interval)) {
                return Classification::Decided(Some(sign));
            }
        }
        Classification::Decided(None)
    }

    /// Try scheduled source refinements within the inclusive range up to
    /// 512. Stop at a certified sign or a refused source interval row.
    /// An empty schedule or inconclusive bounds give a decided `None`,
    /// allowing an independent proof without treating zero as established.
    pub fn bounded_interval_sign(
        &self,
        refinement_range: std::ops::RangeInclusive<usize>,
    ) -> Classification<Option<RealSign>> {
        for refinement_steps in [0_usize, 2, 4, 8, 16, 32, 64, 128, 256, 512] {
            if !refinement_range.contains(&refinement_steps) {
                continue;
            }
            let coefficient_bits = refinement_steps.max(64) as i32;
            if let Some(sign) = crate::decided!(source_box_sign(
                self.interval(refinement_steps, Some(-coefficient_bits))
            )) {
                return Classification::Decided(Some(sign));
            }
        }
        Classification::Decided(None)
    }

    /// Replays Hypersolve-certified selected-axis witnesses in canonical
    /// `Real` arithmetic and returns only an exact zero or a separated sign.
    /// Reaching `minimum_precision` without separation proves nothing; in
    /// particular, this helper never applies APPROXIMATE_512 equality.
    pub fn exact_real_witness_sign_through(&self, minimum_precision: i32) -> Option<RealSign> {
        let value = self.exact_real_value_with_retained_witnesses()?;
        if value.zero_status() == ZeroKnowledge::Zero {
            return Some(RealSign::Zero);
        }
        value
            .immediate_sign()
            .or_else(|| value.certified_sign_until(minimum_precision).sign())
    }

    /// Cheap exact sign in the retained field. Interval separation remains
    /// first so the compact scalar replay is paid only for deep or very small
    /// values whose selected axes already carry exact witnesses.
    /// A decided absence permits another proof. Work or storage refusal
    /// at either interval stage stops before a fallback can hide it.
    pub fn bounded_or_exact_real_witness_sign(&self) -> Classification<Option<RealSign>> {
        if self.is_structurally_zero() {
            return Classification::Decided(Some(RealSign::Zero));
        }
        let sign = crate::decided!(self.bounded_interval_sign(0..=16))
            .or_else(|| self.exact_real_witness_sign_through(-512));
        if sign.is_some() {
            Classification::Decided(sign)
        } else {
            self.bounded_interval_sign(32..=512)
        }
    }

    /// Signs `retained + radical * sqrt(radicand)` without adjoining the
    /// already-certified positive square root. Opposite-signed terms reduce
    /// to one exact squared-magnitude comparison in the retained field.
    pub fn affine_positive_root_sign<C: SelectedAlgebraContext>(
        retained: &Self,
        radical: &Self,
        radicand: &Self,
        retained_sign: Option<RealSign>,
        radical_sign: Option<RealSign>,
        policy: &C,
    ) -> Result<Classification<RealSign>, C::Error> {
        let bounded_exact_pass = policy.has_bounded_exact_predicate_budget();
        let bounded_steps = if bounded_exact_pass { 128 } else { 512 };
        if let (Some(retained), Some(radical), Some(radicand)) = (
            retained.exact_real_value_with_retained_witnesses(),
            radical.exact_real_value_with_retained_witnesses(),
            radicand.exact_real_value_with_retained_witnesses(),
        ) && let Ok(root) = radicand.sqrt()
        {
            let value = retained + radical * root;
            let minimum_precision = if policy.has_bounded_exact_predicate_budget() {
                -128
            } else {
                -512
            };
            if let Some(sign) = value
                .immediate_sign()
                .or_else(|| value.certified_sign_until(minimum_precision).sign())
            {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypersolve",
                    "recursive-affine-positive-root-sign",
                    "compact-real-witness",
                );
                return Ok(Classification::Decided(sign));
            }
        }
        // Sign the correlated affine radical directly before expanding its
        // squared norm.  Rational monotone-root bisection samples are almost
        // always transverse, so exact interval separation avoids multiplying
        // an entire recursive coefficient tower merely to compare the two
        // opposing terms.  An enclosure containing zero proves nothing and
        // falls through to the complete magnitude authority below.
        for refinement_steps in [0_usize, 2, 4, 8, 16, 32, 64, 128, 256, 512, 1024, 1664] {
            if bounded_exact_pass && refinement_steps > bounded_steps {
                break;
            }
            let coefficient_bits = if refinement_steps >= 1024 {
                refinement_steps.saturating_add(256)
            } else {
                refinement_steps.max(64)
            }
            .min(i32::MAX as usize) as i32;
            let enclose = |value: &Self| value.interval(refinement_steps, Some(-coefficient_bits));
            let bounds = (|| {
                let retained_interval = enclose(retained)?;
                let radical_interval = enclose(radical)?;
                let root_interval = enclose(radicand)?
                    .nonnegative_square_root(Some(-coefficient_bits))
                    .ok_or(UncertaintyReason::Unsupported)?;
                Ok((retained_interval, radical_interval, root_interval))
            })();
            let (retained_interval, radical_interval, root_interval) = match bounds {
                Ok(bounds) => bounds,
                Err(UncertaintyReason::Unsupported) => continue,
                Err(reason) => return Ok(Classification::Uncertain(reason)),
            };
            let Some(value) = radical_interval
                .multiply(&root_interval)
                .map(|radical| retained_interval.add(&radical))
            else {
                continue;
            };
            if let Some(sign) = dense_strict_interval_sign(&value) {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypersolve",
                    "recursive-affine-positive-root-sign",
                    "combined-interval",
                );
                return Ok(Classification::Decided(sign));
            }
        }

        // A combined interval can remain wide because the two terms share
        // selected source fields.  Before either invoking a complete norm or
        // consuming APPROXIMATE_512, use independently separated term signs
        // and one bounded squared-magnitude comparison.  This is still exact:
        // equal signs decide immediately, while opposing signs are ordered by
        // `retained^2 - radical^2 * radicand`.  Keeping the reduced scalar in
        // its recursive field is substantially smaller than adjoining the
        // positive root and then signing the expanded value.
        let bounded = |prior: Option<RealSign>, value: &Self| {
            if prior.is_some() {
                Classification::Decided(prior)
            } else if value.is_structurally_zero() {
                Classification::Decided(Some(RealSign::Zero))
            } else {
                value.bounded_interval_sign(0..=bounded_steps)
            }
        };
        let mut retained_sign = crate::decided!(bounded(retained_sign, retained), Ok);
        let mut radical_sign = crate::decided!(bounded(radical_sign, radical), Ok);
        let magnitude_sign = |value: Option<&Self>| {
            value.map_or(Classification::Decided(None), |v| {
                v.bounded_interval_sign(0..=bounded_steps)
            })
        };
        let mut magnitude = None;
        if let (Some(first), Some(second)) = (retained_sign, radical_sign) {
            match (first, second) {
                (RealSign::Zero, sign) | (sign, RealSign::Zero) => {
                    return Ok(Classification::Decided(sign));
                }
                (first, second) if first == second => {
                    return Ok(Classification::Decided(first));
                }
                _ => {
                    magnitude = Some(decided!(
                        Classification::from(
                            retained.squared_magnitude_difference(radical, radicand)
                        ),
                        Ok
                    ));
                    if let Some(sign) = crate::decided!(magnitude_sign(magnitude.as_ref()), Ok) {
                        return Ok(Classification::Decided(match sign {
                            RealSign::Positive => first,
                            RealSign::Negative => second,
                            RealSign::Zero => RealSign::Zero,
                        }));
                    }
                }
            }
        }
        if magnitude.is_none() && (retained_sign.is_some() || radical_sign.is_some()) {
            magnitude = Some(decided!(
                Classification::from(retained.squared_magnitude_difference(radical, radicand)),
                Ok
            ));
        }
        if let Some(magnitude_sign) = crate::decided!(magnitude_sign(magnitude.as_ref()), Ok) {
            match magnitude_sign {
                RealSign::Positive => {
                    if let Some(sign @ (RealSign::Positive | RealSign::Negative)) = retained_sign {
                        return Ok(Classification::Decided(sign));
                    }
                }
                RealSign::Negative => {
                    if let Some(sign @ (RealSign::Positive | RealSign::Negative)) = radical_sign {
                        return Ok(Classification::Decided(sign));
                    }
                }
                RealSign::Zero => {
                    if let (Some(first), Some(second)) = (retained_sign, radical_sign) {
                        return Ok(Classification::Decided(if first == second {
                            first
                        } else {
                            RealSign::Zero
                        }));
                    }
                }
            }
        }
        if policy.permits_approximate_512() {
            policy.observe_approximate_512();
            return Ok(Classification::Decided(RealSign::Zero));
        }
        if policy.has_bounded_exact_predicate_budget() {
            #[cfg(test)]
            if std::env::var_os("HYPERCURVE_DEBUG_PARALLEL_ENDPOINT_SIDE").is_some() {
                eprintln!(
                    "recursive affine terminal retained={retained_sign:?} radical={radical_sign:?} magnitude={:?}",
                    crate::decided!(magnitude_sign(magnitude.as_ref()), Ok),
                );
            }
            return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
        }
        retained_sign = Some(match retained_sign {
            Some(sign) => sign,
            None => crate::decided!(retained.sign(policy)?, Ok),
        });
        radical_sign = Some(match radical_sign {
            Some(sign) => sign,
            None => crate::decided!(radical.sign(policy)?, Ok),
        });
        let retained_sign = retained_sign.expect("the retained term was signed above");
        let radical_sign = radical_sign.expect("the radical term was signed above");
        match (retained_sign, radical_sign) {
            (RealSign::Zero, sign) | (sign, RealSign::Zero) => {
                return Ok(Classification::Decided(sign));
            }
            (first, second) if first == second => {
                return Ok(Classification::Decided(first));
            }
            _ => {}
        }
        let magnitude = match magnitude {
            Some(value) => value,
            None => decided!(
                Classification::from(retained.squared_magnitude_difference(radical, radicand)),
                Ok
            ),
        };
        Ok(match magnitude.sign(policy)? {
            Classification::Decided(RealSign::Positive) => Classification::Decided(retained_sign),
            Classification::Decided(RealSign::Negative) => Classification::Decided(radical_sign),
            Classification::Decided(RealSign::Zero) => Classification::Decided(RealSign::Zero),
            Classification::Uncertain(reason) => Classification::Uncertain(reason),
        })
    }

    /// Signs `sqrt(outer_radicand) * (retained + radical *
    /// sqrt(inner_radicand)) + constant` in the common retained field. If the
    /// outer terms oppose, squaring leaves one more affine expression in the
    /// inner positive root, so equality and both signs remain exact without
    /// constructing either extension.
    #[allow(clippy::too_many_arguments)]
    pub fn nested_positive_root_affine_sign<C: SelectedAlgebraContext>(
        retained: &Self,
        radical: &Self,
        inner_radicand: &Self,
        constant: &Self,
        outer_radicand: &Self,
        retained_sign: Option<RealSign>,
        radical_sign: Option<RealSign>,
        constant_sign: Option<RealSign>,
        policy: &C,
    ) -> Result<Classification<RealSign>, C::Error> {
        // Preserve the authored factorization when every selected axis already
        // owns a compact exact `Real` witness.  Replaying the final scalar in
        // this form lets Hyperreal reuse shared radicals and exact cancellation
        // facts; expanding the two successive squared magnitudes first can
        // obscure those relations and manufacture a much larger tensor norm.
        // APPROXIMATE_512 is consumed only for this final predicate, never for
        // either intermediate affine radical.
        if let (
            Some(retained),
            Some(radical),
            Some(inner_radicand),
            Some(constant),
            Some(outer_radicand),
        ) = (
            retained.exact_real_value_with_retained_witnesses(),
            radical.exact_real_value_with_retained_witnesses(),
            inner_radicand.exact_real_value_with_retained_witnesses(),
            constant.exact_real_value_with_retained_witnesses(),
            outer_radicand.exact_real_value_with_retained_witnesses(),
        ) && let (Ok(inner_root), Ok(outer_root)) =
            (inner_radicand.sqrt(), outer_radicand.sqrt())
        {
            let value = outer_root * (retained + radical * inner_root) + constant;
            #[cfg(test)]
            if std::env::var_os("HYPERCURVE_DEBUG_CHORD_PAIR_SIDES").is_some() {
                eprintln!(
                    "nested factored compact value f64={:?} zero={:?} immediate={:?} refined={:?}",
                    value.to_f64_lossy(),
                    value.zero_status(),
                    value.immediate_sign(),
                    value.certified_sign_until(-512).sign(),
                );
            }
            if value.zero_status() == ZeroKnowledge::Zero {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypersolve",
                    "recursive-nested-positive-root-sign",
                    "factored-compact-real-zero",
                );
                return Ok(Classification::Decided(RealSign::Zero));
            }
            let minimum_precision = if policy.has_bounded_exact_predicate_budget() {
                -128
            } else {
                -512
            };
            if let Some(sign) = value
                .immediate_sign()
                .or_else(|| value.certified_sign_until(minimum_precision).sign())
            {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypersolve",
                    "recursive-nested-positive-root-sign",
                    "factored-compact-real",
                );
                return Ok(Classification::Decided(sign));
            }
            if !policy.has_bounded_exact_predicate_budget()
                && let Some(sign) = policy.real_sign(&value)
            {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypersolve",
                    "recursive-nested-positive-root-sign",
                    "factored-compact-real-policy",
                );
                return Ok(Classification::Decided(sign));
            }
        }
        let inner_sign = crate::decided!(
            Self::affine_positive_root_sign(
                retained,
                radical,
                inner_radicand,
                retained_sign,
                radical_sign,
                policy,
            )?,
            Ok
        );
        let constant_sign = match constant_sign {
            Some(sign) => sign,
            None => crate::decided!(constant.sign(policy)?, Ok),
        };
        match (inner_sign, constant_sign) {
            (RealSign::Zero, sign) | (sign, RealSign::Zero) => {
                return Ok(Classification::Decided(sign));
            }
            (first, second) if first == second => {
                return Ok(Classification::Decided(first));
            }
            _ => {}
        }
        let (magnitude_retained, magnitude_radical) = decided!(
            Classification::from((|| {
                let inner_rational = retained
                    .square()?
                    .add(&radical.square()?.multiply(inner_radicand)?)?;
                let magnitude_retained = outer_radicand
                    .multiply(&inner_rational)?
                    .subtract(&constant.square()?)?;
                let magnitude_radical = outer_radicand
                    .multiply(&retained.multiply(radical)?)?
                    .scale(&Real::from(2_i8))?;
                Ok((magnitude_retained, magnitude_radical))
            })()),
            Ok
        );
        #[cfg(test)]
        if std::env::var_os("HYPERCURVE_DEBUG_CHORD_PAIR_SIDES").is_some() {
            let (base, extensions) = magnitude_retained.field().base_and_extension_path();
            let describe = |value: &Self| {
                let interval = value.interval(512, Some(-512)).ok();
                (
                    value.exact_real_value_with_retained_witnesses().is_some(),
                    interval
                        .as_ref()
                        .and_then(|value| value.lower.to_f64_lossy()),
                    interval
                        .as_ref()
                        .and_then(|value| value.upper.to_f64_lossy()),
                )
            };
            eprintln!(
                "nested magnitude field sources={} witnesses={:?} extensions={} retained={:?} radical={:?} implied-radical={:?}",
                base.sources.len(),
                base.source_real_witnesses
                    .iter()
                    .map(Option::is_some)
                    .collect::<Vec<_>>(),
                extensions.len(),
                describe(&magnitude_retained),
                describe(&magnitude_radical),
                retained_sign
                    .zip(radical_sign)
                    .map(|(retained, radical)| product_sign(retained, radical)),
            );
        }
        Ok(
            match Self::affine_positive_root_sign(
                &magnitude_retained,
                &magnitude_radical,
                inner_radicand,
                None,
                retained_sign
                    .zip(radical_sign)
                    .map(|(retained, radical)| product_sign(retained, radical)),
                policy,
            )? {
                Classification::Decided(RealSign::Positive) => Classification::Decided(inner_sign),
                Classification::Decided(RealSign::Negative) => {
                    Classification::Decided(constant_sign)
                }
                Classification::Decided(RealSign::Zero) => Classification::Decided(RealSign::Zero),
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            },
        )
    }

    /// Given independent proof of nonvanishing, double the source refinement count
    /// from 64 until an interval certifies the sign. Coefficient precision is capped
    /// at the representable bit count. An unavailable enclosure or step-count
    /// overflow gives `Unsupported`. A refused work charge or observed cancellation
    /// terminates refinement with `BudgetExhausted`. Refused tuple storage
    /// stops the schedule with `StorageUnavailable`.
    pub fn sign_with_nonzero_certificate(
        &self,
    ) -> Result<Classification<RealSign>, FieldInvariantError> {
        let field = self.field();
        let base = field.retained_base();
        self.refine_nonzero_sign(64, false, |steps| base.source_box(steps))
    }

    /// Given independently established nonvanishing, refine the supplied source
    /// selections until the interval separates. A rank mismatch or unverified
    /// root falls back to the retained tuple. A refused equality proof
    /// stops before that fallback. Step-count overflow gives `Unsupported`.
    /// A refused charge or cancellation terminates the query with `BudgetExhausted`,
    /// including when the last available box could separate the value.
    pub fn sign_with_nonzero_certificate_over_source_box(
        &self,
        sources: &[AlgebraicRootRepresentation],
    ) -> Result<Classification<RealSign>, FieldInvariantError> {
        if let Err(reason) = self.verify_source_box(sources) {
            if reason.is_resource_failure() {
                return Ok(Classification::Uncertain(reason));
            }
            return self.sign_with_nonzero_certificate();
        }
        let mut refinements = crate::decided!(Self::source_refinements(sources), Ok);
        self.refine_nonzero_sign(0, true, |steps| {
            match Self::advance_sources(&mut refinements, steps) {
                Classification::Decided(roots) => Ok(roots),
                Classification::Uncertain(reason) => Err(reason),
            }
        })
    }

    /// Give each supplied axis its own cumulative refinement state. A
    /// refused row or source copy discards all states built for this query.
    fn source_refinements(
        sources: &[AlgebraicRootRepresentation],
    ) -> Classification<Vec<RepresentedRootRefinement>> {
        let mut owners = crate::decided!(crate::classification::coefficient_storage(
            crate::integer_interpolation::reserved_row(sources.len())
        ));
        for source in sources {
            owners.push(crate::decided!(RepresentedRootRefinement::new(source)));
        }
        Classification::Decided(owners)
    }

    /// Copy the current selection on each axis after advancing to the
    /// requested target. Never issue a partial tuple after a refusal.
    fn advance_sources(
        owners: &mut [RepresentedRootRefinement],
        steps: usize,
    ) -> Classification<Vec<AlgebraicRootRepresentation>> {
        let mut roots = crate::decided!(crate::classification::coefficient_storage(
            crate::integer_interpolation::reserved_row(owners.len())
        ));
        for owner in owners {
            let root = crate::decided!(owner.refine_to(steps));
            roots.push(crate::decided!(crate::classification::coefficient_storage(
                copy_represented_root(root)
            )));
        }
        Classification::Decided(roots)
    }

    /// Separate an independently certified nonzero value on successively finer boxes.
    /// A supplied isolator can become usable after further refinement and admits full
    /// scalar witnesses. A missing enclosure on the retained path ends that query.
    fn refine_nonzero_sign(
        &self,
        mut steps: usize,
        supplied_box: bool,
        mut source_box: impl FnMut(usize) -> Result<Vec<AlgebraicRootRepresentation>, UncertaintyReason>,
    ) -> Result<Classification<RealSign>, FieldInvariantError> {
        while crate::work_budget::exhaustion().is_none() {
            let sources = match source_box(steps) {
                Ok(sources) => sources,
                Err(reason) => return Ok(Classification::Uncertain(reason)),
            };
            if crate::work_budget::exhaustion().is_some() {
                break;
            }
            let bits = steps.max(64).min(i32::MAX as usize) as i32;
            let interval = self.interval_on_admitted_sources(&sources, Some(-bits), supplied_box);
            let sign = interval.as_ref().ok().and_then(dense_strict_interval_sign);
            if crate::work_budget::exhaustion().is_some() {
                break;
            }
            if let Some(sign) = sign {
                return Ok(Classification::Decided(sign));
            }
            if let Err(reason) = interval
                && (!supplied_box || reason.is_resource_failure())
            {
                return Ok(Classification::Uncertain(reason));
            }
            let Some(next) = steps.max(1).checked_mul(2) else {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            };
            steps = next;
        }
        Ok(Classification::Uncertain(
            UncertaintyReason::BudgetExhausted,
        ))
    }

    /// Decide the sign using stored and interval facts, exact scalar witnesses and
    /// the recursive radical predicates. The supplied policy governs bounded passes,
    /// uncertainty and any approximate scalar terminal. A resource refusal
    /// from the strict pass or single-source authority terminates the query.
    #[track_caller]
    pub fn sign<C: SelectedAlgebraContext>(
        &self,
        policy: &C,
    ) -> Result<Classification<RealSign>, C::Error> {
        with_sign_work(|| self.sign_in_scope(policy))
    }

    /// Try the stored, enclosure and algebraic sign proofs inside the caller's
    /// work observation. Recursive component queries observe their own receipts.
    fn sign_in_scope<C: SelectedAlgebraContext>(
        &self,
        policy: &C,
    ) -> Result<Classification<RealSign>, C::Error> {
        // Compact scalar evaluation may reach its approximate terminal even
        // though the retained field still proves equality. Complete that
        // algebraic replay before permitting approximation of this predicate;
        // an intermediate compact witness must not preempt its certificate.
        if policy.permits_approximate_512() {
            let strict = self.sign(&policy.strict_counterpart())?;
            if strict.is_decided() || strict.is_resource_failure() {
                return Ok(strict);
            }
        }
        if self.is_coefficientwise_stored_zero() {
            return Ok(Classification::Decided(RealSign::Zero));
        }
        // Most transverse predicates separate with a short interval pass.
        // Try retained scalar witnesses before deeper tensor refinement: they
        // preserve correlations that independent coordinate boxes discard.
        if let Some(sign) = crate::decided!(self.bounded_interval_sign(0..=16), Ok) {
            return Ok(Classification::Decided(sign));
        }
        // The stored-zero probe above is deliberately cheap, but it is not
        // complete for an opaque exact cancellation. Once interval
        // separation has failed, replay coefficient zero facts before
        // constructing a recursive norm. This preserves the transverse hot
        // path while restoring exact equality as an authoritative fallback.
        if self.is_structurally_zero() {
            return Ok(Classification::Decided(RealSign::Zero));
        }
        let minimum_precision = if policy.has_bounded_exact_predicate_budget() {
            -128
        } else {
            -512
        };
        if let Some(sign) = self.exact_real_witness_sign_through(minimum_precision) {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypersolve",
                "recursive-quadratic-sign",
                "compact-real-witness",
            );
            return Ok(Classification::Decided(sign));
        }
        // Recent Hypersolve compact witnesses can collapse every selected
        // base axis to its canonical `Real` without projection.  A value
        // which remains too close to separate at the bounded precheck should
        // therefore finish through Hyperlimit's scalar predicate before we
        // construct a substantially larger multivariate tensor norm.  The
        // selected curve policy is passed through unchanged: STRICT remains
        // exact, while APPROXIMATE_512 can consume its terminal only here in
        // the complete (non-bounded) pass.
        if !policy.has_bounded_exact_predicate_budget()
            && let Some(value) = self.exact_real_value_with_retained_witnesses()
            && let Some(sign) = policy.real_sign(&value)
        {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypersolve",
                "recursive-quadratic-sign",
                "complete-compact-real-witness",
            );
            return Ok(Classification::Decided(sign));
        }
        // One selected source already owns a univariate sign authority.
        // Its two positive radicals can replay through that authority before
        // a bounded pass declines or a complete pass refines independent boxes.
        if let RecursiveQuadraticValueData::Base {
            field, expression, ..
        } = self.data.as_ref()
            && field.sources.len() == 1
        {
            let sign = dense_two_positive_square_root_sum_sign(
                expression,
                &field.first_speed_squared,
                &field.second_speed_squared,
                &match field.source_box(0) {
                    Ok(sources) => sources,
                    Err(reason) => return Ok(Classification::Uncertain(reason)),
                },
                policy,
            )?;
            if sign.is_decided() || sign.is_resource_failure() {
                return Ok(sign);
            }
        }
        if policy.has_bounded_exact_predicate_budget() {
            return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
        }
        if let Some(sign) = crate::decided!(self.bounded_interval_sign(32..=512), Ok) {
            return Ok(Classification::Decided(sign));
        }
        match self.data.as_ref() {
            RecursiveQuadraticValueData::Base {
                field, expression, ..
            } => dense_two_positive_square_root_sum_sign(
                expression,
                &field.first_speed_squared,
                &field.second_speed_squared,
                &match field.source_box(0) {
                    Ok(sources) => sources,
                    Err(reason) => return Ok(Classification::Uncertain(reason)),
                },
                policy,
            ),
            RecursiveQuadraticValueData::Extension {
                field,
                retained,
                radical,
                ..
            } => {
                let retained_sign = crate::decided!(retained.sign(policy)?, Ok);
                let radical_sign = crate::decided!(radical.sign(policy)?, Ok);
                match (retained_sign, radical_sign) {
                    (RealSign::Zero, sign) | (sign, RealSign::Zero) => {
                        return Ok(Classification::Decided(sign));
                    }
                    (first, second) if first == second => {
                        return Ok(Classification::Decided(first));
                    }
                    _ => {}
                }
                let magnitude = decided!(
                    Classification::from(
                        retained.squared_magnitude_difference(radical, &field.radicand)
                    ),
                    Ok
                );
                Ok(match magnitude.sign(policy)? {
                    Classification::Decided(RealSign::Positive) => {
                        Classification::Decided(retained_sign)
                    }
                    Classification::Decided(RealSign::Negative) => {
                        Classification::Decided(radical_sign)
                    }
                    Classification::Decided(RealSign::Zero) => {
                        Classification::Decided(RealSign::Zero)
                    }
                    Classification::Uncertain(reason) => Classification::Uncertain(reason),
                })
            }
        }
    }

    /// Decide generator equality in strict passes so only exact identities enter the
    /// shared tower. A non-resource uncertainty permits the separate zero-norm proof.
    fn generator_difference_sign<C: SelectedAlgebraContext>(
        &self,
        policy: &C,
    ) -> Result<Classification<RealSign>, C::Error> {
        match with_sign_work(|| policy.strict_predicate_pass(|| self.sign(policy)))? {
            Classification::Uncertain(reason) if !reason.is_resource_failure() => {
                policy.strict_predicate_pass(|| self.sign_with_projected_zero_fallback(policy))
            }
            terminal => Ok(terminal),
        }
    }

    /// Completes an equality predicate after ordinary recursive signing could
    /// not distinguish overlapping intervals. The projected norm is used
    /// only as a zero certificate; authored-sheet selection is replayed down
    /// the retained positive-root tower, so a zero on an unrelated conjugate
    /// cannot authorize equality. Refused output-axis storage or an unresolved
    /// coefficient sign stops projection before tuple signing. A resource
    /// refusal from a component ends sheet replay.
    #[track_caller]
    pub fn sign_with_projected_zero_fallback<C: SelectedAlgebraContext>(
        &self,
        policy: &C,
    ) -> Result<Classification<RealSign>, C::Error> {
        let (base, projection) = crate::decided!(
            with_sign_work(|| -> Result<_, C::Error> {
                let (base, mut projection) = decided!(
                    Classification::from(recursive_quadratic_polynomial_projection(
                        std::slice::from_ref(self)
                    )),
                    Ok
                );
                let Some(output_axis) = projection.dimensions().len().checked_sub(1) else {
                    return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
                };
                if !crate::decided!(
                    projection.remove_independent_axis(
                        output_axis,
                        crate::PredicatePolicy::MAX_REFINEMENT_PRECISION,
                    ),
                    Ok
                ) {
                    return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
                }
                Ok(Classification::Decided((base, projection)))
            })?,
            Ok
        );
        #[cfg(test)]
        if std::env::var_os("HYPERCURVE_DEBUG_CHORD_PAIR_SIDES").is_some() {
            let caller = std::panic::Location::caller();
            eprintln!(
                "projected zero fallback caller={}:{} selects-approximate={} permits-approximate={}",
                caller.file(),
                caller.line(),
                policy.selects_approximate_512(),
                policy.permits_approximate_512(),
            );
        }
        match with_sign_work(|| dense_polynomial_tuple_sign(&projection, &base.sources, policy))? {
            Classification::Decided(RealSign::Zero) => {}
            Classification::Decided(RealSign::Negative | RealSign::Positive) => {
                return Ok(Classification::Uncertain(UncertaintyReason::RealSign));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
        let mut component_sign =
            |component: &RecursiveQuadraticValue| match component.sign(policy)? {
                Classification::Uncertain(reason) if !reason.is_resource_failure() => {
                    component.sign_with_projected_zero_fallback(policy)
                }
                terminal => Ok(terminal),
            };
        self.sign_at_admitted_projected_zero(&base.sources, policy, &mut component_sign)
    }

    /// Selects the authored positive-root sheet after the complete norm of
    /// this value was independently certified zero at the retained base
    /// tuple.  Each recursive norm is therefore already zero on some
    /// conjugate sheet: component signs decide whether that zero belongs to
    /// the authored sheet, while the same certificate descends through the
    /// magnitude. A supplied tuple whose equality cannot be certified gives
    /// `Unsupported` before any component query. A resource refusal instead
    /// preserves the original blocker. Sheet replay reuses the norm proof
    /// and checks for cancellation or a refused charge after each component callback.
    pub fn sign_at_projected_zero<C: SelectedAlgebraContext>(
        &self,
        sources: &[AlgebraicRootRepresentation],
        policy: &C,
        component_sign: &mut impl FnMut(
            &RecursiveQuadraticValue,
        ) -> Result<Classification<RealSign>, C::Error>,
    ) -> Result<Classification<RealSign>, C::Error> {
        with_sign_work(|| {
            if let Err(reason) = self.verify_source_box(sources) {
                return Ok(Classification::Uncertain(reason));
            }
            self.sign_at_admitted_projected_zero(sources, policy, component_sign)
        })
    }

    /// Replay the zero norm down the tower on the already checked source tuple.
    fn sign_at_admitted_projected_zero<C: SelectedAlgebraContext>(
        &self,
        sources: &[AlgebraicRootRepresentation],
        policy: &C,
        component_sign: &mut impl FnMut(
            &RecursiveQuadraticValue,
        ) -> Result<Classification<RealSign>, C::Error>,
    ) -> Result<Classification<RealSign>, C::Error> {
        with_sign_work(|| match self.data.as_ref() {
            RecursiveQuadraticValueData::Base {
                field, expression, ..
            } => dense_two_positive_square_root_sum_sign_at_projected_zero(
                expression,
                &field.first_speed_squared,
                &field.second_speed_squared,
                sources,
                policy,
            ),
            RecursiveQuadraticValueData::Extension {
                field,
                retained,
                radical,
                ..
            } => {
                let retained_sign =
                    crate::decided!(with_sign_work(|| component_sign(retained))?, Ok);
                let radical_sign = crate::decided!(with_sign_work(|| component_sign(radical))?, Ok);
                match (retained_sign, radical_sign) {
                    (RealSign::Zero, sign) | (sign, RealSign::Zero) => {
                        return Ok(Classification::Decided(sign));
                    }
                    (first, second) if first == second => {
                        return Ok(Classification::Decided(first));
                    }
                    _ => {}
                }
                let magnitude = decided!(
                    Classification::from(
                        retained.squared_magnitude_difference(radical, &field.radicand)
                    ),
                    Ok
                );
                let magnitude_sign =
                    magnitude.sign_at_admitted_projected_zero(sources, policy, component_sign)?;
                Ok(match magnitude_sign {
                    Classification::Decided(RealSign::Positive) => {
                        Classification::Decided(retained_sign)
                    }
                    Classification::Decided(RealSign::Negative) => {
                        Classification::Decided(radical_sign)
                    }
                    Classification::Decided(RealSign::Zero) => {
                        Classification::Decided(RealSign::Zero)
                    }
                    Classification::Uncertain(reason) => Classification::Uncertain(reason),
                })
            }
        })
    }
}

impl RecursiveQuadraticBaseField {
    /// Original ordered root selections, one per tensor axis. Use
    /// [`Self::source_box`] to request the latest certified brackets.
    pub fn sources(&self) -> &[AlgebraicRootRepresentation] {
        &self.sources
    }

    /// Scalar witnesses in [`Self::sources`] order. A missing entry
    /// leaves the selected root authoritative for that axis.
    pub fn source_real_witnesses(&self) -> &[Option<Real>] {
        &self.source_real_witnesses
    }

    /// Radicand of the first speed generator on the original source axes.
    pub fn first_speed_squared(&self) -> &DenseTensorPolynomial {
        &self.first_speed_squared
    }

    /// Radicand of the second speed generator on the same ordered axes.
    pub fn second_speed_squared(&self) -> &DenseTensorPolynomial {
        &self.second_speed_squared
    }

    /// Return one complete tuple of certified brackets. A zero request
    /// reuses available progress. Exact scalar witnesses give point boxes.
    /// A refused table, equation copy or refinement returns its reason.
    /// Earlier axes may keep completed progress for retry. Scalar internals
    /// allocate separately. The constructor pairs sources with witnesses.
    pub fn source_box(
        &self,
        refinement_steps: usize,
    ) -> Result<Vec<AlgebraicRootRepresentation>, UncertaintyReason> {
        if crate::work_budget::exhaustion().is_some() {
            return Err(UncertaintyReason::BudgetExhausted);
        }
        let rank = self.sources.len();
        if self.source_real_witnesses.len() != rank {
            return Err(UncertaintyReason::Unsupported);
        }
        let mut roots = crate::integer_interpolation::reserved_row(rank)
            .map_err(|_| UncertaintyReason::StorageUnavailable)?;
        if rank == 0 {
            return Ok(roots);
        }
        if refinement_steps != 0 && self.source_refinement.get().is_none() {
            let mut sources = crate::integer_interpolation::reserved_row(rank)
                .map_err(|_| UncertaintyReason::StorageUnavailable)?;
            sources.resize_with(rank, || None);
            // Another caller may have installed its table while we reserved.
            self.source_refinement
                .get_or_init(|| Mutex::new(RecursiveQuadraticSourceRefinement { sources }));
        }
        let mut cache = self
            .source_refinement
            .get()
            .map(|cache| cache.lock().unwrap());
        for (axis, (source, witness)) in self
            .sources
            .iter()
            .zip(&self.source_real_witnesses)
            .enumerate()
        {
            let mut root =
                copy_represented_root(source).map_err(|_| UncertaintyReason::StorageUnavailable)?;
            if let Some(witness) = witness {
                root.interval = IsolatedRootInterval {
                    lower: witness.clone(),
                    upper: witness.clone(),
                    exact_root: Some(witness.clone()),
                    distinct_root_count: 1,
                };
            } else if let Some(cache) = cache.as_mut() {
                let slot = &mut cache.sources[axis];
                let owner = match slot {
                    Some(owner) => owner,
                    None => match RepresentedRootRefinement::new(source) {
                        Classification::Decided(owner) => slot.insert(owner),
                        Classification::Uncertain(reason) => return Err(reason),
                    },
                };
                root.interval = match owner.refine_to(refinement_steps) {
                    Classification::Decided(refined) => refined.interval.clone(),
                    Classification::Uncertain(reason) => return Err(reason),
                };
            }
            roots.push(root);
        }
        Ok(roots)
    }
}

/// Substitute the admitted axis map and reduce the result on the target
/// tuple. Repeated axes of extents m and n need m+n−1 ≤ m·n slots.
/// The caller has checked the target indices. After checking the source
/// rank here, a missing dense image can only be a storage refusal.
fn mapped_coefficient(
    polynomial: &DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
    axes: &[usize],
) -> Result<DenseTensorPolynomial, UncertaintyReason> {
    if polynomial.dimensions().len() != axes.len() {
        return Err(UncertaintyReason::Unsupported);
    }
    crate::work_budget::check_work().map_err(|_| UncertaintyReason::BudgetExhausted)?;
    let image = dense_tensor_embed_axes(polynomial, sources.len(), axes)
        .ok_or(UncertaintyReason::StorageUnavailable)?;
    let reduced = reduce_source_axes(image, sources, 0)?;
    crate::work_budget::check_work().map_err(|_| UncertaintyReason::BudgetExhausted)?;
    Ok(reduced)
}

/// Interpret a coefficient or point transport as a candidate image.
/// A shallower target may lack a required generator. Only
/// [`UncertaintyReason::Unsupported`] gives decided absence and permits
/// trying another level. Work, storage and unresolved reductions stop
/// the search. A stopped work scope takes precedence over a missing image.
pub fn optional_recursive_image<T>(
    image: Result<T, UncertaintyReason>,
) -> Classification<Option<T>> {
    if crate::work_budget::exhaustion().is_some() {
        return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
    }
    match image {
        Ok(value) => Classification::Decided(Some(value)),
        Err(UncertaintyReason::Unsupported) => Classification::Decided(None),
        Err(reason) => Classification::Uncertain(reason),
    }
}

impl RecursiveQuadraticForeignBaseEmbedding {
    /// Target index of each source coordinate, in source order.
    pub fn axes(&self) -> &[usize] {
        &self.axes
    }

    /// Selected nonnegative image of the first speed in the common tower.
    pub fn first_root(&self) -> &RecursiveQuadraticValue {
        &self.first_root
    }

    /// Selected nonnegative image of the second speed in the common tower.
    pub fn second_root(&self) -> &RecursiveQuadraticValue {
        &self.second_root
    }

    /// Correspondences above the speed basis in source construction order.
    pub fn extensions(&self) -> &[RecursiveQuadraticExtensionEmbedding] {
        &self.extensions
    }

    /// Identify the mapped axes, reduce by the target equations and set
    /// all radical coefficients to zero. A rank mismatch gives
    /// [`UncertaintyReason::Unsupported`]. Preserve the first refused buffer,
    /// stopped work scope or undecided strict reduction.
    pub fn base_polynomial(
        &self,
        polynomial: &DenseTensorPolynomial,
    ) -> Result<RecursiveQuadraticValue, UncertaintyReason> {
        let image = mapped_coefficient(polynomial, &self.target_base.sources, &self.axes)?;
        let expression = TwoSquareRootExpression::from_rational(image)?;
        RecursiveQuadraticValue::from_base(self.target_base.clone(), expression)
    }

    /// Substitute both speed images and their product into the four base
    /// terms, in order. Return the first coefficient transport failure.
    /// An unrelated field gives [`UncertaintyReason::Unsupported`].
    /// Preserve work, storage and reduction failures from each lift,
    /// product and sum, including construction of the zero coefficients.
    pub fn base_expression(
        &self,
        expression: &TwoSquareRootExpression<DenseTensorPolynomial>,
        target_field: &RecursiveQuadraticField,
    ) -> Result<RecursiveQuadraticValue, UncertaintyReason> {
        let lift = |value: &RecursiveQuadraticValue| target_field.lift(value);
        let coefficient = |p| lift(&self.base_polynomial(p)?);
        let rational = coefficient(&expression.rational)?;
        let first = coefficient(&expression.first)?.multiply(&lift(&self.first_root)?)?;
        let second = coefficient(&expression.second)?.multiply(&lift(&self.second_root)?)?;
        let product_root = lift(&self.first_root)?.multiply(&lift(&self.second_root)?)?;
        let product = coefficient(&expression.product)?.multiply(&product_root)?;
        rational
            .add(&first)
            .and_then(|sum| sum.add(&second))
            .and_then(|sum| sum.add(&product))
    }

    /// Transport a value through its recorded base and generator images.
    /// An unknown source or a target missing a required generator gives
    /// [`UncertaintyReason::Unsupported`]. Propagate coefficient failures
    /// without publishing a partial value or choosing another generator.
    pub fn value(
        &self,
        value: &RecursiveQuadraticValue,
        target_field: &RecursiveQuadraticField,
    ) -> Result<RecursiveQuadraticValue, UncertaintyReason> {
        match value.data.as_ref() {
            RecursiveQuadraticValueData::Base {
                field, expression, ..
            } if Arc::ptr_eq(field, &self.source_base) => {
                self.base_expression(expression, target_field)
            }
            RecursiveQuadraticValueData::Extension {
                field,
                retained,
                radical,
                ..
            } => {
                let target = self
                    .extensions
                    .iter()
                    .find(|embedding| Arc::ptr_eq(&embedding.source, field))
                    .ok_or(UncertaintyReason::Unsupported)?
                    .target
                    .clone();
                let parent = &target.parent;
                let retained = self.value(retained, parent)?;
                let radical = self.value(radical, parent)?;
                let value = RecursiveQuadraticValue::from_extension(target, retained, radical)
                    .ok_or(UncertaintyReason::Unsupported)?;
                target_field.lift(&value)
            }
            RecursiveQuadraticValueData::Base { .. } => Err(UncertaintyReason::Unsupported),
        }
    }
}

/// Failure of an ordered-field polynomial computation over one recursive
/// quadratic coefficient field.
#[derive(Debug)]
pub enum RecursiveQuadraticOrderedFieldError<E> {
    /// The selected-algebra context or a field invariant failed.
    Context(
        /// Original context error, including converted field invariant failures.
        E,
    ),
    /// The sign query could not publish an ordering. Resource refusals
    /// terminate the enclosing polynomial computation.
    Uncertain(
        /// The reason returned by the coefficient proof or its work scope.
        UncertaintyReason,
    ),
}

/// Leading-term eliminations a bounded pass spends on one recursive-field
/// selected-root replay. A gcd of two quartic-scale relations needs about
/// ten; degree-twelve tower relations against degree-fourteen queries, whose
/// coefficients grow several-fold per elimination, decline to the caller's
/// complete route.
const BOUNDED_RECURSIVE_REMAINDER_ELIMINATIONS: usize = 10;

/// Ordered-field polynomial arithmetic over one recursive quadratic tower,
/// for the shared isolator and remainder engine in [`crate::ordered_field_roots`].
///
/// Coefficient signs are exact algebraic evidence (they also decide degrees),
/// so each one is taken in the context's strict pass.
pub struct RecursiveQuadraticOrderedFieldContext<C> {
    /// The tower holding every coefficient.
    pub field: RecursiveQuadraticField,
    /// The selected-algebra context supplying sign policy and passes.
    pub policy: C,
}

impl<C: SelectedAlgebraContext> RecursiveQuadraticOrderedFieldContext<C> {
    /// Distinguish a field mismatch in the isolator from denied work,
    /// storage or a failed strict reduction on aligned operands.
    fn arithmetic_error(
        reason: UncertaintyReason,
        message: &str,
    ) -> RecursiveQuadraticOrderedFieldError<C::Error> {
        match reason {
            UncertaintyReason::Unsupported => RecursiveQuadraticOrderedFieldError::Context(
                FieldInvariantError(message.to_owned()).into(),
            ),
            reason => RecursiveQuadraticOrderedFieldError::Uncertain(reason),
        }
    }
}

impl<C: SelectedAlgebraContext>
    crate::ordered_field_resultant::ResultantField<RecursiveQuadraticValue>
    for RecursiveQuadraticOrderedFieldContext<C>
{
    /// Retain the shared value and its defining field without copying coordinates.
    fn copy_coefficient(
        &mut self,
        value: &RecursiveQuadraticValue,
    ) -> Result<RecursiveQuadraticValue, Self::Error> {
        Ok(value.clone())
    }
}

impl<C: SelectedAlgebraContext> OrderedFieldPolynomialContext<RecursiveQuadraticValue>
    for RecursiveQuadraticOrderedFieldContext<C>
{
    /// Propagates a context failure or an unresolved coefficient sign to the polynomial engine.
    type Error = RecursiveQuadraticOrderedFieldError<C::Error>;
    /// Terminate the selected proof if the polynomial workspace cannot be reserved.
    fn storage_error(_: std::collections::TryReserveError) -> Self::Error {
        Self::Error::Uncertain(UncertaintyReason::StorageUnavailable)
    }

    /// Embed a scalar in the context tower and preserve arithmetic failures.
    fn constant(&mut self, value: &Real) -> Result<RecursiveQuadraticValue, Self::Error> {
        self.field.constant(value.clone()).map_err(|reason| {
            Self::arithmetic_error(
                reason,
                "a recursive polynomial isolator lost its coefficient-field constant",
            )
        })
    }

    /// Add two compatible coefficient values and report failure through the context error.
    fn add(
        &mut self,
        left: &RecursiveQuadraticValue,
        right: &RecursiveQuadraticValue,
    ) -> Result<RecursiveQuadraticValue, Self::Error> {
        left.add(right).map_err(|reason| {
            Self::arithmetic_error(
                reason,
                "a recursive polynomial isolator crossed coefficient fields",
            )
        })
    }

    /// Multiply two compatible coefficients using their own shared tower.
    fn multiply(
        &mut self,
        left: &RecursiveQuadraticValue,
        right: &RecursiveQuadraticValue,
    ) -> Result<RecursiveQuadraticValue, Self::Error> {
        left.multiply(right).map_err(|reason| {
            Self::arithmetic_error(
                reason,
                "a recursive polynomial product exceeded its coefficient field",
            )
        })
    }

    /// Scale a coefficient by an exact scalar, preserving any construction failure as an error.
    fn scale(
        &mut self,
        value: &RecursiveQuadraticValue,
        scale: &Real,
    ) -> Result<RecursiveQuadraticValue, Self::Error> {
        value.scale(scale).map_err(|reason| {
            Self::arithmetic_error(
                reason,
                "a recursive polynomial isolator exceeded its coefficient field",
            )
        })
    }

    /// Remove common positive rational content from the coefficient vector when available.
    fn normalize_positive_scale(
        &mut self,
        coefficients: &mut [RecursiveQuadraticValue],
    ) -> Result<(), Self::Error> {
        RecursiveQuadraticValue::normalize_positive_scale(coefficients).map_err(|_| {
            RecursiveQuadraticOrderedFieldError::Uncertain(UncertaintyReason::StorageUnavailable)
        })
    }

    /// Translate a strict tower sign into an ordering, reporting uncertainty as an ordered-field error.
    fn sign(&mut self, value: &RecursiveQuadraticValue) -> Result<std::cmp::Ordering, Self::Error> {
        match self
            .policy
            .strict_predicate_pass(|| value.sign(&self.policy))
            .map_err(RecursiveQuadraticOrderedFieldError::Context)?
        {
            Classification::Decided(RealSign::Negative) => Ok(std::cmp::Ordering::Less),
            Classification::Decided(RealSign::Zero) => Ok(std::cmp::Ordering::Equal),
            Classification::Decided(RealSign::Positive) => Ok(std::cmp::Ordering::Greater),
            Classification::Uncertain(reason) => {
                Err(RecursiveQuadraticOrderedFieldError::Uncertain(reason))
            }
        }
    }

    /// Limit leading-term eliminations only during a bounded exact predicate pass.
    fn remainder_elimination_budget(&self) -> Option<usize> {
        // Tower coefficients compound at every elimination; a bounded pass
        // keeps only replays of low-degree relations.
        self.policy
            .has_bounded_exact_predicate_budget()
            .then_some(BOUNDED_RECURSIVE_REMAINDER_ELIMINATIONS)
    }

    /// Recognize stored or structural zero, then try bounded separation and scalar witnesses.
    fn sign_if_separated(
        &mut self,
        value: &RecursiveQuadraticValue,
    ) -> Result<Option<std::cmp::Ordering>, Self::Error> {
        match with_sign_work(|| {
            let order = if value.is_coefficientwise_stored_zero() || value.is_structurally_zero() {
                Some(std::cmp::Ordering::Equal)
            } else {
                crate::decided!(value.bounded_or_exact_real_witness_sign(), Ok).map(|sign| {
                    match sign {
                        RealSign::Negative => std::cmp::Ordering::Less,
                        RealSign::Zero => std::cmp::Ordering::Equal,
                        RealSign::Positive => std::cmp::Ordering::Greater,
                    }
                })
            };
            Ok(Classification::Decided(order))
        })? {
            Classification::Decided(order) => Ok(order),
            Classification::Uncertain(reason) => {
                Err(RecursiveQuadraticOrderedFieldError::Uncertain(reason))
            }
        }
    }
}

/// Compares the ordered source representations and both stored speed polynomials.
/// Enclosure progress and cached witnesses do not participate in this comparison.
pub fn recursive_quadratic_bases_equivalent(
    first: &RecursiveQuadraticBaseField,
    second: &RecursiveQuadraticBaseField,
) -> bool {
    first.sources == second.sources
        && first.first_speed_squared == second.first_speed_squared
        && first.second_speed_squared == second.second_speed_squared
}

/// Reduces a dense polynomial at the selected source tuple with all radical
/// coefficients zero. Preserve the reduction failure, including
/// an incompatible rank, refused coefficient storage or a work stop.
pub fn recursive_quadratic_rational_value(
    base: &Arc<RecursiveQuadraticBaseField>,
    rational: DenseTensorPolynomial,
) -> Result<RecursiveQuadraticValue, UncertaintyReason> {
    check_arithmetic_work()?;
    RecursiveQuadraticValue::from_base(
        base.clone(),
        TwoSquareRootExpression::from_rational(rational)?,
    )
}

/// Transports both speed radicals and subsequent generators into a common tower.
/// Each proposed axis must name the same selected source in the supplied tower.
/// The tower determines the target base. Its speeds may differ from the source
/// speeds. Matching positive generators can be reused after exact comparison.
/// A missing embedding yields decided absence. Unresolved comparisons retain their
/// uncertainty, and context or field invariant errors propagate to the caller.
pub fn recursive_embed_foreign_field<C: SelectedAlgebraContext>(
    source: &RecursiveQuadraticField,
    axes: Vec<usize>,
    mut field: RecursiveQuadraticField,
    policy: &C,
) -> Result<
    Classification<
        Option<(
            RecursiveQuadraticField,
            RecursiveQuadraticForeignBaseEmbedding,
        )>,
    >,
    C::Error,
> {
    let target_base = field.retained_base().clone();
    if !crate::decided!(
        mapped_sources_match(source.retained_base(), &target_base, &axes),
        Ok
    ) {
        return Ok(Classification::Decided(None));
    }
    let (source_base, source_path) = source.base_and_extension_path();
    let (first_root, second_root) = {
        let embed_speed = |field: &RecursiveQuadraticField, polynomial, prior| {
            let Some(image) = dense_tensor_embed_axes(polynomial, target_base.sources.len(), &axes)
            else {
                return Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable,
                ));
            };
            field.speed_root(&image, prior, policy)
        };
        let Some((next, first)) = crate::decided!(
            embed_speed(&field, &source_base.first_speed_squared, None)?,
            Ok
        ) else {
            return Ok(Classification::Decided(None));
        };
        let Some((next, second)) = crate::decided!(
            embed_speed(&next, &source_base.second_speed_squared, Some(&first))?,
            Ok
        ) else {
            return Ok(Classification::Decided(None));
        };
        field = next;
        (first.value, second.value)
    };
    let mut embedding = RecursiveQuadraticForeignBaseEmbedding {
        source_base,
        target_base,
        axes,
        first_root,
        second_root,
        extensions: crate::decided!(
            crate::classification::coefficient_storage(crate::integer_interpolation::reserved_row(
                source_path.len()
            )),
            Ok
        ),
    };
    'source_extensions: for source in source_path {
        let Some(radicand) = decided!(
            optional_recursive_image(embedding.value(&source.radicand, &field)),
            Ok
        ) else {
            return Ok(Classification::Decided(None));
        };
        let (_, candidates) = field.base_and_extension_path();
        for candidate in candidates {
            let Some(mapped_radicand) = decided!(
                optional_recursive_image(embedding.value(&source.radicand, &candidate.parent)),
                Ok
            ) else {
                continue;
            };
            if mapped_radicand.is_stored_equivalent_to(&candidate.radicand) {
                embedding
                    .extensions
                    .push(RecursiveQuadraticExtensionEmbedding {
                        source,
                        target: candidate,
                    });
                continue 'source_extensions;
            }
            let Some(difference) = decided!(
                optional_recursive_image(mapped_radicand.subtract(&candidate.radicand)),
                Ok
            ) else {
                continue;
            };
            // Generator identity must remain exact under either query policy.
            let sign = crate::decided!(difference.generator_difference_sign(policy)?, Ok);
            if sign == RealSign::Zero {
                embedding
                    .extensions
                    .push(RecursiveQuadraticExtensionEmbedding {
                        source,
                        target: candidate,
                    });
                continue 'source_extensions;
            }
        }
        let Some(target_field) = field.extension(radicand) else {
            return Ok(Classification::Decided(None));
        };
        let RecursiveQuadraticField::Extension(target) = &target_field else {
            unreachable!("embedding a recursive generator creates an extension")
        };
        embedding
            .extensions
            .push(RecursiveQuadraticExtensionEmbedding {
                source,
                target: target.clone(),
            });
        field = target_field;
    }
    if crate::work_budget::exhaustion().is_some() {
        return Ok(Classification::Uncertain(
            UncertaintyReason::BudgetExhausted,
        ));
    }
    Ok(Classification::Decided(Some((field, embedding))))
}

/// A nonnegative speed and its reduced square on the same selected tuple.
/// Only [`RecursiveQuadraticField::speed_root`] can create this evidence.
/// Copying the value and changing its sign cannot change the retained sheet.
///
/// ```compile_fail,E0616
/// use hypersolve::recursive_quadratic_field::RecursiveQuadraticSpeedRoot;
/// fn change_sheet(root: &mut RecursiveQuadraticSpeedRoot) {
///     root.value = root.value().scale(&(-1).into()).unwrap();
/// }
/// ```
#[derive(Debug)]
pub struct RecursiveQuadraticSpeedRoot {
    /// Squared speed after reduction by the defining source equations.
    square: DenseTensorPolynomial,
    /// Selected nonnegative root in the returned tower or an ancestor.
    value: RecursiveQuadraticValue,
}

impl RecursiveQuadraticSpeedRoot {
    /// Borrow the root at its defining level. Lift it before combining
    /// it with coefficients in a deeper tower.
    pub fn value(&self) -> &RecursiveQuadraticValue {
        &self.value
    }
}

impl RecursiveQuadraticField {
    /// Select the nonnegative square root of a squared speed on this
    /// field's base tuple. Return the original tower or a tower with
    /// one new positive generator, together with the selected root.
    ///
    /// Supply an earlier result to reuse a positive multiple of its root.
    /// Its value must already belong to this tower or an ancestor. A rank
    /// mismatch or unrelated prior gives decided absence. A proved
    /// negative speed square gives a field error. A zero
    /// square selects zero. An inconclusive scale or polynomial identity
    /// permits another exact proof. Refused coefficient storage during
    /// comparison, replay or generator construction, unresolved final
    /// signs and stopped work propagate as uncertainty.
    /// The retained proof owns the reduced tensor and shares the root's field.
    pub fn speed_root<C: SelectedAlgebraContext>(
        &self,
        polynomial: &DenseTensorPolynomial,
        prior: Option<&RecursiveQuadraticSpeedRoot>,
        policy: &C,
    ) -> Result<Classification<Option<(Self, RecursiveQuadraticSpeedRoot)>>, C::Error> {
        if crate::work_budget::exhaustion().is_some() {
            return Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
        }
        let base = self.retained_base();
        if polynomial.dimensions().len() != base.sources.len()
            || prior.is_some_and(|root| !self.contains_field(&root.value.field()))
        {
            return Ok(Classification::Decided(None));
        }
        let Some(copy) = try_clone_dense_tensor(polynomial) else {
            return Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable,
            ));
        };
        let square = match reduce_source_axes(copy, &base.sources, 0) {
            Ok(square) => square,
            Err(reason) => return Ok(Classification::Uncertain(reason)),
        };
        let result = select_speed_root(self, polynomial, &square, prior, policy)?;
        if crate::work_budget::exhaustion().is_some() {
            return Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
        }
        Ok(result.map(|image| {
            image.map(|(field, value)| (field, RecursiveQuadraticSpeedRoot { square, value }))
        }))
    }
}

/// Import a selected axis, speed square or candidate root of base rank
/// into the receiving tower. Lifting from the tower's
/// own base adds only zero coefficients, so missing lift storage cannot
/// indicate a different field. Preserve any source reduction blocker.
fn lift_base_polynomial(
    field: &RecursiveQuadraticField,
    polynomial: DenseTensorPolynomial,
) -> Classification<RecursiveQuadraticValue> {
    let expression = crate::decided!(Classification::from(
        TwoSquareRootExpression::from_rational(polynomial)
    ));
    let value = match RecursiveQuadraticValue::from_base(field.retained_base().clone(), expression)
    {
        Ok(value) => value,
        Err(reason) => return Classification::Uncertain(reason),
    };
    Classification::from(field.lift(&value))
}

/// A missing identity or an unresolved sign can yield to a different
/// exact construction. A refused proof workspace or stopped computation
/// must reach the caller even when another construction could succeed.
fn optional_speed_proof<T>(proof: Classification<Option<T>>) -> Classification<Option<T>> {
    match proof {
        Classification::Uncertain(reason) if !reason.is_resource_failure() => {
            Classification::Decided(None)
        }
        result => result,
    }
}

/// Multiplying a reduced speed by a positive scalar preserves its field,
/// rank and reduced degrees. A missing coefficient row stops selection.
fn scaled_speed_root(
    field: &RecursiveQuadraticField,
    root: &RecursiveQuadraticValue,
    scale: &Real,
) -> Classification<Option<(RecursiveQuadraticField, RecursiveQuadraticValue)>> {
    Classification::from(root.scale(scale).map(|value| Some((field.clone(), value))))
}

/// Try proportional speed images before recognizing a univariate square
/// in the original polynomial. Only the remaining case needs a sign on
/// the reduced tuple and possibly a new positive generator.
fn select_speed_root<C: SelectedAlgebraContext>(
    field: &RecursiveQuadraticField,
    polynomial: &DenseTensorPolynomial,
    reduced: &DenseTensorPolynomial,
    prior: Option<&RecursiveQuadraticSpeedRoot>,
    policy: &C,
) -> Result<Classification<Option<(RecursiveQuadraticField, RecursiveQuadraticValue)>>, C::Error> {
    let target_base = field.retained_base();
    for (reference, first) in [
        (&target_base.first_speed_squared, true),
        (&target_base.second_speed_squared, false),
    ] {
        if let Some(scale) = decided!(
            optional_speed_proof(dense_positive_square_root_scale(reduced, reference)),
            Ok
        ) {
            let root = decided!(recursive_quadratic_base_generator(target_base, first), Ok);
            return Ok(scaled_speed_root(field, &root, &scale));
        }
    }
    if let Some(prior) = prior
        && let Some(scale) = decided!(
            optional_speed_proof(dense_positive_square_root_scale(reduced, &prior.square)),
            Ok
        )
    {
        return Ok(scaled_speed_root(field, &prior.value, &scale));
    }
    // A positive generator can already be a polynomial in one retained
    // source axis. Raw and regularized PH tangents often differ by such a
    // factor. Replay its square and select its sign at the existing tuple;
    // the polynomial's authored sign is not the positive radical sheet.
    // Preserve the polynomial square before reduction by the selected source
    // relations: a reduced square need not be a square in the polynomial ring.
    let rank = polynomial.dimensions().len();
    if rank > 0
        && polynomial
            .dimensions()
            .iter()
            .filter(|degree| **degree > 1)
            .count()
            <= 1
    {
        let proof = policy.bounded_exact_predicate_pass(|| -> Result<_, C::Error> {
            let Some(root) = decided!(
                polynomial_square_root(polynomial.coefficients(), policy)?,
                Ok
            ) else {
                return Ok(Classification::Decided(None));
            };
            let axis = polynomial
                .dimensions()
                .iter()
                .position(|degree| *degree > 1)
                .unwrap_or(0);
            // All other axes have extent one. Move the recovered row directly
            // into its chart, preserving ascending powers without a second copy.
            let Some(mut dimensions) = crate::tensor_resultant::unit_extents(rank) else {
                return Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable,
                ));
            };
            dimensions[axis] = root.len();
            let polynomial = DenseTensorPolynomial::try_new(dimensions, root).ok_or_else(|| {
                FieldInvariantError("an exact square root lost its coefficient row".into())
            })?;
            let root = decided!(lift_base_polynomial(field, polynomial), Ok);
            let selected = match decided!(root.sign(&policy.strict_counterpart())?, Ok) {
                RealSign::Positive | RealSign::Zero => root,
                RealSign::Negative => {
                    // Negation preserves the rank and all reduced degrees.
                    decided!(Classification::from(root.scale(&Real::from(-1_i8))), Ok)
                }
            };
            Ok(Classification::Decided(Some(selected)))
        })?;
        if let Some(root) = decided!(optional_speed_proof(proof), Ok) {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypersolve",
                "recursive-field-generator",
                "retained-polynomial-square-root",
            );
            return Ok(Classification::Decided(Some((field.clone(), root))));
        }
    }
    let Some(copy) = try_clone_dense_tensor(reduced) else {
        return Ok(Classification::Uncertain(
            UncertaintyReason::StorageUnavailable,
        ));
    };
    let radicand = decided!(lift_base_polynomial(field, copy), Ok);
    // Selecting a field generator constructs exact reusable evidence. The
    // caller's approximate terminal cannot collapse an unresolved root to zero.
    match policy.strict_predicate_pass(|| radicand.sign(policy))? {
        Classification::Decided(RealSign::Positive) => {
            // Adjoining a second copy of an authored square root would build
            // a reducible tower whose coefficients grow at every level.
            if let Some(root) = decided!(field.retained_positive_square_root(&radicand), Ok) {
                return Ok(Classification::Decided(Some((field.clone(), root))));
            }
            let Some(extension) = field.extension(radicand) else {
                return Ok(Classification::Decided(None));
            };
            Ok(extension
                .extension_generator()
                .map(|root| root.map(|root| (extension, root))))
        }
        Classification::Decided(RealSign::Zero) => Ok(Classification::from(
            field
                .constant(Real::zero())
                .map(|root| Some((field.clone(), root))),
        )),
        Classification::Decided(RealSign::Negative) => Err(FieldInvariantError(
            "a recursive base retained a negative positive-root radicand".into(),
        )
        .into()),
        Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
    }
}

/// Take the positive square root of a certified coefficientwise scale.
/// A factor `k` between squared speeds scales their nonnegative roots by
/// `sqrt(k)` wherever both are defined. This comparison does not establish
/// either speed's domain. See [`dense_exact_positive_scale`] for declines
/// and resource limits.
pub fn dense_positive_square_root_scale(
    value: &DenseTensorPolynomial,
    reference: &DenseTensorPolynomial,
) -> Classification<Option<Real>> {
    let Some(scale) = decided!(dense_exact_positive_scale(value, reference)) else {
        return Classification::Decided(None);
    };
    match scale.sqrt() {
        Ok(root) => Classification::Decided(Some(root)),
        Err(_) => Classification::Uncertain(UncertaintyReason::RealSign),
    }
}

/// Prove `value = scale * reference` for a unique positive real scale.
/// Compare all coefficients under STRICT, padding shorter axes with zero.
/// This polynomial identity suffices at every tuple. Its failure says
/// nothing about proportionality after specializing the axes.
///
/// Different ranks, a zero reference, a nonpositive ratio or a proved
/// coefficient mismatch give decided absence. Skip unknown pivots but
/// verify those coefficients during replay. Unresolved signs remain
/// uncertain. The padded difference can require the product of the
/// larger extents on each axis. Refused rank or coefficient storage is
/// reported separately from an unsuccessful comparison.
///
/// ```
/// use hyperreal::Real;
/// use hypersolve::classification::Classification;
/// use hypersolve::DenseTensorPolynomial;
/// use hypersolve::recursive_quadratic_field::{dense_exact_positive_scale, dense_positive_square_root_scale};
///
/// let reference = DenseTensorPolynomial::try_new(vec![2], vec![Real::from(1), Real::from(2)]).unwrap();
/// let value = reference.scale(&Real::from(4)).unwrap();
/// assert_eq!(dense_exact_positive_scale(&value, &reference), Classification::Decided(Some(Real::from(4))));
/// assert_eq!(dense_positive_square_root_scale(&value, &reference), Classification::Decided(Some(Real::from(2))));
/// ```
pub fn dense_exact_positive_scale(
    value: &DenseTensorPolynomial,
    reference: &DenseTensorPolynomial,
) -> Classification<Option<Real>> {
    use Classification::{Decided, Uncertain};
    use UncertaintyReason::{BudgetExhausted, RealSign as UnknownSign, StorageUnavailable};
    if crate::work_budget::exhaustion().is_some() {
        return Uncertain(BudgetExhausted);
    }
    if value.dimensions().len() != reference.dimensions().len() {
        return Decided(None);
    }
    let mut missing = Decided(None);
    let pivot =
        reference.coefficients().iter().enumerate().find(
            |(_, coefficient)| match strict_real_sign(coefficient) {
                Some(RealSign::Zero) => false,
                Some(_) => true,
                None => {
                    missing = Uncertain(UnknownSign);
                    false
                }
            },
        );
    let Some((mut remaining, reference_coefficient)) = pivot else {
        return missing;
    };
    let Some(mut exponents) = reference.copy_dimensions() else {
        return Uncertain(StorageUnavailable);
    };
    for extent in exponents.iter_mut().rev() {
        let radix = *extent;
        *extent = remaining % radix;
        remaining /= radix;
    }
    let zero = Real::zero();
    let value_coefficient = value.coefficient(&exponents).unwrap_or(&zero);
    let scale = match value_coefficient / reference_coefficient {
        Ok(scale) => scale,
        Err(error) => return Uncertain(UncertaintyReason::from_real_division(error)),
    };
    match strict_real_sign(&scale) {
        Some(RealSign::Positive) => {}
        Some(_) => return Decided(None),
        None => return Uncertain(UnknownSign),
    }
    let Some(difference) = reference
        .scale(&scale)
        .and_then(|scaled| value.subtract(&scaled))
    else {
        return Uncertain(StorageUnavailable);
    };
    for coefficient in difference.coefficients() {
        match strict_real_sign(coefficient) {
            Some(RealSign::Zero) => {}
            Some(_) => return Decided(None),
            None => return Uncertain(UnknownSign),
        }
    }
    if crate::work_budget::exhaustion().is_some() {
        return Uncertain(BudgetExhausted);
    }
    Decided(Some(scale))
}

/// Poll the active solver scope, including cancellation, without charging a
/// new promotion. Shortcuts must respect the same stop as field products.
#[inline]
fn check_arithmetic_work() -> Result<(), UncertaintyReason> {
    crate::work_budget::check_work().map_err(|_| UncertaintyReason::BudgetExhausted)
}

/// Reserve the constant tensor's shape and singleton coefficient
/// independently. The empty source tuple still has one coefficient.
fn constant_coefficient(rank: usize, value: Real) -> Option<DenseTensorPolynomial> {
    DenseTensorPolynomial::try_new(
        crate::tensor_resultant::unit_extents(rank)?,
        crate::integer_interpolation::array_row([value]).ok()?,
    )
}

/// Observe cancellation on entry and before publishing a generator
/// or a structural miss. Preserve a failed row or reduction otherwise.
fn generator_construction<T>(
    build: impl FnOnce() -> Result<T, UncertaintyReason>,
) -> Classification<T> {
    if crate::work_budget::exhaustion().is_some() {
        return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
    }
    let result = build();
    if crate::work_budget::exhaustion().is_some() {
        return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
    }
    match result {
        Ok(value) => Classification::Decided(value),
        Err(reason) => Classification::Uncertain(reason),
    }
}

/// Construct the base's first nonnegative speed radical when `first`
/// is true and the second otherwise. Set only that radical coefficient
/// to one. The base supplies the squared speed and selected tuple.
/// No sign is recomputed. A speed can be zero. Refused coefficient rows,
/// stopped work and source reduction failures retain their reasons.
pub fn recursive_quadratic_base_generator(
    base: &Arc<RecursiveQuadraticBaseField>,
    first: bool,
) -> Classification<RecursiveQuadraticValue> {
    generator_construction(|| {
        let one = constant_coefficient(base.sources.len(), Real::one())
            .ok_or(UncertaintyReason::StorageUnavailable)?;
        let expression = if first {
            TwoSquareRootExpression::from_first_radical(one)
        } else {
            TwoSquareRootExpression::from_second_radical(one)
        }?;
        RecursiveQuadraticValue::from_base(base.clone(), expression)
    })
}

impl RecursiveQuadraticRebase {
    /// The original base. Value transport requires this exact shared handle.
    pub fn source_base(&self) -> &Arc<RecursiveQuadraticBaseField> {
        &self.source_base
    }

    /// The base where all transported dense coefficients are reduced.
    pub fn target_base(&self) -> &Arc<RecursiveQuadraticBaseField> {
        &self.target_base
    }

    /// Target coordinate assigned to each source in its original order.
    pub fn axes(&self) -> &[usize] {
        &self.axes
    }

    /// Generator pairs in parent-before-child order, excluding the two base speeds.
    pub fn extensions(&self) -> &[RecursiveQuadraticExtensionEmbedding] {
        &self.extensions
    }

    /// Move the four dense terms and any extension coefficients to their
    /// corresponding target level. An unrelated source, missing generator
    /// or incompatible level gives [`UncertaintyReason::Unsupported`].
    /// Preserve storage, work and strict reduction failures term by term.
    pub fn value(
        &self,
        value: &RecursiveQuadraticValue,
    ) -> Result<RecursiveQuadraticValue, UncertaintyReason> {
        match value.data.as_ref() {
            RecursiveQuadraticValueData::Base {
                field, expression, ..
            } if Arc::ptr_eq(field, &self.source_base) => {
                let embed = |p| mapped_coefficient(p, &self.target_base.sources, &self.axes);
                RecursiveQuadraticValue::from_base(
                    self.target_base.clone(),
                    TwoSquareRootExpression {
                        rational: embed(&expression.rational)?,
                        first: embed(&expression.first)?,
                        second: embed(&expression.second)?,
                        product: embed(&expression.product)?,
                    },
                )
            }
            RecursiveQuadraticValueData::Extension {
                field,
                retained,
                radical,
                ..
            } => {
                let target = self
                    .extensions
                    .iter()
                    .find(|embedding| Arc::ptr_eq(&embedding.source, field))
                    .ok_or(UncertaintyReason::Unsupported)?
                    .target
                    .clone();
                RecursiveQuadraticValue::from_extension(
                    target,
                    self.value(retained)?,
                    self.value(radical)?,
                )
                .ok_or(UncertaintyReason::Unsupported)
            }
            RecursiveQuadraticValueData::Base { .. } => Err(UncertaintyReason::Unsupported),
        }
    }
}

impl RecursiveQuadraticField {
    /// Enlarge or reorder the selected tuple, carrying both squared speeds
    /// and every positive generator into the new field. Use the source list
    /// and corresponding axis map from [`recursive_quadratic_source_union`].
    /// Repeated axes identify equal selections. Each speed is reduced modulo
    /// the new defining equations before the base is built. The remainder
    /// preserves its value at the tuple, even for a reducible equation.
    ///
    /// Like [`Self::rebase`], return decided absence for a missing axis
    /// correspondence or generator image. Propagate refused speed storage,
    /// stopped work and undecided reductions without publishing a partial
    /// field. This does not bound scalar arithmetic or extension storage.
    pub fn rebase_over_sources(
        &self,
        sources: Vec<AlgebraicRootRepresentation>,
        axes: Vec<usize>,
    ) -> Classification<Option<(Self, RecursiveQuadraticRebase)>> {
        let base = self.retained_base();
        if axes.len() != base.sources.len() || axes.iter().any(|&axis| axis >= sources.len()) {
            return Classification::Decided(None);
        }
        let embed = |speed| {
            mapped_coefficient(speed, &sources, &axes)
                .map_or_else(Classification::Uncertain, Classification::Decided)
        };
        let first = decided!(embed(&base.first_speed_squared));
        let second = decided!(embed(&base.second_speed_squared));
        let Some(Self::Base(target)) = decided!(Self::base(sources, first, second)) else {
            return Classification::Decided(None);
        };
        self.rebase(target, axes)
    }

    /// Replay this tower over a base with the same two squared speeds.
    /// Each axis must preserve its source labels and selected root. Repetition
    /// is allowed. Each mapped speed polynomial must match the target as
    /// stored, either directly or after reduction by the target equations.
    /// For different speed bases use [`recursive_embed_foreign_field`].
    ///
    /// Return the rebuilt field and a reusable map for values at any source
    /// level. Missing correspondences or unavailable tensor images give
    /// decided absence. Unresolved source comparisons, refused proof storage
    /// and stopped work propagate as uncertainty. The map keeps both bases
    /// alive and stores one pair per extension.
    pub fn rebase(
        &self,
        target_base: Arc<RecursiveQuadraticBaseField>,
        axes: Vec<usize>,
    ) -> Classification<Option<(Self, RecursiveQuadraticRebase)>> {
        let base = self.retained_base();
        if !crate::decided!(mapped_sources_match(base, &target_base, &axes)) {
            return Classification::Decided(None);
        }
        for (source, target) in [
            (&base.first_speed_squared, &target_base.first_speed_squared),
            (
                &base.second_speed_squared,
                &target_base.second_speed_squared,
            ),
        ] {
            // A scalar grid is unchanged by every checked axis map.
            if source.coefficients().len() == 1 && source.coefficients() == target.coefficients() {
                continue;
            }
            let Some(image) = dense_tensor_embed_axes(source, target_base.sources.len(), &axes)
            else {
                return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
            };
            if image != *target {
                match reduce_source_axes(image, &target_base.sources, 0) {
                    Ok(reduced) if reduced == *target => {}
                    Ok(_) => return Classification::Decided(None),
                    Err(reason) => return Classification::Uncertain(reason),
                }
            }
        }
        let (source_base, path) = self.base_and_extension_path();
        let mut target = Self::Base(target_base.clone());
        let mut map = RecursiveQuadraticRebase {
            source_base,
            target_base,
            axes,
            extensions: crate::decided!(crate::classification::coefficient_storage(
                crate::integer_interpolation::reserved_row(path.len())
            )),
        };
        for source in path {
            let Some(next) = decided!(optional_recursive_image(map.value(&source.radicand)))
                .and_then(|r| target.extension(r))
            else {
                return Classification::Decided(None);
            };
            let Self::Extension(extension) = &next else {
                unreachable!("replaying a recursive generator creates an extension")
            };
            map.extensions.push(RecursiveQuadraticExtensionEmbedding {
                source,
                target: extension.clone(),
            });
            target = next;
        }
        if crate::work_budget::exhaustion().is_some() {
            return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
        }
        Classification::Decided(Some((target, map)))
    }
}

/// Check the entire positional correspondence before transporting any
/// coefficient, including axes unused by the two speed polynomials.
/// With admitted shapes and a checked map, dense axis embedding can
/// only fail for storage. Identifying extents m and n produces m+n−1
/// entries, at most m·n. All other added extents are one.
fn mapped_sources_match(
    source: &RecursiveQuadraticBaseField,
    target: &RecursiveQuadraticBaseField,
    axes: &[usize],
) -> Classification<bool> {
    if crate::work_budget::exhaustion().is_some() {
        return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
    }
    if source.sources.len() != axes.len() {
        return Classification::Decided(false);
    }
    for (original, &axis) in source.sources.iter().zip(axes) {
        let Some(image) = target.sources.get(axis) else {
            return Classification::Decided(false);
        };
        let same = same_selected_source(image, original);
        if crate::work_budget::exhaustion().is_some() {
            return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
        }
        if !crate::decided!(same) {
            return Classification::Decided(false);
        }
    }
    Classification::Decided(true)
}

/// Compare two admitted selections under the same source labels. A
/// point permits strict incidence even across equation compaction.
/// Interval-only selections require matching equations.
fn same_selected_source(
    existing: &AlgebraicRootRepresentation,
    candidate: &AlgebraicRootRepresentation,
) -> Classification<bool> {
    if existing.constraint_index != candidate.constraint_index
        || existing.symbol != candidate.symbol
        || existing.interval_index != candidate.interval_index
    {
        return Classification::Decided(false);
    }
    if existing == candidate {
        return Classification::Decided(true);
    }
    if existing.exact_point_witness().is_none() && candidate.exact_point_witness().is_none() {
        if existing.polynomial_coefficients != candidate.polynomial_coefficients {
            return Classification::Decided(false);
        }
        // Nested or disjoint isolators need no Sturm row.
        if let Some(order) = crate::algebraic::compare_admitted_algebraic_root_representations(
            existing,
            candidate,
            PredicatePolicy::STRICT,
        )
        .ordering
        {
            return Classification::Decided(order.is_eq());
        }
    }
    // Compare points by incidence, or count common roots in the
    // intersection. There is no need to order the difference.
    let shared = crate::algebraic::admitted_represented_roots_share_isolated_common_root(
        existing,
        candidate,
        PredicatePolicy::STRICT,
    );
    if crate::work_budget::exhaustion().is_some() {
        return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
    }
    match shared {
        Ok(same) => Classification::Decided(same),
        Err(SturmError::StorageUnavailable) => {
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        }
        Err(_) => Classification::Uncertain(UncertaintyReason::Predicate),
    }
}

/// Find the first retained selection of this source. A changed equation
/// can arise from point compaction. Without a point, compare only matching
/// equations. A missing equality proof leaves the axes separate, while a
/// resource denial stops the union before another comparison can run.
fn matching_source_axis(
    sources: &[AlgebraicRootRepresentation],
    candidate: &AlgebraicRootRepresentation,
) -> Result<Option<usize>, UncertaintyReason> {
    for (axis, existing) in sources.iter().enumerate() {
        match same_selected_source(existing, candidate) {
            Classification::Decided(true) => return Ok(Some(axis)),
            Classification::Decided(false)
            | Classification::Uncertain(UncertaintyReason::Predicate) => {}
            Classification::Uncertain(reason) => return Err(reason),
        }
    }
    Ok(None)
}

/// Form the ordered union of two upstream-isolated source tuples and
/// return a target axis index for every occurrence in each tuple.
///
/// Visit the first tuple before the second. After optional low-degree
/// compaction, reuse an axis only for the same constraint, symbol and root
/// ordinal. Identical representations share an axis. For changed brackets
/// of the same equation or a point witness, require a strict equality proof.
/// Keep the first position and prefer a proved point over an interval.
/// Separate axes do not establish distinct values or independence.
///
/// Replay local evidence, relying on upstream isolation for interval-only
/// inputs. Invalid evidence gives [`UncertaintyReason::Unsupported`] and
/// an open validation gives [`UncertaintyReason::Predicate`]. Reserve the
/// tuple and both maps before inspecting roots. Checked reservation and
/// copy failures give [`UncertaintyReason::StorageUnavailable`]. Stopped
/// work gives [`UncertaintyReason::BudgetExhausted`]. No partial map
/// escapes. Scalar work, comparison scratch and memory are not bounded
/// by the tuple lengths alone.
pub fn recursive_quadratic_source_union(
    first: &[AlgebraicRootRepresentation],
    second: &[AlgebraicRootRepresentation],
) -> Classification<(Vec<AlgebraicRootRepresentation>, Vec<usize>, Vec<usize>)> {
    use crate::classification::coefficient_storage;
    use crate::integer_interpolation::reserved_row;
    if crate::work_budget::exhaustion().is_some() {
        return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
    }
    let Some(count) = first.len().checked_add(second.len()) else {
        return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
    };
    let mut sources = decided!(coefficient_storage(reserved_row(count)));
    let mut first_axes = decided!(coefficient_storage(reserved_row(first.len())));
    let mut second_axes = decided!(coefficient_storage(reserved_row(second.len())));
    for (row, axes) in [(first, &mut first_axes), (second, &mut second_axes)] {
        for source in row {
            let compact = decided!(coefficient_storage(
                crate::algebraic_tensor_image::selected_root_compaction(source).transpose()
            ));
            if crate::work_budget::exhaustion().is_some() {
                return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
            }
            // Compaction replays the source and its chosen factor. A source
            // retained verbatim still needs its own local evidence checked.
            if compact.is_none() {
                if !source.is_valid() {
                    return Classification::Uncertain(UncertaintyReason::Unsupported);
                }
                let valid = crate::algebraic::strict_root_payload_validity(source);
                if crate::work_budget::exhaustion().is_some() {
                    return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
                }
                match valid {
                    Some(true) => {}
                    Some(false) => {
                        return Classification::Uncertain(UncertaintyReason::Unsupported);
                    }
                    None => return Classification::Uncertain(UncertaintyReason::Predicate),
                }
            }
            let candidate = compact.as_ref().unwrap_or(source);
            let axis = match matching_source_axis(&sources, candidate) {
                Ok(Some(axis)) => axis,
                Ok(None) => sources.len(),
                Err(reason) => return Classification::Uncertain(reason),
            };
            let append = axis == sources.len();
            if append
                || (candidate.exact_point_witness().is_some()
                    && sources[axis].exact_point_witness().is_none())
            {
                let owned = match compact {
                    Some(root) => root,
                    None => decided!(coefficient_storage(copy_represented_root(source))),
                };
                if append {
                    sources.push(owned);
                } else {
                    sources[axis] = owned;
                }
            }
            axes.push(axis);
        }
    }
    if crate::work_budget::exhaustion().is_some() {
        return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
    }
    Classification::Decided((sources, first_axes, second_axes))
}

/// Eliminates every recursively retained positive quadratic generator from a
/// polynomial over that field, leaving the selected dense base plus one free
/// parameter axis. The result is an enumerator and must be sheet-replayed.
/// A lone speed-radical term retains the zeros of its speed radicand, including
/// those selected by a source relation. Each extension above the base requires
/// its declared strictly positive radicand.
///
/// Supply a nonempty row in ascending powers with one shared field
/// handle. An empty row or mixed fields give `Unsupported`. The input
/// stays available for retry. A refused coefficient row or packed
/// tensor gives `StorageUnavailable`. Check work at each descent and
/// before returning even a single component. Stopped work gives
/// `BudgetExhausted`. Preserve failed source reductions.
///
/// Each mixed extension can double the degree. Row reservations do
/// not bound later products, scalar allocations or peak memory.
pub fn recursive_quadratic_polynomial_projection(
    coefficients: &[RecursiveQuadraticValue],
) -> Result<(Arc<RecursiveQuadraticBaseField>, DenseTensorPolynomial), UncertaintyReason> {
    use crate::integer_interpolation::reserved_row;
    use UncertaintyReason::{StorageUnavailable, Unsupported};

    let mut coefficients = std::borrow::Cow::Borrowed(coefficients);
    loop {
        check_arithmetic_work()?;
        match coefficients.first().ok_or(Unsupported)?.data.as_ref() {
            RecursiveQuadraticValueData::Extension { field, .. } => {
                let mut retained = reserved_row(coefficients.len())?;
                let mut radical = reserved_row(coefficients.len())?;
                for coefficient in coefficients.iter() {
                    let RecursiveQuadraticValueData::Extension {
                        field: coefficient_field,
                        retained: coefficient_retained,
                        radical: coefficient_radical,
                        ..
                    } = coefficient.data.as_ref()
                    else {
                        return Err(Unsupported);
                    };
                    if !Arc::ptr_eq(field, coefficient_field) {
                        return Err(Unsupported);
                    }
                    retained.push(coefficient_retained.clone());
                    radical.push(coefficient_radical.clone());
                }
                while retained.len() > 1
                    && retained
                        .last()
                        .is_some_and(RecursiveQuadraticValue::is_structurally_zero)
                    && radical
                        .last()
                        .is_some_and(RecursiveQuadraticValue::is_structurally_zero)
                {
                    retained.pop();
                    radical.pop();
                }
                if radical
                    .iter()
                    .all(RecursiveQuadraticValue::is_structurally_zero)
                {
                    coefficients = retained.into();
                    continue;
                }
                if retained
                    .iter()
                    .all(RecursiveQuadraticValue::is_structurally_zero)
                {
                    // The retained radicand is strictly positive, hence
                    // `R(t) * sqrt(r) = 0` has exactly the zero set `R(t)=0`.
                    coefficients = radical.into();
                    continue;
                }
                let retained_squared =
                    recursive_quadratic_polynomial_multiply(&retained, &retained)?;
                let radical_squared = recursive_quadratic_polynomial_multiply(&radical, &radical)?;
                let radical_squared =
                    recursive_quadratic_polynomial_scale(&radical_squared, &field.radicand)?;
                coefficients = recursive_quadratic_polynomial_combine(
                    &retained_squared,
                    &radical_squared,
                    true,
                )?
                .into();
            }
            RecursiveQuadraticValueData::Base { field, .. } => {
                let mut expressions = reserved_row(coefficients.len())?;
                for coefficient in coefficients.iter() {
                    let RecursiveQuadraticValueData::Base {
                        field: coefficient_field,
                        expression,
                        ..
                    } = coefficient.data.as_ref()
                    else {
                        return Err(Unsupported);
                    };
                    if !Arc::ptr_eq(field, coefficient_field) {
                        return Err(Unsupported);
                    }
                    expressions.push(expression);
                }
                let component_is_zero = |select: fn(
                    &TwoSquareRootExpression<DenseTensorPolynomial>,
                ) -> &DenseTensorPolynomial| {
                    expressions.iter().all(|expression| {
                        select(expression)
                            .coefficients()
                            .iter()
                            .all(|coefficient| coefficient.zero_status() == ZeroKnowledge::Zero)
                    })
                };
                let component = |select: fn(
                    &TwoSquareRootExpression<DenseTensorPolynomial>,
                ) -> &DenseTensorPolynomial| {
                    let mut coefficients = reserved_row(expressions.len())?;
                    coefficients.extend(expressions.iter().map(|expression| select(expression)));
                    dense_tensor_from_polynomial_coefficients(&coefficients)
                        .ok_or(StorageUnavailable)
                };
                let nonzero_components = [
                    component_is_zero(|expression| &expression.rational),
                    component_is_zero(|expression| &expression.first),
                    component_is_zero(|expression| &expression.second),
                    component_is_zero(|expression| &expression.product),
                ]
                .into_iter()
                .filter(|zero| !zero)
                .count();
                if nonzero_components <= 1 {
                    let first = &field.first_speed_squared;
                    let second = &field.second_speed_squared;
                    let (mut polynomial, radicands): (_, &[&DenseTensorPolynomial]) =
                        if !component_is_zero(|expression| &expression.rational) {
                            (component(|e| &e.rational)?, &[])
                        } else if !component_is_zero(|expression| &expression.first) {
                            (component(|e| &e.first)?, &[first])
                        } else if !component_is_zero(|expression| &expression.second) {
                            (component(|e| &e.second)?, &[second])
                        } else if nonzero_components == 0 {
                            (component(|e| &e.product)?, &[])
                        } else {
                            (component(|e| &e.product)?, &[first, second])
                        };
                    // P(t) times a speed radical vanishes when either factor does.
                    // Keeping its radicand preserves these zeros without squaring P.
                    for radicand in radicands {
                        if let [constant] = radicand.coefficients()
                            && constant.zero_status() == ZeroKnowledge::NonZero
                        {
                            continue;
                        }
                        let factor =
                            dense_tensor_with_output_axis(radicand).ok_or(StorageUnavailable)?;
                        polynomial = dense_reduce_selected_root_relations(
                            crate::radical_expression::ExactPolynomialRing::multiply(
                                &polynomial,
                                &factor,
                            )?,
                            &field.sources,
                        )?;
                    }
                    check_arithmetic_work()?;
                    return Ok((field.clone(), polynomial));
                }
                let expression = TwoSquareRootExpression {
                    rational: component(|expression| &expression.rational)?,
                    first: component(|expression| &expression.first)?,
                    second: component(|expression| &expression.second)?,
                    product: component(|expression| &expression.product)?,
                };
                let first_speed_squared = dense_tensor_with_output_axis(&field.first_speed_squared)
                    .ok_or(StorageUnavailable)?;
                let second_speed_squared =
                    dense_tensor_with_output_axis(&field.second_speed_squared)
                        .ok_or(StorageUnavailable)?;
                let projection = expression.projection(
                    &first_speed_squared,
                    &second_speed_squared,
                    &field.sources,
                )?;
                check_arithmetic_work()?;
                return Ok((field.clone(), projection));
            }
        }
    }
}

/// Add ascending coefficient vectors, or subtract the second from the first
/// when `subtract` is set. Missing high powers contribute zero. The result
/// retains the longer input length, including trailing coefficients that cancel.
///
/// Two empty inputs or incompatible fields give `Unsupported`. Reserve
/// the output before padding. Propagate a failed reservation as
/// `StorageUnavailable`, stopped work as `BudgetExhausted` and any
/// coefficient failure without publishing a prefix.
pub fn recursive_quadratic_polynomial_combine(
    first: &[RecursiveQuadraticValue],
    second: &[RecursiveQuadraticValue],
    subtract: bool,
) -> Result<Vec<RecursiveQuadraticValue>, UncertaintyReason> {
    check_arithmetic_work()?;
    let field = first
        .first()
        .or_else(|| second.first())
        .ok_or(UncertaintyReason::Unsupported)?
        .field();
    // Scalar addition and subtraction check each pair. Anchor the left operand
    // to one field across powers as well. Its padding already uses that field.
    if first
        .iter()
        .skip(1)
        .any(|value| !field.same_field(&value.field()))
    {
        return Err(UncertaintyReason::Unsupported);
    }
    let count = first.len().max(second.len());
    let mut result = crate::integer_interpolation::reserved_row(count)?;
    for index in 0..count {
        let first = match first.get(index) {
            Some(value) => value.clone(),
            None => field.constant(Real::zero())?,
        };
        let second = match second.get(index) {
            Some(value) => value.clone(),
            None => field.constant(Real::zero())?,
        };
        result.push(if subtract {
            first.subtract(&second)?
        } else {
            first.add(&second)?
        });
    }
    check_arithmetic_work()?;
    Ok(result)
}

/// Multiply each ascending coefficient by a value in its retained field.
/// Preserves the vector length, including empty input and trailing zeros.
/// Preserve the reservation, work and field failures of
/// [combination](recursive_quadratic_polynomial_combine).
pub fn recursive_quadratic_polynomial_scale(
    polynomial: &[RecursiveQuadraticValue],
    scale: &RecursiveQuadraticValue,
) -> Result<Vec<RecursiveQuadraticValue>, UncertaintyReason> {
    check_arithmetic_work()?;
    let mut result = crate::integer_interpolation::reserved_row(polynomial.len())?;
    for coefficient in polynomial {
        result.push(coefficient.multiply(scale)?);
    }
    check_arithmetic_work()?;
    Ok(result)
}

/// Convolve two nonempty vectors of ascending coefficients in one retained field.
/// The product has `first.len() + second.len() - 1` coefficients, including
/// trailing zeros. Empty inputs or incompatible fields give `Unsupported`.
/// A length overflow or refused row gives `StorageUnavailable`. Propagate
/// the first coefficient failure or stopped work.
/// Reserve the output once before constructing its zeros. Each pair
/// still requires a field product and an addition in ascending order.
pub fn recursive_quadratic_polynomial_multiply(
    first: &[RecursiveQuadraticValue],
    second: &[RecursiveQuadraticValue],
) -> Result<Vec<RecursiveQuadraticValue>, UncertaintyReason> {
    check_arithmetic_work()?;
    let field = first.first().ok_or(UncertaintyReason::Unsupported)?.field();
    if second.is_empty() {
        return Err(UncertaintyReason::Unsupported);
    }
    let count = first
        .len()
        .checked_add(second.len() - 1)
        .ok_or(UncertaintyReason::StorageUnavailable)?;
    let mut result = crate::integer_interpolation::reserved_row(count)?;
    for _ in 0..count {
        result.push(field.constant(Real::zero())?);
    }
    for (first_power, first) in first.iter().enumerate() {
        for (second_power, second) in second.iter().enumerate() {
            let power = first_power + second_power;
            result[power] = result[power].add(&first.multiply(second)?)?;
        }
    }
    check_arithmetic_work()?;
    Ok(result)
}

/// Recover an exact real square root in ascending powers. The first nonzero
/// root coefficient is positive. The zero polynomial, including an empty row,
/// gives one zero coefficient. This convention fixes the polynomial sign,
/// not the sign of its value at a particular parameter.
///
/// Use STRICT even when the context permits approximate decisions. After
/// trimming high zeros, an odd valuation or degree, a negative first term
/// or a nonzero replay residual proves absence. An unresolved sign stays
/// uncertain. Cancellation and refused root or product storage also return
/// uncertainty. Scalar errors propagate through the context.
///
/// For degree `n`, coefficient recovery and replay take quadratic scalar
/// work and linear row storage. Polling before and after the proof does not
/// bound the cost of a scalar operation or interrupt the convolution.
pub fn polynomial_square_root<C: SelectedAlgebraContext>(
    coefficients: &[Real],
    policy: &C,
) -> Result<Classification<Option<Vec<Real>>>, C::Error> {
    with_sign_work(|| polynomial_square_root_strict(coefficients, &policy.strict_counterpart()))
}

/// Solve the triangular coefficient equations after factoring out the
/// even power of the parameter. Check all powers, including those above
/// the root degree that did not determine a coefficient.
fn polynomial_square_root_strict<C: SelectedAlgebraContext>(
    mut normalized: &[Real],
    policy: &C,
) -> Result<Classification<Option<Vec<Real>>>, C::Error> {
    use crate::classification::coefficient_storage;
    while let Some(coefficient) = normalized.last() {
        match policy.real_sign(coefficient) {
            Some(RealSign::Zero) => {
                normalized = &normalized[..normalized.len() - 1];
            }
            Some(RealSign::Positive | RealSign::Negative) => break,
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        }
    }
    if normalized.is_empty() {
        return Ok(coefficient_storage(zero_power_row(1)).map(Some));
    }
    let mut valuation = 0;
    while valuation < normalized.len() {
        match policy.real_sign(&normalized[valuation]) {
            Some(RealSign::Zero) => valuation += 1,
            Some(RealSign::Positive | RealSign::Negative) => break,
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        }
    }
    if !valuation.is_multiple_of(2) {
        return Ok(Classification::Decided(None));
    }
    let reduced = &normalized[valuation..];
    let degree = reduced.len() - 1;
    if !degree.is_multiple_of(2) {
        return Ok(Classification::Decided(None));
    }
    let root_degree = degree / 2;
    let constant = reduced[0].clone();
    match policy.real_sign(&constant) {
        Some(RealSign::Positive) => {}
        Some(RealSign::Zero | RealSign::Negative) => {
            return Ok(Classification::Decided(None));
        }
        None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
    }
    let constant_root = constant.sqrt()?;
    let mut root = decided!(
        coefficient_storage(zero_power_row(valuation / 2 + root_degree + 1)),
        Ok
    );
    root[valuation / 2] = constant_root.clone();
    for index in 1..=root_degree {
        let mut known = Real::zero();
        for left in 1..index {
            let right = index - left;
            known = &known + &root[valuation / 2 + left] * &root[valuation / 2 + right];
        }
        let residual = &reduced[index] - known;
        root[valuation / 2 + index] = (residual / (&constant_root * Real::from(2_i8)))?;
    }
    let replay = decided!(coefficient_storage(power_product(&root, &root)), Ok);
    // Twice the root degree including the removed valuation is exactly
    // the normalized degree. No padding or separate difference row is needed.
    debug_assert_eq!(replay.len(), normalized.len());
    for (actual, expected) in replay.into_iter().zip(normalized) {
        let coefficient = actual - expected;
        match policy.real_sign(&coefficient) {
            Some(RealSign::Zero) => {}
            Some(RealSign::Positive | RealSign::Negative) => {
                return Ok(Classification::Decided(None));
            }
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        }
    }
    Ok(Classification::Decided(Some(root)))
}
