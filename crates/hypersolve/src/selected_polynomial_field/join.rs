//! Exact common fields and retained generator correspondences.

use std::collections::{HashMap, HashSet};

use super::*;
use crate::integer_interpolation::reserved_row;
use crate::recursive_quadratic_field::{
    RecursiveQuadraticBaseField, RecursiveQuadraticExtensionEmbedding,
    RecursiveQuadraticForeignBaseEmbedding, recursive_embed_foreign_field,
    recursive_quadratic_source_union, recursive_rebase_field_preserving_base,
    recursive_rebase_value_preserving_base,
};
use crate::tensor_support::{dense_reduce_selected_tuple_relations, dense_tensor_embed_axes};
use SelectedPolynomialArithmeticError::StorageUnavailable;

/// A common selected field and validated embeddings of its operand fields.
///
/// Original generator relations are transported over embedded parent values.
/// Joins reuse an established correspondence, prove an existing generator is the
/// selected root, or replay the equation within the original singleton selector.
/// A correspondence therefore denotes the
/// same selected real value, including for reducible or repeated equations.
/// Joining an ancestor and its descendant returns the descendant field.
/// When the native base must grow, polynomial selections can be rebuilt in
/// the new tower. Use [`Self::embed`] to transport values from either operand.
pub struct SelectedPolynomialJoin {
    /// Field in which the caller can combine both operands' images.
    field: SelectedPolynomialField,
    /// Transports for native coefficients that cannot lift along parent links.
    native: Vec<NativeEmbedding>,
    /// Original polynomial selections and their images in the common tower.
    generators: Vec<GeneratorEmbedding>,
}

impl std::fmt::Debug for SelectedPolynomialJoin {
    /// Report field and map counts without traversing the coefficient graphs.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("SelectedPolynomialJoin")
            .field("field", &self.field)
            .field("native_embeddings", &self.native.len())
            .field("generator_embeddings", &self.generators.len())
            .finish()
    }
}

/// Image of a named polynomial generator with its original selection authority.
struct GeneratorEmbedding {
    /// Field that selected this generator before transport.
    source: SelectedPolynomialField,
    /// Certified image, liftable into subsequent extensions of the common field.
    image: SelectedPolynomialValue,
}

/// Transport values from the source native tower or one of its ancestors.
struct NativeEmbedding {
    /// Admitted tower used to check the domain of the map.
    source: RecursiveQuadraticField,
    /// Destination after adjoining all necessary native radicals.
    target: RecursiveQuadraticField,
    /// Coordinate transformation selected when constructing the common base.
    map: NativeMap,
}

/// Native embeddings depend on which selected source axes and radical definitions are shared.
enum NativeMap {
    /// Keep the shared base and embed the source's adjoined radicals.
    Extensions(
        /// Image of each transported native extension.
        Vec<RecursiveQuadraticExtensionEmbedding>,
    ),
    /// Reindex the first operand over a larger source tuple, preserving its two base radicals.
    Rebased {
        /// Original native tensor coordinate system.
        source: Arc<RecursiveQuadraticBaseField>,
        /// Native base over the union of selected root axes.
        target: Arc<RecursiveQuadraticBaseField>,
        /// Destination axis for each original tensor coordinate.
        axes: Vec<usize>,
        /// Transport of the radical extensions above the reindexed base.
        extensions: Vec<RecursiveQuadraticExtensionEmbedding>,
    },
    /// Transport the second operand's native base and extensions into the chosen tower.
    Foreign(
        /// Validated axis and radical images for the independently constructed source.
        RecursiveQuadraticForeignBaseEmbedding,
    ),
}

impl NativeEmbedding {
    /// Map an admitted native value into the target, returning None for an unrelated source or
    /// unavailable arithmetic.
    fn value(&self, value: &RecursiveQuadraticValue) -> Option<RecursiveQuadraticValue> {
        if !recursive_ancestor(&self.source, &value.field()) {
            return None;
        }
        match &self.map {
            NativeMap::Extensions(extensions) => self.target.embed_value(value, extensions),
            NativeMap::Rebased {
                source,
                target,
                axes,
                extensions,
            } => self.target.lift(&recursive_rebase_value_preserving_base(
                value, source, target, axes, extensions,
            )?),
            NativeMap::Foreign(embedding) => embedding.value(value, &self.target),
        }
    }
}

impl SelectedPolynomialField {
    /// Constructs a common selected field with exact embeddings of both inputs.
    ///
    /// Native recursive fields use their existing source-union and embedding
    /// authority. After coefficient transport, an existing parent generator
    /// can prove the original equation and singleton selection. That relation
    /// permits linear internal reduction while retaining the original source
    /// and multiplicity. Other generators replay their singleton normally.
    /// Appending a polynomial selection consumes one shared promotion. An ancestor
    /// inclusion or a previously validated polynomial correspondence needs no
    /// new polynomial promotion. The counter bounds neither total work nor memory.
    /// Uncertain predicates and reached budgets propagate through the classification.
    /// Refused source tuples, axis maps and checked join buffers give
    /// [`UncertaintyReason::StorageUnavailable`] without publishing a partial join.
    /// Missing native constructions or incompatible arithmetic can return errors.
    pub fn joined_with<C: SelectedAlgebraContext>(
        &self,
        other: &Self,
        policy: &C,
    ) -> ExactResult<SelectedPolynomialJoin, C::Error> {
        finish(policy.strict_predicate_pass(|| {
            if self.contains_field(other) {
                return Ok(SelectedPolynomialJoin::retained(self.clone()));
            }
            if other.contains_field(self) {
                return Ok(SelectedPolynomialJoin::retained(other.clone()));
            }
            let (first_native, first_path) = self.native_and_path()?;
            let (second_native, second_path) = other.native_and_path()?;
            let (native, maps) = join_native(first_native, second_native, policy)?;
            let field = if native.same_field(first_native) {
                self.clone()
            } else {
                Self::from_recursive(native)
            };
            let mut joined = SelectedPolynomialJoin {
                field,
                native: maps,
                generators: Vec::new(),
            };
            for source in first_path.into_iter().chain(second_path) {
                joined.append(source, policy)?;
            }
            Ok(joined)
        }))
    }

    /// A transported singleton can already name a generator of the parent.
    /// Its original selection remains authoritative; the linear relation is
    /// only a certified internal reduction rule for the new field coordinate.
    fn existing_generator<C: SelectedAlgebraContext>(
        &self,
        coefficients: &[SelectedPolynomialValue],
        interval: &IsolatedRootInterval,
        policy: &C,
    ) -> Result<Option<SelectedPolynomialValue>, SelectedPolynomialError<C::Error>> {
        let nonnegative = |value: Real| {
            matches!(
                policy.real_sign(&value),
                Some(RealSign::Zero | RealSign::Positive)
            )
        };
        let mut candidate = self;
        while let FieldData::Extension {
            parent,
            interval: bounds,
            ..
        } = candidate.0.as_ref()
        {
            // Certified disjoint open isolators exclude equality without a
            // sign query over another polynomial extension.
            if nonnegative(&interval.lower - &bounds.upper)
                || nonnegative(&bounds.lower - &interval.upper)
            {
                candidate = parent;
                continue;
            }
            let attempt =
                || -> Result<Option<SelectedPolynomialValue>, SelectedPolynomialError<C::Error>> {
                    let image = self.lift(&candidate.generator()?)?;
                    let contained = nonnegative(&bounds.lower - &interval.lower)
                        && nonnegative(&interval.upper - &bounds.upper);
                    if !contained
                        && (image
                            .subtract(&self.constant(interval.lower.clone())?)?
                            .sign_strict(policy)?
                            != RealSign::Positive
                            || image
                                .subtract(&self.constant(interval.upper.clone())?)?
                                .sign_strict(policy)?
                                != RealSign::Negative)
                    {
                        return Ok(None);
                    }
                    let mut context = SelectedPolynomialContext {
                        field: self.clone(),
                        policy,
                    };
                    Ok((crate::ordered_field_polynomial_sign_at_value(
                        coefficients,
                        &image,
                        &mut context,
                    )? == Ordering::Equal)
                        .then_some(image))
                };
            if let Some(image) = optional_representation(attempt())? {
                return Ok(Some(image));
            }
            candidate = parent;
        }
        Ok(None)
    }

    /// Check whether ancestor inclusion alone embeds the source into this polynomial or native tower.
    fn contains_field(&self, source: &Self) -> bool {
        if self.shares_authority(source) {
            return true;
        }
        match (self.0.as_ref(), source.0.as_ref()) {
            (FieldData::Recursive(target), FieldData::Recursive(source)) => {
                recursive_ancestor(target, source)
            }
            (FieldData::Extension { parent, .. }, _) => parent.contains_field(source),
            _ => false,
        }
    }

    /// Follow the retained source selection of a transported polynomial extension when one exists.
    fn generator_origin(&self) -> Option<&Self> {
        match self.0.as_ref() {
            FieldData::Extension {
                origin: Some(origin),
                ..
            } => Some(&origin.0),
            _ => None,
        }
    }

    /// A source and target can name the same transported generator through
    /// different joins. Follow only retained, validated construction links;
    /// absence of a link says nothing about equality of their scalar values.
    fn corresponding_generator(
        &self,
        source: &Self,
    ) -> ArithmeticResult<Option<SelectedPolynomialValue>> {
        // The owned fields keep every keyed node alive for this call. Pointer
        // equality identifies a named proof node, never an unproved equality.
        let mut sources = HashSet::new();
        let mut original = Some(source);
        while let Some(field) = original {
            sources.try_reserve(1).map_err(|_| StorageUnavailable)?;
            sources.insert(Arc::as_ptr(&field.0) as usize);
            original = field.generator_origin();
        }
        let mut target = self;
        while let FieldData::Extension { parent, .. } = target.0.as_ref() {
            let mut original = Some(target);
            while let Some(field) = original {
                if sources.contains(&(Arc::as_ptr(&field.0) as usize)) {
                    return Ok(Some(self.lift(&target.generator()?)?));
                }
                original = field.generator_origin();
            }
            target = parent;
        }
        Ok(None)
    }

    /// Return the native coefficient field and polynomial extensions in parent-first
    /// construction order. A path reservation failure discards the partial path.
    fn native_and_path(&self) -> ArithmeticResult<(&RecursiveQuadraticField, Vec<Self>)> {
        let mut current = self;
        let mut path = Vec::new();
        loop {
            match current.0.as_ref() {
                FieldData::Recursive(native) => {
                    path.reverse();
                    return Ok((native, path));
                }
                FieldData::Extension { parent, .. } => {
                    path.try_reserve(1).map_err(|_| StorageUnavailable)?;
                    path.push(current.clone());
                    current = parent;
                }
            }
        }
    }
}

impl SelectedPolynomialJoin {
    /// Construct an ancestor join for which ordinary lifts transport both operands.
    fn retained(field: SelectedPolynomialField) -> Self {
        Self {
            field,
            native: Vec::new(),
            generators: Vec::new(),
        }
    }

    /// The common field, usable as the parent of a further selected extension.
    pub fn field(&self) -> &SelectedPolynomialField {
        &self.field
    }

    /// Transport a native coefficient from either operand or a native ancestor.
    ///
    /// The image belongs to the common recursive quadratic field beneath any
    /// polynomial extensions. This keeps coefficient rows usable by native
    /// polynomial predicates without introducing a denominator or selecting
    /// the polynomial root again. The maps preserve the original source axes
    /// and the selected nonnegative square roots.
    ///
    /// An unrelated field gives [`SelectedPolynomialArithmeticError::IncompatibleField`].
    /// A missing arithmetic image gives [`SelectedPolynomialArithmeticError::ConstructionUnavailable`].
    pub fn embed_recursive(
        &self,
        value: &RecursiveQuadraticValue,
    ) -> ArithmeticResult<RecursiveQuadraticValue> {
        let mut field = &self.field;
        let target = loop {
            match field.0.as_ref() {
                FieldData::Recursive(native) => break native,
                FieldData::Extension { parent, .. } => field = parent,
            }
        };
        if recursive_ancestor(target, &value.field()) {
            return unavailable(target.lift(value));
        }
        unavailable(self.native_embedding(value)?.value(value))
    }

    /// Select the recorded transport for a coefficient outside the target's ancestry.
    fn native_embedding(
        &self,
        value: &RecursiveQuadraticValue,
    ) -> ArithmeticResult<&NativeEmbedding> {
        self.native
            .iter()
            .find(|map| recursive_ancestor(&map.source, &value.field()))
            .ok_or(SelectedPolynomialArithmeticError::IncompatibleField)
    }

    /// Transports a value from either input or an ancestor through the retained
    /// generator correspondences. Original finite-denominator proofs are
    /// preserved by these exact real-field embeddings; they are not inferred
    /// from approximate coordinates or a new independent selection.
    ///
    /// A call-local memo reuses completed images of shared source nodes.
    /// If the memo cannot grow, the operation returns
    /// [`SelectedPolynomialArithmeticError::StorageUnavailable`].
    /// An unrelated value without a retained lift or map gives
    /// [`SelectedPolynomialArithmeticError::IncompatibleField`].
    pub fn embed(
        &self,
        value: &SelectedPolynomialValue,
    ) -> ArithmeticResult<SelectedPolynomialValue> {
        self.embed_inner(value, &mut HashMap::new())
    }

    /// Lift directly when possible, otherwise transport numerator and denominator through the
    /// recorded maps. Memoize completed transports.
    fn embed_inner(
        &self,
        value: &SelectedPolynomialValue,
        memo: &mut HashMap<usize, SelectedPolynomialValue>,
    ) -> ArithmeticResult<SelectedPolynomialValue> {
        match self.field.lift(value) {
            Ok(value) => return Ok(value),
            Err(SelectedPolynomialArithmeticError::IncompatibleField) => {}
            Err(error) => return Err(error),
        }
        // The immutable source graph remains owned throughout this call, so
        // pointer keys cannot outlive their nodes or be recycled during traversal.
        let key = Arc::as_ptr(&value.0) as usize;
        if let Some(mapped) = memo.get(&key) {
            return Ok(mapped.clone());
        }
        let mapped = match &value.0.coordinates {
            Coordinates::Recursive(scalar) => {
                let embedding = self.native_embedding(&scalar.numerator)?;
                let numerator = self
                    .field
                    .import_recursive(&unavailable(embedding.value(&scalar.numerator))?)?;
                let denominator = self
                    .field
                    .import_recursive(&unavailable(embedding.value(&scalar.denominator))?)?;
                numerator.multiply(&denominator.positive_reciprocal()?)?
            }
            Coordinates::Extension {
                numerator,
                denominator,
            } => {
                let generator = self
                    .generators
                    .iter()
                    .find(|map| map.source.shares_authority(value.field()))
                    .ok_or(SelectedPolynomialArithmeticError::IncompatibleField)?;
                let generator = self.field.lift(&generator.image)?;
                let numerator = self.evaluate_embedded(numerator, &generator, memo)?;
                let denominator = self.evaluate_embedded(denominator, &generator, memo)?;
                numerator.multiply(&denominator.positive_reciprocal()?)?
            }
        };
        memo.try_reserve(1).map_err(|_| StorageUnavailable)?;
        memo.insert(key, mapped.clone());
        Ok(mapped)
    }

    /// Evaluate ascending source coefficients at the mapped generator by Horner steps, sharing
    /// coefficient transports.
    fn evaluate_embedded(
        &self,
        coefficients: &[SelectedPolynomialValue],
        generator: &SelectedPolynomialValue,
        memo: &mut HashMap<usize, SelectedPolynomialValue>,
    ) -> ArithmeticResult<SelectedPolynomialValue> {
        let mut result = self.field.constant(Real::zero())?;
        for coefficient in coefficients.iter().rev() {
            result = result
                .multiply(generator)?
                .add(&self.embed_inner(coefficient, memo)?)?;
        }
        Ok(result)
    }

    /// Reuse a known correspondence or append a certified root after transporting its defining
    /// coefficients.
    fn append<C: SelectedAlgebraContext>(
        &mut self,
        source: SelectedPolynomialField,
        policy: &C,
    ) -> Result<(), SelectedPolynomialError<C::Error>> {
        if self.field.contains_field(&source)
            || self
                .generators
                .iter()
                .any(|map| map.source.shares_authority(&source))
        {
            return Ok(());
        }
        self.generators
            .try_reserve(1)
            .map_err(|_| StorageUnavailable)?;
        if let Some(image) = self.field.corresponding_generator(&source)? {
            self.generators.push(GeneratorEmbedding { source, image });
            return Ok(());
        }
        let FieldData::Extension {
            defining, interval, ..
        } = source.0.as_ref()
        else {
            return Err(SelectedPolynomialArithmeticError::NoPolynomialGenerator.into());
        };
        let mut memo = HashMap::new();
        let mut coefficients = reserved_row(defining.len()).map_err(|_| StorageUnavailable)?;
        for coefficient in defining {
            coefficients.push(self.embed_inner(coefficient, &mut memo)?);
        }
        let field = if let Some(image) =
            self.field
                .existing_generator(&coefficients, interval, policy)?
        {
            // The source field has already proved a unique real root in this
            // open selector. Exact coefficient transport and the checked
            // image therefore prove correspondence without another variable.
            // Keep the original field node and origin for later joins/replay.
            let mut monic = reserved_row(2).map_err(|_| StorageUnavailable)?;
            crate::work_budget::consume(crate::work_budget::WorkKind::AlgebraicPromotion, 1)
                .map_err(|_| {
                    SelectedPolynomialError::Uncertain(UncertaintyReason::BudgetExhausted)
                })?;
            monic.push(image.scale(&Real::from(-1))?);
            monic.push(self.field.constant(Real::one())?);
            SelectedPolynomialField(Arc::new(FieldData::Extension {
                parent: self.field.clone(),
                defining: coefficients,
                monic,
                interval: interval.clone(),
                origin: Some(GeneratorOrigin(source.clone())),
            }))
        } else {
            self.field.select_strict_with_origin(
                coefficients,
                interval.lower.clone(),
                interval.upper.clone(),
                Some(source.clone()),
                policy,
            )?
        };
        self.generators.push(GeneratorEmbedding {
            source,
            image: field.generator()?,
        });
        self.field = field;
        Ok(())
    }
}

impl SelectedPolynomialValue {
    /// Swap coordinates after an exact embedding transported a proof that the value is positive.
    /// This internal operation relies on the caller's denominator proof.
    fn positive_reciprocal(&self) -> ArithmeticResult<Self> {
        match &self.0.coordinates {
            Coordinates::Recursive(scalar) => self
                .field()
                .recursive_value(scalar.denominator.clone(), scalar.numerator.clone()),
            Coordinates::Extension {
                numerator,
                denominator,
            } => self
                .field()
                .extension_value(denominator.clone(), numerator.clone()),
        }
    }
}

/// Translate native absence into a construction error and preserve undecided predicate reasons.
fn require_native<T, E>(value: Classification<Option<T>>) -> Result<T, SelectedPolynomialError<E>> {
    match value {
        Classification::Decided(value) => Ok(unavailable(value)?),
        Classification::Uncertain(reason) => Err(SelectedPolynomialError::Uncertain(reason)),
    }
}

/// Join native radical towers over their shared base or the union of their selected root axes.
/// Return the maps needed beyond ancestor lifting.
fn join_native<C: SelectedAlgebraContext>(
    first: &RecursiveQuadraticField,
    second: &RecursiveQuadraticField,
    policy: &C,
) -> Result<(RecursiveQuadraticField, Vec<NativeEmbedding>), SelectedPolynomialError<C::Error>> {
    let first_base = first.retained_base();
    let second_base = second.retained_base();
    if Arc::ptr_eq(first_base, second_base) {
        let (joined, extensions) = require_native(
            first
                .joined_with(second, policy)
                .map_err(SelectedPolynomialError::Context)?,
        )?;
        let map = NativeEmbedding {
            source: second.clone(),
            target: joined.clone(),
            map: NativeMap::Extensions(extensions),
        };
        let mut maps = reserved_row(1).map_err(|_| StorageUnavailable)?;
        maps.push(map);
        return Ok((joined, maps));
    }
    let (sources, first_axes, second_axes) =
        match recursive_quadratic_source_union(first_base.sources(), second_base.sources()) {
            Classification::Decided(union) => union,
            Classification::Uncertain(reason) => {
                return Err(SelectedPolynomialError::Uncertain(reason));
            }
        };
    // Reuse the admitted base when the union adds no source axis. Rebuilding
    // an identical base here would destroy the first polynomial tower's
    // ancestry, forcing later consumption of an original operand to append
    // its generators again. Foreign radicals still use their exact embedding;
    // a genuinely new native radical may require rebuilding the polynomial path.
    if sources == first_base.sources() && first_axes.iter().copied().eq(0..sources.len()) {
        let (joined, foreign) = require_native(
            recursive_embed_foreign_field(
                second,
                first_base.clone(),
                second_axes,
                first.clone(),
                policy,
            )
            .map_err(SelectedPolynomialError::Context)?,
        )?;
        let map = NativeEmbedding {
            source: second.clone(),
            target: joined.clone(),
            map: NativeMap::Foreign(foreign),
        };
        let mut maps = reserved_row(1).map_err(|_| StorageUnavailable)?;
        maps.push(map);
        return Ok((joined, maps));
    }
    let embed_speed = |polynomial| {
        dense_tensor_embed_axes(polynomial, sources.len(), &first_axes)
            .and_then(|polynomial| dense_reduce_selected_tuple_relations(polynomial, &sources))
    };
    let first_speed = unavailable(embed_speed(first_base.first_speed_squared()))?;
    let second_speed = unavailable(embed_speed(first_base.second_speed_squared()))?;
    let base = unavailable(RecursiveQuadraticField::base(
        sources,
        first_speed,
        second_speed,
    ))?;
    let RecursiveQuadraticField::Base(target_base) = &base else {
        unreachable!()
    };
    let (rebased, source_base, extensions) = unavailable(recursive_rebase_field_preserving_base(
        first,
        target_base.clone(),
        &first_axes,
    ))?;
    let (joined, foreign) = require_native(
        recursive_embed_foreign_field(second, target_base.clone(), second_axes, rebased, policy)
            .map_err(SelectedPolynomialError::Context)?,
    )?;
    let mut maps = reserved_row(2).map_err(|_| StorageUnavailable)?;
    maps.push(NativeEmbedding {
        source: first.clone(),
        target: joined.clone(),
        map: NativeMap::Rebased {
            source: source_base,
            target: target_base.clone(),
            axes: first_axes,
            extensions,
        },
    });
    maps.push(NativeEmbedding {
        source: second.clone(),
        target: joined.clone(),
        map: NativeMap::Foreign(foreign),
    });
    Ok((joined, maps))
}
