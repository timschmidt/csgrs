//! Identity, ordered generator paths and embeddings of recursive fields.
//! The parent chain fixes the positive sheet chosen at each level.

use super::*;

impl RecursiveQuadraticField {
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

    /// Follow the shared parents once. A base contributes no extension,
    /// even when its two speed radicals are independent. The finite chain
    /// has one live allocation per extension, so the count fits in usize.
    fn base_and_depth(&self) -> (&Arc<RecursiveQuadraticBaseField>, usize) {
        let mut current = self;
        let mut depth = 0;
        loop {
            match current {
                Self::Base(base) => return (base, depth),
                Self::Extension(extension) => {
                    current = &extension.parent;
                    depth += 1;
                }
            }
        }
    }

    /// Borrow the original selected tuple and its speed equations.
    /// Walking the parent chain uses constant space and performs no
    /// arithmetic or allocation. Clone the handle only to retain it.
    pub fn retained_base(&self) -> &Arc<RecursiveQuadraticBaseField> {
        self.base_and_depth().0
    }

    /// Count the adjoined positive generators above the two-speed base.
    /// This uses one parent walk and no allocation. Equal defining squares
    /// at distinct levels still count separately.
    pub fn extension_depth(&self) -> usize {
        self.base_and_depth().1
    }

    /// Retain each positive generator in parent-before-child order.
    /// The base alone has an empty path. The handles preserve the exact
    /// defining squares and the identity of every shared ancestor.
    ///
    /// Reserve one handle per level before cloning any. A refused row
    /// gives [`UncertaintyReason::StorageUnavailable`]. Stopped work
    /// gives [`UncertaintyReason::BudgetExhausted`] before publication.
    /// For allocation-free inspection use [`Self::retained_base`] or
    /// [`Self::extension_depth`].
    pub fn extension_path(
        &self,
    ) -> Result<Vec<Arc<RecursiveQuadraticExtension>>, UncertaintyReason> {
        check_arithmetic_work()?;
        let mut extensions = crate::integer_interpolation::reserved_row(self.extension_depth())?;
        let mut current = self;
        while let Self::Extension(extension) = current {
            extensions.push(extension.clone());
            current = &extension.parent;
        }
        extensions.reverse();
        check_arithmetic_work()?;
        Ok(extensions)
    }

    /// Rebuilds this tower over an independently allocated but structurally
    /// identical dense base. Every positive extension generator is replayed
    /// in order, preserving its authored root sheet and correlations.
    /// A changed base gives `Unsupported`. A refused path, map or coefficient
    /// copy and a work stop propagate without publishing a partial tower.
    pub fn rebased_to_equivalent_base(
        &self,
        target_base: Arc<RecursiveQuadraticBaseField>,
    ) -> Result<(Self, Vec<RecursiveQuadraticExtensionEmbedding>), UncertaintyReason> {
        check_arithmetic_work()?;
        let source_base = self.retained_base();
        let source_path = self.extension_path()?;
        if !recursive_quadratic_bases_equivalent(source_base, &target_base) {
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
    /// zero gives `Unsupported`. Propagate a refused path, correspondence
    /// table or arithmetic operation without publishing a partial embedding.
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
        let source_base = self.retained_base();
        let source_path = self.extension_path()?;
        let target_base = target.retained_base();
        let target_path = target.extension_path()?;
        if !recursive_quadratic_bases_equivalent(source_base, target_base)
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
        Ok((target_base.clone(), embeddings))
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

    /// Keep the common prefix by identity. For each remaining level of
    /// `other`, try existing generators in construction order. Reuse the
    /// first proved equal positive root or append the transported square.
    /// The map covers only the levels beyond the shared prefix.
    ///
    /// A different base handle or unavailable exact transport gives
    /// decided absence. Failed path reservations, work stops and unresolved
    /// generator comparisons propagate without publishing a partial join.
    /// Shared field nodes and scalar arithmetic have separate storage costs.
    #[track_caller]
    #[allow(clippy::type_complexity)]
    pub fn joined_with<C: SelectedAlgebraContext>(
        &self,
        other: &Self,
        policy: &C,
    ) -> Result<Classification<Option<(Self, Vec<RecursiveQuadraticExtensionEmbedding>)>>, C::Error>
    {
        decided!(Classification::from(check_arithmetic_work()), Ok);
        if !Arc::ptr_eq(self.retained_base(), other.retained_base()) {
            return Ok(Classification::Decided(None));
        }
        let first_path = decided!(Classification::from(self.extension_path()), Ok);
        let second_path = decided!(Classification::from(other.extension_path()), Ok);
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
            let candidates = decided!(Classification::from(joined.extension_path()), Ok);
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
                            source.parent.extension_depth() + 1,
                            target.parent.extension_depth() + 1,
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
                        source.parent.extension_depth() + 1,
                        target.parent.extension_depth() + 1,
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
}
