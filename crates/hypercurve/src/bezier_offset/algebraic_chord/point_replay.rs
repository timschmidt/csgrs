//! Strict definitions and native graph references for retained chord points.

use super::*;

impl BezierAlgebraicChordPairPoint2 {
    /// Replay needs only the two nonzero supporting lines. Stored side and
    /// anchor-order certificates must be established again by the consumer.
    /// Work refusal propagates separately from incompatible evidence.
    pub(crate) fn strict_support_endpoints(&self) -> CurveResult<Option<[[CurvePoint2; 2]; 2]>> {
        Ok(
            admit_optional_projection(self.consume_policy(&CurveContext::STRICT))?.then(|| {
                [&self.data.first, &self.data.second].map(|line| {
                    let support = line.retained_support();
                    [support.start().clone(), support.end().clone()]
                })
            }),
        )
    }

    /// Identify a shared immutable intersection record during graph traversal.
    /// Independently constructed intersections can describe the same point.
    pub(crate) fn replay_storage_key(&self) -> *const () {
        triomphe::Arc::as_ptr(&self.data).cast()
    }
}

impl BezierAlgebraicChordParallelPoint2 {
    /// Export the directed source, origin and signed metric displacement for strict replay.
    /// The selected coordinates and their caches are rebuilt from this definition.
    /// Incompatible evidence has no strict definition. Denied work or a refused
    /// source owner propagates separately so a caller can retry.
    pub(crate) fn strict_definition(
        &self,
    ) -> crate::CurveResult<Option<crate::CurvePointDefinition2>> {
        if !admit_optional_projection(self.consume_policy(&CurveContext::STRICT))? {
            return Ok(None);
        }
        Ok(Some(crate::CurvePointDefinition2::ChordDisplacement {
            source: crate::Curve2::try_from(self.data.source.clone())?,
            origin: self.data.source_point.as_deref().cloned(),
            at_end: self.at_end,
            distance: self.data.distance.clone(),
            translation: [
                self.data.translation_x.clone(),
                self.data.translation_y.clone(),
            ],
            left_normal: self.data.direction == BezierAlgebraicChordUnitDisplacement2::LeftNormal,
        }))
    }

    /// Accept a directed chord or construct one from a native line. An explicit
    /// origin overrides either endpoint selection. Reject an incompatible source
    /// policy and propagate uncertainty when line nondegeneracy needs a proof.
    /// A refused explicit origin or displacement record blocks replay.
    pub(crate) fn from_replay_definition(
        source: crate::Curve2,
        origin: Option<CurvePoint2>,
        at_end: bool,
        distance: Real,
        translation: [Real; 2],
        left_normal: bool,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        let source = if let Some(crate::BezierSplitFragment2::AlgebraicChord(source)) =
            source.retained_fragment()
        {
            source.clone()
        } else if let Some(crate::CurveGeometry2::Line(line)) = source.geometry() {
            decided!(
                BezierAlgebraicChord2::try_new(
                    line.start().clone().into(),
                    line.end().clone().into(),
                    policy,
                )?,
                Ok
            )
        } else {
            return Err(CurveError::InvalidCurveParameter);
        };
        source.validate_policy(policy)?;
        let at_end = origin.is_none() && at_end;
        let direction = if left_normal {
            BezierAlgebraicChordUnitDisplacement2::LeftNormal
        } else {
            BezierAlgebraicChordUnitDisplacement2::Tangent
        };
        Ok(Classification::Decided(Self {
            data: BezierAlgebraicChordParallelData2::share(
                source,
                origin.map(storage::share).transpose()?,
                distance,
                translation,
                direction,
                policy,
            )?,
            at_end,
        }))
    }
    /// Graph identity includes the selected endpoint of a live shared recipe.
    pub(crate) fn replay_storage_key(&self) -> (bool, *const ()) {
        (self.at_end, triomphe::Arc::as_ptr(&self.data).cast())
    }

    /// Resolve an endpoint reference from the native graph. A recipe with an
    /// explicit origin has only one possible point for both encoded selectors.
    #[cfg(feature = "svg")]
    pub(crate) fn replay_endpoint(&self, at_end: bool) -> Self {
        Self {
            data: triomphe::Arc::clone(&self.data),
            at_end: self.data.source_point.is_none() && at_end,
        }
    }
}

#[cfg(test)]
mod tests;
