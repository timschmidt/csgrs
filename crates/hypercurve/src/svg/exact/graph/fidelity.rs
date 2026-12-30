//! Replay fidelity from source definitions and checked edits, never flags.
use super::*;
use crate::curve::{
    ParallelFidelityConstruction2, ParallelFidelityEdit2, ParallelFidelityReceipt2,
    ParallelFidelitySource2, ParallelFidelityStep2,
};
use crate::{
    BezierParallelApproximationCurve2, BezierParallelVerificationOptions,
    CurveParallelFidelityMetric2, ParamRange,
};
use std::sync::OnceLock;
use triomphe::Arc as Shared;

/// Graph tag for an ordered source path, its signed distance, verifier depth, and historical qualification.
pub(in crate::svg::exact) const CONSTRUCTION: u8 = 33;
/// Graph tag for a candidate and its claimed relation to one source span. Reading it rechecks the claim.
pub(in crate::svg::exact) const ROOT: u8 = 34;
/// Graph tag for restricting a checked parent curve to the stored parameter endpoints.
pub(in crate::svg::exact) const RESTRICTION: u8 = 35;
/// Graph tag for reversing the traversal of a checked parent curve.
pub(in crate::svg::exact) const REVERSAL: u8 = 36;
/// Graph tag for six affine coefficients that must reconstruct a valid similarity on replay.
pub(in crate::svg::exact) const SIMILARITY: u8 = 37;
/// Graph tag for an indexed fragment of the parent’s native Bézier decomposition.
pub(in crate::svg::exact) const NATIVE_SPAN: u8 = 38;
/// Graph tag for an affine edit whose replay must yield a single native curve.
pub(in crate::svg::exact) const AFFINE: u8 = 39;

impl GraphWriter {
    /// Write the parent definitions and edit lineage for a curve carrying a fidelity receipt.
    pub(super) fn fidelity_curve(&mut self, curve: &Curve2) -> SvgResult<u32> {
        self.fidelity_scope(|writer| writer.fidelity_curve_inner(curve))
    }

    /// Bound nested construction and edit writes, restoring the active depth on success or error.
    fn fidelity_scope<T>(
        &mut self,
        operation: impl FnOnce(&mut Self) -> SvgResult<T>,
    ) -> SvgResult<T> {
        if self.active_fidelity_depth >= self.max_point_depth {
            return Err(SvgError::SizeOverflow {
                limit: "retained fidelity definition depth",
            });
        }
        self.active_fidelity_depth += 1;
        let result = operation(self);
        self.active_fidelity_depth -= 1;
        result
    }

    /// Share a receipt’s root across descendants. Write the construction and candidate before referencing them.
    fn fidelity_curve_inner(&mut self, curve: &Curve2) -> SvgResult<u32> {
        let (receipt, step) = curve.parallel_fidelity_replay().expect("fidelity lineage");
        let key = Shared::as_ptr(receipt);
        let root = if let Some(index) = self.fidelity_roots.get(&key) {
            *index
        } else {
            let construction = self.fidelity_construction(&receipt.source.construction)?;
            let candidate =
                self.native_curve(receipt.candidate.as_ref().expect("published candidate"))?;
            let index = self.begin(ROOT)?;
            self.point_depths[index as usize] = next_depth(
                self.point_depths[construction as usize].max(self.point_depths[candidate as usize]),
                self.max_point_depth,
            )?;
            self.writer.write_u32(construction)?;
            self.writer.write_len(receipt.source.index)?;
            self.writer.write_u32(candidate)?;
            self.writer.write_real(receipt.source_range.start())?;
            self.writer.write_real(receipt.source_range.end())?;
            self.writer.write_bool(
                receipt.metric == CurveParallelFidelityMetric2::SameParameterEuclidean,
            )?;
            self.writer.write_real(&receipt.error_bound)?;
            remember(&mut self.fidelity_roots, key, index)?;
            index
        };
        self.fidelity_step(root, step)
    }

    /// Write a shared construction once. Recompute its graph depth from the referenced source curves.
    fn fidelity_construction(
        &mut self,
        construction: &Shared<ParallelFidelityConstruction2>,
    ) -> SvgResult<u32> {
        let key = Shared::as_ptr(construction);
        if let Some(index) = self.fidelity_constructions.get(&key) {
            return Ok(*index);
        }
        let curves = self.curve_references(&construction.path)?;
        let depth = curves
            .iter()
            .map(|&i| self.point_depths[i as usize])
            .max()
            .unwrap_or(0);
        let depth = next_depth(depth, self.max_point_depth)?;
        let index = self.begin(CONSTRUCTION)?;
        self.point_depths[index as usize] = depth;
        self.writer.write_len(curves.len())?;
        for curve in curves {
            self.writer.write_u32(curve)?;
        }
        self.writer.write_real(&construction.distance)?;
        self.writer.write_len(construction.max_verification_depth)?;
        // Retain a weaker historical qualification, but never use it as proof.
        self.writer.write_bool(
            *construction
                .qualified
                .get()
                .expect("published construction"),
        )?;
        remember(&mut self.fidelity_constructions, key, index)?;
        Ok(index)
    }

    /// A root with no edits already identifies the curve. Enter the depth guard for each retained edit.
    fn fidelity_step(
        &mut self,
        root: u32,
        step: Option<&Shared<ParallelFidelityStep2>>,
    ) -> SvgResult<u32> {
        let Some(step) = step else {
            return Ok(root);
        };
        self.fidelity_scope(|writer| writer.fidelity_step_inner(root, step))
    }

    /// Write parent edits first and reuse previously written steps by allocation identity.
    fn fidelity_step_inner(
        &mut self,
        root: u32,
        step: &Shared<ParallelFidelityStep2>,
    ) -> SvgResult<u32> {
        let key = Shared::as_ptr(step);
        if let Some(index) = self.fidelity_steps.get(&key) {
            return Ok(*index);
        }
        let parent = self.fidelity_step(root, step.parent.as_ref())?;
        let tag = match &step.edit {
            ParallelFidelityEdit2::Restriction(..) => RESTRICTION,
            ParallelFidelityEdit2::Reversal => REVERSAL,
            ParallelFidelityEdit2::Similarity(_) => SIMILARITY,
            ParallelFidelityEdit2::NativeSpan(_) => NATIVE_SPAN,
            ParallelFidelityEdit2::Affine(_) => AFFINE,
        };
        let index = self.begin(tag)?;
        self.point_depths[index as usize] =
            next_depth(self.point_depths[parent as usize], self.max_point_depth)?;
        self.writer.write_u32(parent)?;
        match &step.edit {
            ParallelFidelityEdit2::Restriction(start, end, _) => {
                self.writer.write_real(start)?;
                self.writer.write_real(end)?;
            }
            ParallelFidelityEdit2::Reversal => {}
            ParallelFidelityEdit2::Similarity(map) => {
                let (a, b, c, d, x, y) = map.affine_components();
                for v in [a, b, c, d, x, y] {
                    self.writer.write_real(v)?;
                }
            }
            ParallelFidelityEdit2::NativeSpan(span) => self.writer.write_len(*span)?,
            ParallelFidelityEdit2::Affine(coefficients) => {
                for value in coefficients {
                    self.writer.write_real(value)?;
                }
            }
        }
        remember(&mut self.fidelity_steps, key, index)?;
        Ok(index)
    }
}

/// Admit one more graph level only if its depth is representable and within the inclusive limit.
fn next_depth(depth: usize, limit: usize) -> SvgResult<usize> {
    depth
        .checked_add(1)
        .filter(|&d| d <= limit)
        .ok_or(SvgError::SizeOverflow {
            limit: "retained fidelity definition depth",
        })
}

/// Rebuild constructions and edits in reference order under STRICT. Reject missing parents, invalid edits,
/// graph depth overflow, and exhausted work. A fidelity root requires a fresh geometric proof.
pub(super) fn read_definition(
    tag: u8,
    reader: &mut ExactReader<'_>,
    definitions: &[Definition],
    depths: &[usize],
    max_depth: usize,
    max_verification_depth: usize,
) -> SvgResult<(Definition, usize)> {
    if hypersolve::work_budget::exhaustion().is_some() {
        return Err(SvgError::Exact(ExactCurveError::blocked_unattributed(
            CurveOperation2::Construction,
            crate::UncertaintyReason::BudgetExhausted,
        )));
    }
    let strict = &CurveContext::STRICT;
    if tag == CONSTRUCTION {
        let mut deepest = 0;
        let curves = read_curve_references(reader, definitions, |i| {
            deepest = deepest.max(depths[i]);
        })?;
        let depth = next_depth(deepest, max_depth)?;
        let path = CurvePath2::try_new_raw(curves, strict).map_err(SvgError::Exact)?;
        let distance = reader.read_real()?;
        let max_verification_depth = reader.read_len()?;
        if max_verification_depth == 0 {
            return Err(malformed("zero fidelity verification depth"));
        }
        let qualified = OnceLock::new();
        qualified
            .set(reader.read_bool()?)
            .expect("new construction");
        return Ok((
            Definition::FidelityConstruction(
                crate::storage::share(ParallelFidelityConstruction2 {
                    path,
                    distance,
                    max_verification_depth,
                    qualified,
                })
                .map_err(construction_error)?,
            ),
            depth,
        ));
    }
    if tag == ROOT {
        return read_root(
            reader,
            definitions,
            depths,
            max_depth,
            max_verification_depth,
        );
    }
    let parent_index = reader.read_len()?;
    let parent = curve_reference(definitions, parent_index)?;
    let depth = next_depth(depths[parent_index], max_depth)?;
    if parent.parallel_fidelity().is_none() {
        return Err(malformed("fidelity edit without a checked source receipt"));
    }
    let curve = match tag {
        RESTRICTION => {
            let start = reader.read_real()?;
            let end = reader.read_real()?;
            parent
                .subcurve_raw(start, end, strict)
                .map_err(SvgError::Exact)?
        }
        REVERSAL => parent.reversed_raw(strict).map_err(SvgError::Exact)?,
        SIMILARITY => {
            let a = reader.read_real()?;
            let b = reader.read_real()?;
            let c = reader.read_real()?;
            let d = reader.read_real()?;
            let x = reader.read_real()?;
            let y = reader.read_real()?;
            let map =
                crate::Similarity2::try_from_real_affine(a, b, c, d, x, y).map_err(|cause| {
                    SvgError::Exact(ExactCurveError::invalid_unattributed(
                        CurveOperation2::Transformation,
                        cause,
                    ))
                })?;
            parent
                .transform_similarity_raw(&map, strict)
                .map_err(SvgError::Exact)?
        }
        NATIVE_SPAN => {
            let index = reader.read_len()?;
            let spans = parent
                .native_bezier_fragments_with_policy(strict)
                .map_err(SvgError::Exact)?
                .into_value();
            spans
                .get(index)
                .ok_or_else(|| malformed("invalid fidelity native span index"))?
                .clone()
                .into_curve()
                .map_err(SvgError::Exact)?
        }
        AFFINE => {
            let m00 = reader.read_real()?;
            let m01 = reader.read_real()?;
            let m10 = reader.read_real()?;
            let m11 = reader.read_real()?;
            let tx = reader.read_real()?;
            let ty = reader.read_real()?;
            let map = crate::svg::ExactAffine2 {
                m00,
                m01,
                m10,
                m11,
                tx,
                ty,
            };
            // The writer selects a native span before recording its affine image.
            // Keep ordinary chart checks for inputs that still need that selection.
            let mut curves = match parent.geometry() {
                None | Some(CurveGeometry2::CircularArc(_)) => {
                    crate::svg::transform_curve(parent, &map)?
                }
                Some(_) => crate::svg::transform_native_fidelity_affine(parent, &map)?,
            };
            if curves.len() != 1 {
                return Err(malformed("affine fidelity edit requires one native span"));
            }
            curves.pop().expect("one span")
        }
        _ => return Err(malformed("unknown fidelity edit")),
    };
    Ok((Definition::Curve(curve), depth))
}

/// Recheck the polynomial candidate against the restricted analytic parallel within the reader’s
/// verification depth, or reproduce the exact single-span construction. Publish a receipt only
/// after the claimed metric, source range, and candidate pass their checks.
fn read_root(
    reader: &mut ExactReader<'_>,
    definitions: &[Definition],
    depths: &[usize],
    max_depth: usize,
    max_verification_depth: usize,
) -> SvgResult<(Definition, usize)> {
    let strict = &CurveContext::STRICT;
    let construction_index = reader.read_len()?;
    let construction = match definitions.get(construction_index) {
        Some(Definition::FidelityConstruction(source)) => source.clone(),
        _ => return Err(malformed("invalid fidelity construction reference")),
    };
    let index = reader.read_len()?;
    let source = construction
        .path
        .curves()
        .get(index)
        .ok_or_else(|| malformed("invalid fidelity source index"))?;
    let candidate_index = reader.read_len()?;
    let candidate = curve_reference(definitions, candidate_index)?;
    let depth = next_depth(
        depths[construction_index].max(depths[candidate_index]),
        max_depth,
    )?;
    let mut geometry = candidate
        .geometry()
        .ok_or_else(|| malformed("fidelity candidate must be a native primitive"))?
        .clone();
    let start = reader.read_real()?;
    let end = reader.read_real()?;
    let pointwise = reader.read_bool()?;
    let error_bound = reader.read_real()?;
    let verification_leaf_count;
    if pointwise {
        let restricted = source
            .subcurve_raw(start.clone(), end.clone(), strict)
            .map_err(SvgError::Exact)?;
        let parallel = match restricted.geometry() {
            Some(CurveGeometry2::QuadraticBezier(c)) => {
                c.parallel_left(construction.distance.clone())
            }
            Some(CurveGeometry2::CubicBezier(c)) => c.parallel_left(construction.distance.clone()),
            _ => {
                return Err(malformed(
                    "pointwise fidelity requires a polynomial Bezier source",
                ));
            }
        }
        .map_err(|cause| {
            SvgError::Exact(ExactCurveError::invalid_unattributed(
                CurveOperation2::Offset,
                cause,
            ))
        })?;
        let candidate = match &geometry {
            CurveGeometry2::QuadraticBezier(c) => {
                BezierParallelApproximationCurve2::Quadratic(c.clone())
            }
            CurveGeometry2::CubicBezier(c) => BezierParallelApproximationCurve2::Cubic(c.clone()),
            _ => {
                return Err(malformed(
                    "pointwise fidelity requires a polynomial candidate",
                ));
            }
        };
        let options = BezierParallelVerificationOptions::try_new_with_policy(
            error_bound.clone(),
            max_verification_depth,
            strict,
        )
        .map_err(SvgError::Exact)?;
        let (proof, reached) = parallel
            .verify_polynomial_candidate_with_depth_diagnostic(candidate, &options, strict)
            .map_err(|cause| {
                SvgError::Exact(ExactCurveError::invalid_unattributed(
                    CurveOperation2::Construction,
                    cause,
                ))
            })?;
        if reached {
            return Err(SvgError::SizeOverflow {
                limit: "parallel verification depth",
            });
        }
        let proof = ExactCurveError::decided(CurveOperation2::Construction, proof)
            .map_err(SvgError::Exact)?;
        verification_leaf_count = proof.leaf_count();
    } else {
        if start != Real::zero() || end != Real::one() || !error_bound.definitely_zero() {
            return Err(malformed("invalid exact parallel fidelity range or bound"));
        }
        let curves = checked_storage(storage::singleton(source.clone()))?;
        let path = CurvePath2::try_new_raw(curves, strict).map_err(SvgError::Exact)?;
        let options =
            BezierParallelVerificationOptions::try_new_with_policy(Real::one(), 1, strict)
                .map_err(SvgError::Exact)?;
        let expected = ExactCurveError::decided(
            CurveOperation2::Offset,
            path.approximate_parallel_blend2d_certified_with_policy(
                construction.distance.clone(),
                &options,
                strict,
            )
            .map_err(SvgError::Exact)?,
        )
        .map_err(SvgError::Exact)?;
        let [expected] = expected.path().curves() else {
            return Err(malformed("exact parallel has multiple outputs"));
        };
        if expected
            .parallel_fidelity()
            .is_none_or(|r| r.metric() != CurveParallelFidelityMetric2::ExactImage)
            || expected.geometry() != Some(&geometry)
        {
            return Err(malformed("unproved exact parallel candidate"));
        }
        geometry = expected.geometry().expect("checked primitive").clone();
        verification_leaf_count = 0;
    }
    let family = geometry.family();
    let curve = Curve2::try_from(geometry)
        .map_err(|cause| super::super::native_error(family, cause))?
        .with_parallel_fidelity(ParallelFidelityReceipt2 {
            source: crate::storage::share(ParallelFidelitySource2 {
                construction,
                index,
            })
            .map_err(|cause| super::super::native_error(family, cause))?,
            source_range: ParamRange::new(start, end),
            metric: if pointwise {
                CurveParallelFidelityMetric2::SameParameterEuclidean
            } else {
                CurveParallelFidelityMetric2::ExactImage
            },
            error_bound,
            verification_leaf_count,
            candidate: None,
        })
        .map_err(|cause| super::super::native_error(family, cause))?;
    Ok((Definition::Curve(curve), depth))
}

#[cfg(test)]
/// Malformed fidelity records, replay depth, and proof validation fixtures.
mod tests;
