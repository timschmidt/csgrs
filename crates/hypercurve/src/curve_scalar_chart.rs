//! Source-bound scalar charts for exact finite curve images.

use std::{borrow::Cow, cmp::Ordering};

use crate::{
    BezierSplitFragment2, Curve2, CurveContext, CurveOperation2, CurveParameter2,
    CurveParameterRange2, ExactCurveError, ExactCurveResult, LineSeg2, Real, UncertaintyReason,
};

impl CurveParameter2 {
    /// Copy the rational query retained by this parameter, if present.
    ///
    /// Only a stored query supplies a recipe. Other scalar representations
    /// give `Ok(None)` even when their values admit a rational expression.
    /// Reversal changes N/D to (D−N)/D on the same selected point. All
    /// original pole exclusions remain in D. Binary operand history belongs
    /// to the original form and is absent from the scalar.
    ///
    /// A refused grid or row gives a construction blocker with
    /// [`UncertaintyReason::StorageUnavailable`]. The active work scope
    /// also governs the decision that no recipe exists. Replay with
    /// [`crate::CurvePointRationalForm2::parameter`] checks the quotient again.
    pub fn retained_rational_form(
        &self,
    ) -> ExactCurveResult<Option<crate::CurvePointRationalForm2>> {
        let result = match self.as_polynomial_query() {
            Some(query) => query
                .checked_query()
                .map(|source| Some(crate::CurvePointRationalForm2::retained_query(source))),
            None => crate::policy::decided_after_work(None),
        };
        ExactCurveError::decided(CurveOperation2::Construction, result)
    }

    /// Borrows a retained affine point definition when it authored this value.
    /// Replaying [`crate::CurvePointAffineForm2::parameter`] reconstructs the
    /// selected field from the same source; this view is not a proof flag.
    pub fn affine_form_source(&self) -> Option<&crate::CurvePointAffineForm2> {
        self.as_selected_fiber()
            .and_then(|parameter| parameter.affine_form_source())
            .or_else(|| self.as_recursive_projective()?.affine_form_source())
    }

    /// Evaluates `(x_scale*t + x_offset, y_scale*t + y_offset)` while retaining
    /// the parameter's selected authority. The two unit weights make the
    /// denominator one for every finite scalar parameter, including exterior
    /// values. Evaluation can still block on a parameter without a usable
    /// rational evaluation chart or when its proof exhausts the active budget.
    /// Refusing storage for the control points, weights or homogeneous net
    /// blocks line evaluation with [`UncertaintyReason::StorageUnavailable`].
    /// Scalar arithmetic can allocate separately.
    pub fn affine_point(
        &self,
        x_scale: Real,
        x_offset: Real,
        y_scale: Real,
        y_offset: Real,
    ) -> ExactCurveResult<crate::CurvePoint2> {
        use crate::policy::{check_curve_work, curve_result_with_work, require_projection};
        use crate::storage::workspace;
        use crate::{CurveFamily2::Line, Point2};

        let invalid = |cause| ExactCurveError::invalid(CurveOperation2::Evaluation, Line, cause);
        crate::policy::resolve_certified_operation(&crate::policy::principal_context(), |policy| {
            let source = curve_result_with_work(|| {
                let mut controls = require_projection(workspace(2))?;
                controls.push(Point2::try_new(x_offset.clone(), y_offset.clone())?);
                controls.push(Point2::try_new(x_offset + x_scale, y_offset + y_scale)?);
                let mut weights = require_projection(workspace(2))?;
                weights.resize(2, Real::one());
                crate::RationalBezier2::try_new(controls, weights)
            })
            .map_err(invalid)?;
            let point =
                crate::curve::curve_evaluation::rational_point(&source, self, Line, policy)?;
            check_curve_work().map_err(invalid)?;
            Ok(point)
        })
        .map(crate::CurveOutcome::into_value)
    }
}

/// A complete finite curve image with a scalar parameter chart.
///
/// The original curve remains available through [`Self::source`]. A retained
/// chord with a certified authored affine support is reparameterized on that
/// support, retaining both endpoint fields. Conservative bounds select an
/// enclosing authored interval; they do not replace either exact endpoint.
/// This view carries no claim about an earlier construction's fidelity.
#[derive(Clone, Debug)]
pub struct CurveScalarChart2<'a> {
    /// Original finite curve used to check membership before transporting a parameter.
    source: &'a Curve2,
    /// Same directed image, expressed in the chart consumed by scalar operations.
    curve: Cow<'a, Curve2>,
    /// How an incident parameter on the original curve reaches the image chart.
    transport: ParameterTransport,
}

/// Exact coordinate changes used when exposing the finite image.
#[derive(Clone, Debug)]
enum ParameterTransport {
    /// Retain the original parameter and its selection evidence.
    Identity,
    /// Evaluate at 1 − t on a native Bézier with reversed controls.
    ReflectedUnit,
    /// Recover the affine coordinate of the incident point on this oriented line.
    IncidentLine(
        /// The line whose zero and one define the chart's affine coordinate.
        LineSeg2,
    ),
}

impl<'a> CurveScalarChart2<'a> {
    /// Borrows the original curve and its retained construction evidence.
    pub const fn source(&self) -> &'a Curve2 {
        self.source
    }

    /// Borrows the exact finite image in the scalar chart.
    pub fn curve(&self) -> &Curve2 {
        &self.curve
    }

    /// Transports an incident source parameter into the scalar chart.
    /// Evaluate on the source first to check membership. Even an identity
    /// transfer requires a live work scope. An incident line recovers the
    /// coordinate under strict predicates and can block on unresolved order.
    pub fn parameter(&self, parameter: &CurveParameter2) -> ExactCurveResult<CurveParameter2> {
        let transport = || {
            let point = self.source.point_at(parameter)?;
            let line = match &self.transport {
                ParameterTransport::Identity => return Ok(parameter.clone()),
                ParameterTransport::ReflectedUnit => {
                    return parameter.affine_image(&Real::from(-1), &Real::one());
                }
                ParameterTransport::IncidentLine(line) => line,
            };
            crate::policy::resolve_certified_operation(&CurveContext::STRICT, |policy| {
                crate::bezier_offset::affine_line_parameter_at_incident_point(line, &point, policy)
            })
            .map_err(|cause| {
                ExactCurveError::invalid(CurveOperation2::Evaluation, self.source.family(), cause)
            })
            .and_then(|outcome| {
                ExactCurveError::decided(CurveOperation2::Evaluation, outcome.into_value())
            })
        };
        crate::curve::curve_operation_with_work(
            CurveOperation2::Evaluation,
            Some(self.source.family()),
            transport,
        )
    }
}

impl Curve2 {
    /// Proves a complete finite scalar parameterization without fitting.
    ///
    /// In the authored unit interval, retained Béziers use checked native
    /// restrictions. A reversed full native chart maps the original parameter
    /// to 1 − t. Exterior intervals keep their finite source chart and its
    /// denominator guards. Point-ordered chords require a certified affine
    /// support. A chart with no supported scalar conversion returns a typed
    /// blocker. The view retains the original source and endpoint selections.
    /// An exhausted scope blocks even a borrowed identity chart.
    /// Refusing a chord's coefficient rows or support points blocks
    /// [native topology](CurveOperation2::NativeTopology) with
    /// [storage unavailable](UncertaintyReason::StorageUnavailable).
    pub fn scalar_chart(&self) -> ExactCurveResult<CurveScalarChart2<'_>> {
        let build = || {
            let invalid = |cause| {
                ExactCurveError::invalid(CurveOperation2::NativeTopology, self.family(), cause)
            };
            let authored = match self.retained_fragment() {
                Some(BezierSplitFragment2::RetainedBezier { source_curve, .. }) => {
                    Some(Curve2::try_from(source_curve.clone()).map_err(invalid)?)
                }
                Some(BezierSplitFragment2::SelectedFiber(fragment)) => fragment
                    .rational_curve()
                    .cloned()
                    .map(Curve2::try_from)
                    .transpose()
                    .map_err(invalid)?,
                _ => None,
            };
            if let Some(source) = authored
                && let Some(curve) = source.authored_subrange(
                    self.parameter_domain().start().clone(),
                    self.parameter_domain().end().clone(),
                    &CurveContext::STRICT,
                )?
            {
                let (curve, transport) = if self.source_traversal_is_reversed() {
                    let transport = if curve.geometry().is_some() {
                        ParameterTransport::ReflectedUnit
                    } else {
                        ParameterTransport::Identity
                    };
                    (curve.reversed()?, transport)
                } else {
                    (curve, ParameterTransport::Identity)
                };
                return Ok(CurveScalarChart2 {
                    source: self,
                    curve: Cow::Owned(curve),
                    transport,
                });
            }
            // Exact endpoint markers 0 and 1 do not make a point-ordered chord
            // an affine scalar chart. Its interior still belongs to the chord.
            if !matches!(
                self.retained_fragment(),
                Some(
                    BezierSplitFragment2::AlgebraicChord(_)
                        | BezierSplitFragment2::AlgebraicCuspSemicircle(_)
                )
            ) {
                return Ok(CurveScalarChart2 {
                    source: self,
                    curve: Cow::Borrowed(self),
                    transport: ParameterTransport::Identity,
                });
            }
            crate::policy::resolve_certified_operation(&CurveContext::STRICT, |policy| {
                self.scalar_chord_chart(policy)
            })
            .map(crate::CurveOutcome::into_value)
        };
        crate::curve::curve_operation_with_work(
            CurveOperation2::NativeTopology,
            Some(self.family()),
            build,
        )
    }

    /// Enclose a certified chord on its affine support, then trim to the
    /// incident endpoints. An unproved support or endpoint order blocks
    /// construction. A full native line uses its traversal as its parameter axis.
    fn scalar_chord_chart(&self, policy: &CurveContext) -> ExactCurveResult<CurveScalarChart2<'_>> {
        let operation = CurveOperation2::NativeTopology;
        let invalid = |cause| ExactCurveError::invalid(operation, self.family(), cause);
        let blocked =
            || ExactCurveError::blocked(operation, self.family(), UncertaintyReason::Unsupported);
        let Some(BezierSplitFragment2::AlgebraicChord(chord)) = self.retained_fragment() else {
            return Err(blocked());
        };
        let support = chord
            .strict_provenance_support_line(policy)
            .map_err(invalid)?
            .ok_or_else(blocked)?;
        let bounds = ExactCurveError::decided(
            operation,
            chord
                .conservative_bounds_refined(0, policy)
                .map_err(invalid)?,
        )?;
        let (dx, dy) = support.delta();
        let (origin, delta, lower, upper) = match crate::classify::real_sign(&dx, policy) {
            Some(hyperreal::RealSign::Positive | hyperreal::RealSign::Negative) => {
                (support.start().x(), dx, bounds.min_x(), bounds.max_x())
            }
            Some(hyperreal::RealSign::Zero) => {
                (support.start().y(), dy, bounds.min_y(), bounds.max_y())
            }
            None => {
                return Err(ExactCurveError::blocked(
                    operation,
                    self.family(),
                    UncertaintyReason::RealSign,
                ));
            }
        };
        let endpoint = |coordinate: &Real| -> crate::CurveResult<_> {
            let t = ((coordinate - origin) / &delta)?;
            let [x, y] = support
                .start()
                .affine_coordinates(support.end(), &(Real::one() - &t), &t);
            crate::Point2::try_new(x, y)
        };
        let line = LineSeg2::try_new(
            endpoint(lower).map_err(invalid)?,
            endpoint(upper).map_err(invalid)?,
        )
        .map_err(invalid)?;
        let parameter = |point: &crate::CurvePoint2| {
            ExactCurveError::decided(
                operation,
                crate::bezier_offset::affine_line_parameter_at_incident_point(&line, point, policy)
                    .map_err(invalid)?,
            )
        };
        let mut start = parameter(&self.start())?;
        let mut end = parameter(&self.end())?;
        let reversed = match ExactCurveError::decided(
            operation,
            start.cmp_by_refinement(&end, policy).map_err(invalid)?,
        )? {
            Ordering::Less => false,
            Ordering::Greater => {
                std::mem::swap(&mut start, &mut end);
                true
            }
            Ordering::Equal => return Err(invalid(crate::CurveError::InvalidCurveRange)),
        };
        let range = CurveParameterRange2::try_new(start, end)?;
        let curve = Curve2::try_from(line.clone())
            .map_err(invalid)?
            .restrict_source(range)?;
        let curve = if reversed { curve.reversed()? } else { curve };
        let line = match curve.geometry() {
            Some(crate::CurveGeometry2::Line(native)) => native.clone(),
            _ => line,
        };
        Ok(CurveScalarChart2 {
            source: self,
            curve: Cow::Owned(curve),
            transport: ParameterTransport::IncidentLine(line),
        })
    }
}

/// Evaluate the exterior parameter −2 on (1+3t, 4−2t). Refusing either
/// input row, either control owner or the projected point must withhold
/// the image. Retry must still certify the extrapolated point (−5,8).
#[cfg(test)]
#[test]
fn affine_point_storage() {
    use crate::bezier_offset::{matching_rows, refuse_matching_row as deny};
    use crate::test_support::{after_denial, point};
    use crate::{CancellationToken, CurveFamily2, Point2, PredicatePolicy, WorkBudget, WorkKind};

    let parameter = CurveParameter2::from(Real::from(-2));
    let image = || parameter.affine_point(3.into(), 1.into(), (-2).into(), 4.into());
    let blocked = |reason| {
        Err(ExactCurveError::blocked(
            CurveOperation2::Evaluation,
            CurveFamily2::Line,
            reason,
        ))
    };
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let outcome = crate::evaluate_under(policy, || {
            let storage = blocked(UncertaintyReason::StorageUnavailable);
            assert_eq!(deny::<Point2, _>(2, 0, image), storage);
            assert_eq!(deny::<Real, _>(2, 0, image), storage);
            // Scalar sums can allocate the same layout as the point owner.
            // Count the prefix before the second control. The projected
            // coordinates are the final matching allocation on this chart.
            let second = matching_rows::<(usize, [Real; 2])>(1, || {
                let start = point(1, 4);
                drop((start.x() + Real::from(3), start.y() + Real::from(-2)));
            });
            let projected = matching_rows::<(usize, [Real; 2])>(1, || drop(image().unwrap())) - 1;
            assert!(0 < second && second < projected);
            for skip in [0, second, projected] {
                assert_eq!(deny::<(usize, [Real; 2]), _>(1, skip, image), storage);
            }
        });
        outcome.certified().unwrap();
        let exhausted = blocked(UncertaintyReason::BudgetExhausted);
        after_denial(|| assert_eq!(image(), exhausted));
        // Interrupt the two inputs and then the homogeneous control net.
        for skip in 0..3 {
            let token = CancellationToken::new();
            let attempt = crate::evaluate_with_cancellable_budget(
                policy,
                WorkBudget::UNLIMITED,
                &token,
                || {
                    assert_eq!(
                        crate::storage::interrupt_workspace(2, skip, Some(token.clone()), image),
                        exhausted
                    );
                },
            );
            assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::Cancellation);
        }
        let retry = crate::evaluate_under(policy, image)
            .certified()
            .unwrap()
            .unwrap();
        assert_eq!(retry.coordinates(), Some(&point(-5, 8)));
    }
}
