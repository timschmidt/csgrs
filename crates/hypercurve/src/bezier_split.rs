//! Exact subdivision and retained parameter ranges for Bézier curves.
//!
//! Order cuts and check endpoint evidence before publishing any fragments.
//! Rational scalar cuts permit de Casteljau subdivision. A pair with an
//! irrational or isolated cut keeps its source chart, traversal and any
//! required endpoint images. Later operations can still compare positions
//! in the selected parameter field.
//!
//! Polynomial subdivision is affine. Rational curves use homogeneous
//! controls, so an interior control at infinity need not invalidate a
//! finite span. An unresolved required predicate or refused resource
//! blocks the split without exposing a partial fragment list. A proved
//! exterior endpoint invalidates a unit restriction even if the opposite
//! endpoint is unresolved. Affine extensions have separate domain checks.

use hyperreal::{Real, RealSign};
use std::cmp::Ordering;

use crate::CurvePoint2;
use crate::bezier_offset::{
    BezierAlgebraicChordParameter2, BezierAlgebraicCuspSemicircleParameter2,
};
use crate::bezier_offset::{
    BezierAlgebraicSelectedFiberParameter2, BezierRecursiveChordContactLocation2,
    BezierRecursiveProjectiveParameter2,
};
use crate::classify::{compare_reals, in_closed_unit_interval, is_zero};
use crate::policy::{decided_after_work, optional_predicate, require_projection};
use crate::rational_bezier_general::{project_homogeneous, prove_on_either_axis};
use crate::selected_scalar::SelectedScalar2;
use crate::{
    Axis2, BezierAlgebraicChord2, BezierAlgebraicCuspSemicircleFragment2,
    BezierAlgebraicEndpointImage2, BezierAlgebraicParameter2, BezierEndpoint, BezierParallel2,
    BezierParameter2, BezierParameterRange2, Classification, CubicBezier2, Curve2, CurveContext,
    CurveError, CurveResult, HomogeneousControl2, LineSeg2, Point2, QuadraticBezier2,
    RationalBezier2, RationalQuadraticBezier2, Similarity2, UncertaintyReason,
};
use hypersolve::represented_root::scalar_in_open_interval;

/// Exact local parameter on any supported curve carrier.
///
/// A direct [`BezierParameter2`] holds a real or an isolated root. Other
/// scalar cuts retain a query, a selected fiber or a recursive field.
/// Chords and cusp joins can instead order points in a geometric chart.
/// [`Self::as_bezier_parameter`] borrows only the direct representation.
/// Use [`Self::compare`] to order compatible cuts by value.
#[derive(Clone, Debug)]
pub struct CurveParameter2 {
    /// Parameter definition used for comparison, evaluation and chart changes.
    data: CurveParameterData2,
}

carrier_traits!(CurveParameter2 { data });

/// How a split boundary is selected on its carrier. Only scalar charts
/// support direct polynomial queries in the parameter.
#[derive(Clone, Debug)]
enum CurveParameterData2 {
    /// An ordinary parameter or a value retained over a selected field.
    Scalar(
        /// Scalar value or retained query with its original selection.
        SelectedScalar2,
    ),
    /// A cut ordered along a particular directed line segment.
    AlgebraicChord(
        /// Directed support and the selected point identifying the cut.
        BezierAlgebraicChordParameter2,
    ),
    /// A cut on an algebraic cusp semicircle. `complement` marks a transient
    /// corner-extension cut on the other oriented half of the same supporting
    /// circle; rebuilt fragments retain their own ordinary carrier domain.
    AlgebraicCusp {
        /// Local coordinate or mapped selection on the chosen half-circle.
        parameter: BezierAlgebraicCuspSemicircleParameter2,
        /// Select the opposite semicircle for a temporary extension.
        complement: bool,
    },
}

impl PartialEq for CurveParameter2 {
    /// Compare like representations. Cusp cuts require shared local
    /// evidence and matching extension flags. The supporting curves
    /// determine whether equal coordinates name the same point.
    /// Use [`Self::compare`] for numeric order.
    fn eq(&self, other: &Self) -> bool {
        match (&self.data, &other.data) {
            (CurveParameterData2::Scalar(first), CurveParameterData2::Scalar(second)) => {
                first == second
            }
            (
                CurveParameterData2::AlgebraicChord(first),
                CurveParameterData2::AlgebraicChord(second),
            ) => first == second,
            (
                CurveParameterData2::AlgebraicCusp {
                    parameter: first,
                    complement: first_complement,
                },
                CurveParameterData2::AlgebraicCusp {
                    parameter: second,
                    complement: second_complement,
                },
            ) => first_complement == second_complement && first.shares_exact_evidence(second),
            _ => false,
        }
    }
}

impl From<Real> for CurveParameter2 {
    /// Keep the exact real as a direct Bézier parameter without checking a carrier domain.
    fn from(value: Real) -> Self {
        Self::from(BezierParameter2::Exact(value))
    }
}

impl From<BezierParameter2> for CurveParameter2 {
    /// Keep the original scalar or selected root, including its isolator.
    fn from(parameter: BezierParameter2) -> Self {
        Self::from_selected_scalar(SelectedScalar2::Bezier(parameter))
    }
}

impl CurveParameter2 {
    /// Use a scalar definition directly without constructing a new univariate root.
    const fn from_selected_scalar(scalar: SelectedScalar2) -> Self {
        Self {
            data: CurveParameterData2::Scalar(scalar),
        }
    }

    /// Replays a scalar polynomial in this parameter's existing exact field.
    /// Point-ordered chord and circle charts require their geometric authority.
    pub(crate) fn polynomial_sign(
        &self,
        coefficients: &[Real],
        policy: &CurveContext,
    ) -> CurveResult<Classification<hyperreal::RealSign>> {
        match &self.data {
            CurveParameterData2::Scalar(scalar) => scalar.polynomial_sign(coefficients, policy),
            _ => Ok(Classification::Uncertain(UncertaintyReason::Unsupported)),
        }
    }

    /// Enter the authored semicircle chart at the supplied cut.
    pub(crate) fn from_algebraic_cusp(parameter: BezierAlgebraicCuspSemicircleParameter2) -> Self {
        Self {
            data: CurveParameterData2::AlgebraicCusp {
                parameter,
                complement: false,
            },
        }
    }

    /// Mark an extension cut in the complementary half-circle chart.
    /// The caller supplies the coordinate in that chart.
    pub(crate) fn from_algebraic_cusp_complement(
        parameter: BezierAlgebraicCuspSemicircleParameter2,
    ) -> Self {
        Self {
            data: CurveParameterData2::AlgebraicCusp {
                parameter,
                complement: true,
            },
        }
    }

    /// Share the guarded rational query and its selected point across parameter clones.
    pub(crate) fn from_polynomial_query(
        parameter: crate::selected_query_scalar::SelectedQueryScalar2,
    ) -> Self {
        Self::from_selected_scalar(SelectedScalar2::Polynomial(parameter))
    }

    /// Borrow a stored point query without evaluating or projecting it.
    pub(crate) fn as_polynomial_query(
        &self,
    ) -> Option<&crate::selected_query_scalar::SelectedQueryScalar2> {
        match &self.data {
            CurveParameterData2::Scalar(SelectedScalar2::Polynomial(parameter)) => Some(parameter),
            _ => None,
        }
    }

    /// Keep a root over its selected coefficient field with the original base selection.
    pub(crate) fn from_selected_fiber(parameter: BezierAlgebraicSelectedFiberParameter2) -> Self {
        Self::from_selected_scalar(SelectedScalar2::SelectedFiber(parameter))
    }

    /// Attach the caller’s affine identity to a selected fiber. Other
    /// parameter kinds pass through unchanged. Failure to own the
    /// affine source or detach a shared selection stops the conversion.
    pub(crate) fn with_selected_fiber_affine_form(
        self,
        form: crate::CurvePointAffineForm2,
    ) -> CurveResult<Self> {
        Ok(match self.data {
            CurveParameterData2::Scalar(SelectedScalar2::SelectedFiber(parameter)) => {
                Self::from_selected_fiber(parameter.with_affine_form_identity(form)?)
            }
            data => Self { data },
        })
    }

    /// Retain a parameter defined over a recursive field in its original chart.
    pub(crate) fn from_recursive_projective(
        parameter: BezierRecursiveProjectiveParameter2,
    ) -> Self {
        Self::from_selected_scalar(SelectedScalar2::RecursiveProjective(parameter))
    }

    /// Compose a recursive line contact’s stored similarity with the map
    /// to the supplied image line. Other identities and charts pass through.
    /// Failure to retain the new evidence stops the construction.
    pub(crate) fn transported_recursive_line_identity(
        self,
        line: LineSeg2,
        transform: &Similarity2,
    ) -> CurveResult<Self> {
        Ok(match self.data {
            CurveParameterData2::Scalar(SelectedScalar2::RecursiveProjective(parameter)) => {
                Self::from_recursive_projective(
                    parameter.transported_line_identity(line, transform)?,
                )
            }
            data => Self { data },
        })
    }

    /// For a recursive parameter, replace the contact identity with the
    /// certified chord location and tangent determinant sign. Preserve the
    /// selected value and leave other parameter kinds unchanged.
    /// Failure to retain the new evidence stops the construction.
    pub(crate) fn with_chord_rational_tangent_identity(
        self,
        chord: BezierAlgebraicChord2,
        source: RationalBezier2,
        tangent_cross_sign: RealSign,
        chord_location: BezierRecursiveChordContactLocation2,
    ) -> CurveResult<Self> {
        Ok(match self.data {
            CurveParameterData2::Scalar(SelectedScalar2::RecursiveProjective(parameter)) => {
                Self::from_recursive_projective(parameter.with_chord_rational_tangent_identity(
                    chord,
                    source,
                    tangent_cross_sign,
                    chord_location,
                )?)
            }
            data => Self { data },
        })
    }

    /// Keep the selected point together with the oriented chord used to order cuts.
    pub(crate) fn from_algebraic_chord(parameter: BezierAlgebraicChordParameter2) -> Self {
        Self {
            data: CurveParameterData2::AlgebraicChord(parameter),
        }
    }

    /// Borrow a directly stored real or isolated Bézier root. Returns
    /// `None` for retained scalar queries, selected fibers, recursive
    /// parameters and geometric chord or cusp cuts. No projection is attempted.
    pub const fn as_bezier_parameter(&self) -> Option<&BezierParameter2> {
        match &self.data {
            CurveParameterData2::Scalar(SelectedScalar2::Bezier(parameter)) => Some(parameter),
            _ => None,
        }
    }

    /// Returns a stored chart scalar without reconstructing selected evidence.
    /// For a cusp cut this is the coordinate on its selected semicircle.
    /// The other half of the support has its own local chart.
    /// Absence of this view does not limit the parameter's exact meaning.
    pub fn scalar(&self) -> Option<&Real> {
        match &self.data {
            CurveParameterData2::Scalar(scalar) => scalar.scalar(),
            CurveParameterData2::AlgebraicChord(_) => None,
            CurveParameterData2::AlgebraicCusp {
                parameter: BezierAlgebraicCuspSemicircleParameter2::Exact(parameter),
                ..
            } => Some(parameter),
            CurveParameterData2::AlgebraicCusp {
                parameter: BezierAlgebraicCuspSemicircleParameter2::Mapped(_),
                ..
            } => None,
        }
    }

    /// Borrows a certified closed enclosure in this parameter's scalar chart.
    ///
    /// Represented values return the value at both ends. Selected scalar
    /// authorities return their stored isolating bounds without refinement or
    /// conversion to independent roots. The enclosure never replaces the exact
    /// parameter and promises no particular width. `None` means a geometric
    /// parameter has no scalar view; its owning curve must first supply a chart.
    pub fn scalar_bounds(&self) -> Option<(&Real, &Real)> {
        match &self.data {
            CurveParameterData2::Scalar(scalar) => Some(scalar.isolating_bounds()),
            _ => self.scalar().map(|value| (value, value)),
        }
    }

    /// Returns true for a compact local cut on an algebraic cusp semicircle.
    pub const fn is_algebraic_cusp(&self) -> bool {
        matches!(self.data, CurveParameterData2::AlgebraicCusp { .. })
    }

    /// Returns true when this transient corner cut lies on the other half of
    /// an algebraic cusp circle's authored parameter chart.
    pub(crate) const fn is_algebraic_cusp_complement(&self) -> bool {
        matches!(
            self.data,
            CurveParameterData2::AlgebraicCusp {
                complement: true,
                ..
            }
        )
    }

    /// Returns true for a correlated exact point parameter on an algebraic chord.
    pub const fn is_algebraic_chord(&self) -> bool {
        matches!(self.data, CurveParameterData2::AlgebraicChord(_))
    }

    /// Recognize polynomial queries, selected fibers and recursive parameters
    /// whose retained definitions take precedence at equal range boundaries.
    pub(crate) const fn is_retained_scalar(&self) -> bool {
        matches!(
            self.data,
            CurveParameterData2::Scalar(
                SelectedScalar2::Polynomial(_)
                    | SelectedScalar2::SelectedFiber(_)
                    | SelectedScalar2::RecursiveProjective(_)
            )
        )
    }

    /// Borrow the fiber selection only when the original coefficient field is retained in this form.
    pub(crate) const fn as_selected_fiber(
        &self,
    ) -> Option<&BezierAlgebraicSelectedFiberParameter2> {
        match &self.data {
            CurveParameterData2::Scalar(SelectedScalar2::SelectedFiber(parameter)) => {
                Some(parameter)
            }
            _ => None,
        }
    }

    /// Borrow a recursive parameter without projecting it to a separate polynomial.
    pub(crate) const fn as_recursive_projective(
        &self,
    ) -> Option<&BezierRecursiveProjectiveParameter2> {
        match &self.data {
            CurveParameterData2::Scalar(SelectedScalar2::RecursiveProjective(parameter)) => {
                Some(parameter)
            }
            _ => None,
        }
    }

    /// Borrow either semicircle’s cut. Check the complement flag separately
    /// when matching the owning chart.
    pub(crate) fn as_algebraic_cusp(&self) -> Option<&BezierAlgebraicCuspSemicircleParameter2> {
        match &self.data {
            CurveParameterData2::AlgebraicCusp { parameter, .. } => Some(parameter),
            _ => None,
        }
    }

    /// Return the directed finite line and selected point defining a
    /// point-ordered cut. Replay must check incidence and domain membership
    /// again. The selected point carries no scalar coordinate on the line.
    ///
    /// Other cuts return `Ok(None)` in a live work scope. Exhaustion blocks
    /// both outcomes. Refusing the line owner blocks evaluation and leaves
    /// the parameter available for retry.
    pub fn point_ordered_line_definition(
        &self,
    ) -> crate::ExactCurveResult<Option<(Curve2, CurvePoint2)>> {
        let operation = crate::CurveOperation2::Evaluation;
        let Some(parameter) = self.as_algebraic_chord() else {
            return crate::ExactCurveError::decided(operation, decided_after_work(None));
        };
        let family = crate::CurveFamily2::Line;
        crate::curve::curve_operation_with_work(operation, Some(family), || {
            let curve = Curve2::try_from(parameter.chord().clone())
                .map_err(|cause| crate::ExactCurveError::invalid(operation, family, cause))?;
            Ok(Some((curve, parameter.point().clone())))
        })
    }

    /// Borrow a point-ordered cut only for an algebraic chord chart.
    pub(crate) fn as_algebraic_chord(&self) -> Option<&BezierAlgebraicChordParameter2> {
        match &self.data {
            CurveParameterData2::AlgebraicChord(parameter) => Some(parameter),
            _ => None,
        }
    }

    /// Compare through the scalar or geometric definitions under the given policy.
    /// An exact real can be read in either semicircle’s local chart.
    /// Mismatched extension flags or incompatible chart kinds give a
    /// topology error. Matching flags alone do not identify a support.
    /// An unresolved order passes through as uncertainty.
    pub(crate) fn cmp_by_refinement(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Ordering>> {
        match (&self.data, &other.data) {
            (
                CurveParameterData2::AlgebraicCusp { parameter, .. },
                CurveParameterData2::Scalar(SelectedScalar2::Bezier(BezierParameter2::Exact(
                    second,
                ))),
            ) => parameter.order_to_real(second, policy),
            (
                CurveParameterData2::Scalar(SelectedScalar2::Bezier(BezierParameter2::Exact(
                    first,
                ))),
                CurveParameterData2::AlgebraicCusp { parameter, .. },
            ) => Ok(parameter
                .order_to_real(first, policy)?
                .map(Ordering::reverse)),
            (CurveParameterData2::Scalar(first), CurveParameterData2::Scalar(second)) => {
                first.cmp_by_refinement(second, policy)
            }
            (
                CurveParameterData2::AlgebraicChord(first),
                CurveParameterData2::AlgebraicChord(second),
            ) => first.cmp_by_refinement(second, policy),
            (
                CurveParameterData2::AlgebraicCusp {
                    parameter: first,
                    complement: first_complement,
                },
                CurveParameterData2::AlgebraicCusp {
                    parameter: second,
                    complement: second_complement,
                },
            ) if first_complement == second_complement => first.cmp_by_refinement(second, policy),
            _ => Err(CurveError::Topology(
                "cannot compare parameters from distinct carrier domains".into(),
            )),
        }
    }

    /// Order compatible cuts using their selected roots or geometric charts.
    /// The result carries the order or a typed error. Under a provisional
    /// policy the enclosing [`crate::evaluate_under`] or [`crate::provisional`]
    /// call records whether the comparison consumed a terminal decision.
    ///
    /// A direct real uses the circle cut's local chart. An extension cut
    /// still marked for the opposite half cannot be compared to a cut on
    /// the original half. Each reconstructed arc exposes local coordinates
    /// on its own support. To compare positions across arcs, evaluate each
    /// parameter on its curve and use [`CurvePoint2::coincides_with`].
    pub fn compare(&self, other: &Self) -> crate::ExactCurveResult<Ordering> {
        self.compare_with_policy(other, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Classification,
                    cause,
                )
            })
            .and_then(|outcome| {
                crate::ExactCurveError::decided(
                    crate::CurveOperation2::Classification,
                    outcome.into_value(),
                )
            })
    }

    /// Map a cut to `scale * t + offset` in its retained chart.
    ///
    /// The identity preserves every representation. Direct Bézier roots,
    /// selected fibers and recursive fields require a certified nonzero
    /// scale. A stored rational query can also represent a constant while
    /// retaining its denominator guards. No independent scalar is required.
    ///
    /// A point-ordered chord admits negation by reversing the support at
    /// the same point. Both coefficients must certify that exact map even
    /// under [provisional evaluation](crate::provisional). An unresolved
    /// sign blocks the decision. Other nonidentity maps of geometric cuts
    /// need a [scalar chart](Curve2::scalar_chart) from the owning curve.
    /// Denied work blocks even identity transport.
    pub fn affine_image(&self, scale: &Real, offset: &Real) -> crate::ExactCurveResult<Self> {
        let operation = crate::CurveOperation2::Evaluation;
        crate::curve::curve_operation_with_work(operation, None, || {
            if scale == &Real::one() && offset.zero_status() == hyperreal::ZeroKnowledge::Zero {
                return Ok(self.clone());
            }
            let result = crate::policy::resolve_certified_operation(
                &crate::policy::principal_context(),
                |policy| self.affine_image_unbounded(scale, offset, policy),
            );
            crate::ExactCurveError::principal_query(operation, result)
        })
    }

    /// [`Self::compare`] under an explicit predicate policy.
    pub(crate) fn compare_with_policy(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<crate::CurveOutcome<Classification<Ordering>>> {
        crate::policy::resolve_certified_operation(policy, |attempt| {
            self.cmp_by_refinement(other, attempt)
        })
    }

    /// Test equality by comparing the selected values in compatible charts.
    /// Propagate comparison errors and unresolved order.
    pub(crate) fn same_value(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        Ok(self
            .cmp_by_refinement(other, policy)?
            .map(|ordering| ordering == Ordering::Equal))
    }

    /// Reverse a scalar parameter in its own representation. Algebraic chord
    /// and cusp coordinates use geometric charts with separate reversal rules.
    /// Those charts give `Ok(None)`. A failed selected-fiber pullback is an
    /// error and cannot authorize trying a different representation.
    pub(crate) fn unit_complement(&self) -> CurveResult<Option<Self>> {
        Ok(match &self.data {
            CurveParameterData2::Scalar(scalar) => {
                Some(Self::from_selected_scalar(scalar.unit_complement()?))
            }
            CurveParameterData2::AlgebraicChord(_) | CurveParameterData2::AlgebraicCusp { .. } => {
                None
            }
        })
    }

    /// Returns the exact finite isolating bounds used to construct a scalar
    /// envelope around this parameter. These are outward certificates, not
    /// representative values.
    pub(crate) fn finite_envelope_bounds(&self) -> Option<(&Real, &Real)> {
        match &self.data {
            CurveParameterData2::Scalar(scalar) => Some(scalar.isolating_bounds()),
            CurveParameterData2::AlgebraicChord(_) | CurveParameterData2::AlgebraicCusp { .. } => {
                None
            }
        }
    }

    /// Refines a finite scalar while preserving its native authority.
    pub(crate) fn refined_for_finite_envelope(
        &self,
        refinement_steps: usize,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        match &self.data {
            CurveParameterData2::Scalar(scalar) => Ok(scalar
                .refined(refinement_steps, policy)?
                .map(Self::from_selected_scalar)),
            CurveParameterData2::AlgebraicChord(_) | CurveParameterData2::AlgebraicCusp { .. } => {
                Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
            }
        }
    }

    /// Applies a finite affine chart without projecting a selected-fiber
    /// scalar into a degree-multiplied global polynomial.
    pub(crate) fn affine_image_unbounded(
        &self,
        scale: &Real,
        offset: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        match &self.data {
            CurveParameterData2::Scalar(scalar) => Ok(scalar
                .affine_image_unbounded(scale, offset, policy)?
                .map(Self::from_selected_scalar)),
            CurveParameterData2::AlgebraicChord(parameter) => {
                // The reversed chart retains the original point. Terminal
                // equality cannot justify dropping a displacement from it.
                for residual in [&(scale + Real::one()), offset] {
                    match is_zero(residual, &CurveContext::STRICT) {
                        Some(true) => {}
                        Some(false) => {
                            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
                        }
                        None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
                    }
                }
                let reversed = parameter.chord().reversed()?;
                Ok(Classification::Decided(Self::from_algebraic_chord(
                    reversed
                        .parameter_at_certified_support_point(parameter.point().clone(), policy)?,
                )))
            }
            CurveParameterData2::AlgebraicCusp { .. } => {
                Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
            }
        }
    }

    /// Applies one finite projective chart while preserving a retained local
    /// scalar authority, including ordinary algebraic singleton parameters.
    pub(crate) fn projective_image_unbounded(
        &self,
        numerator: &[Real; 2],
        denominator: &[Real; 2],
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        match &self.data {
            CurveParameterData2::Scalar(scalar) => Ok(scalar
                .projective_image_unbounded(numerator, denominator, policy)?
                .map(Self::from_selected_scalar)),
            CurveParameterData2::AlgebraicChord(_) | CurveParameterData2::AlgebraicCusp { .. } => {
                Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
            }
        }
    }

    /// Promotes a retained finite scalar only for a consumer that requires an
    /// ordinary Bezier parameter. Local comparison, clipping, and affine or
    /// projective correspondence keep their compact authority.
    pub(crate) fn promoted_bezier_parameter_complete(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierParameter2>> {
        match &self.data {
            CurveParameterData2::Scalar(scalar) => {
                scalar.promoted_bezier_parameter_complete(policy)
            }
            CurveParameterData2::AlgebraicChord(_) | CurveParameterData2::AlgebraicCusp { .. } => {
                Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
            }
        }
    }

    /// Constructs an exact scalar between parameters already known to be
    /// strictly ordered. An interior witness need not be rational.
    pub(crate) fn strict_scalar_between_ordered(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Real>> {
        // Construction-owned finite isolators are already an exact separation
        // certificate. Consume them before asking either retained authority to
        // refine or project itself into a global Bezier polynomial: a Boolean
        // boundary commonly pairs an authored endpoint with a local recursive
        // contact, and the stored open gap is all an interior sample requires.
        if let (Some((_, first_upper)), Some((second_lower, _))) = (
            self.finite_envelope_bounds(),
            other.finite_envelope_bounds(),
        ) && compare_reals(first_upper, second_lower, &CurveContext::STRICT)
            == Some(Ordering::Less)
        {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "curve-region-parameter-interior",
                "stored-envelope-separated",
            );
            return Ok(Classification::Decided(scalar_in_open_interval(
                first_upper,
                second_lower,
            )));
        }
        match (&self.data, &other.data) {
            (CurveParameterData2::Scalar(first), CurveParameterData2::Scalar(second)) => {
                first.strict_scalar_between_ordered(second, policy)
            }
            // As in cmp_by_refinement, a direct real denotes a coordinate
            // in the other cut's half-circle chart. Only embed that real.
            // The selected cut keeps its bracket and all source evidence.
            (
                CurveParameterData2::AlgebraicCusp { parameter, .. },
                CurveParameterData2::Scalar(SelectedScalar2::Bezier(BezierParameter2::Exact(end))),
            ) => parameter.strict_scalar_between(
                &BezierAlgebraicCuspSemicircleParameter2::Exact(end.clone()),
                policy,
            ),
            (
                CurveParameterData2::Scalar(SelectedScalar2::Bezier(BezierParameter2::Exact(
                    start,
                ))),
                CurveParameterData2::AlgebraicCusp { parameter, .. },
            ) => BezierAlgebraicCuspSemicircleParameter2::Exact(start.clone())
                .strict_scalar_between(parameter, policy),
            (
                CurveParameterData2::AlgebraicCusp {
                    parameter: first,
                    complement: first_complement,
                },
                CurveParameterData2::AlgebraicCusp {
                    parameter: second,
                    complement: second_complement,
                },
            ) if first_complement == second_complement => {
                first.strict_scalar_between(second, policy)
            }
            (CurveParameterData2::AlgebraicChord(_), _)
            | (_, CurveParameterData2::AlgebraicChord(_)) => Err(CurveError::Topology(
                "an algebraic chord cut has no represented scalar midpoint".into(),
            )),
            (
                CurveParameterData2::Scalar(SelectedScalar2::Bezier(_))
                | CurveParameterData2::AlgebraicCusp { .. },
                CurveParameterData2::Scalar(SelectedScalar2::Bezier(_))
                | CurveParameterData2::AlgebraicCusp { .. },
            ) => Err(CurveError::Topology(
                "cannot separate parameters from distinct carrier domains".into(),
            )),
            _ => Err(CurveError::Topology(
                "retained-scalar separation requires a shared local authority".into(),
            )),
        }
    }
}

/// Two distinct cuts in one curve chart, in traversal order.
///
/// A direct real paired with a selected semicircle cut uses that cut's
/// local chart. The same number on another semicircle can name a different
/// point. Keep the supporting curve when evaluating or splitting the range.
#[derive(Clone, Debug, PartialEq)]
pub struct CurveParameterRange2 {
    /// Parameter where traversal of this range begins.
    start: CurveParameter2,
    /// Parameter reached at the end of traversal, which may be the smaller value.
    end: CurveParameter2,
}

/// An exact finite interval and an optional open, barrier-limited ray.
/// The finite interval owns its included roots in their overlap. A geometric
/// caller includes any certified endpoint-to-anchor bridge in that interval.
#[derive(Clone, Copy, Debug)]
pub(crate) struct CurveParameterDomain2<'a> {
    /// Source interval with both original endpoint authorities in traversal order.
    pub(crate) finite: &'a CurveParameterRange2,
    /// Inclusion of the numerically lower and upper finite endpoints,
    /// independent of the range's traversal direction.
    pub(crate) inclusion: [bool; 2],
    /// Optional incident ray used by queries that continue beyond the finite interval.
    pub(crate) extension: Option<crate::bezier_parameter::BezierParameterRay2<'a>>,
}

impl<'a> CurveParameterDomain2<'a> {
    /// Give the finite interval ownership of both endpoints and attach the supplied ray.
    pub(crate) const fn new(
        finite: &'a CurveParameterRange2,
        extension: Option<crate::bezier_parameter::BezierParameterRay2<'a>>,
    ) -> Self {
        Self {
            finite,
            inclusion: [true; 2],
            extension,
        }
    }

    /// Set ownership of the lower and upper finite endpoints in increasing parameter order.
    pub(crate) const fn with_finite_inclusion(mut self, inclusion: [bool; 2]) -> Self {
        self.inclusion = inclusion;
        self
    }

    /// Returns increasing exact boundaries and their outward scalar bounds.
    /// Bounds schedule algebra; the original parameters decide membership.
    pub(crate) fn finite_envelope(
        self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<([&'a CurveParameter2; 2], [&'a Real; 2])>> {
        policy.strict_predicate_pass(|| {
            let endpoints = decided!(self.finite.ordered_endpoints(policy)?, Ok);
            let (Some((lower, _)), Some((_, upper))) = (
                endpoints[0].finite_envelope_bounds(),
                endpoints[1].finite_envelope_bounds(),
            ) else {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            };
            Ok(Classification::Decided((endpoints, [lower, upper])))
        })
    }

    /// Compare against the ordered finite endpoints under strict predicates, honoring both inclusion flags.
    pub(crate) fn contains_finite_parameter(
        self,
        parameter: &CurveParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        policy.strict_predicate_pass(|| {
            let [lower, upper] = decided!(self.finite.ordered_endpoints(policy)?, Ok);
            parameter_is_in_ordered_range(parameter, lower, upper, self.inclusion, policy)
        })
    }

    /// Proves that both ends, and hence the whole finite interval, are covered.
    /// An excluded end settles containment under strict predicates even
    /// if the opposite end is unresolved. Identical intervals still require
    /// live work and inclusion of both bounds. Retain all cut authorities.
    pub(crate) fn contains_finite_range(
        self,
        range: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        if self.finite == range {
            return Ok(decided_after_work(self.inclusion == [true; 2]));
        }
        crate::classify::all_required_results(
            [range.start(), range.end()],
            &policy.strict_counterpart(),
            // Each membership check disables the terminal itself. Keep
            // the caller's authority to replay already admitted fibers.
            |endpoint, _| self.contains_finite_parameter(endpoint, policy),
        )
    }

    /// Recognize the increasing, closed finite chart with represented endpoints zero and one.
    /// The optional incident ray has no bearing on finite root isolation.
    pub(crate) fn is_closed_unit(&self) -> bool {
        self.finite
            .as_bezier_parameters()
            .is_some_and(|(start, end)| {
                start.scalar() == Some(&Real::zero()) && end.scalar() == Some(&Real::one())
            })
            && self.inclusion == [true; 2]
    }

    /// Isolate roots on the finite interval in the polynomial’s original chart. For a general
    /// range, isolate on an outer envelope and compare each root to the retained endpoints under
    /// strict predicates. A refused result buffer or undecided comparison
    /// prevents publishing a partial root list.
    pub(crate) fn finite_roots(
        self,
        polynomial: &crate::BezierParameterPolynomial,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<BezierParameter2>>> {
        if self.is_closed_unit() {
            return polynomial.isolate_unit_interval_roots_with_policy(policy);
        }
        policy.strict_predicate_pass(|| {
            let ([lower, upper], [outer_lower, outer_upper]) =
                decided!(self.finite_envelope(policy)?, Ok);
            let roots = decided!(
                polynomial.isolate_interval_roots(outer_lower, outer_upper, policy)?,
                Ok
            );
            let mut retained = decided!(crate::storage::workspace(roots.len()), Ok);
            for root in roots {
                match parameter_is_in_ordered_range(
                    &root.clone().into(),
                    lower,
                    upper,
                    self.inclusion,
                    policy,
                )? {
                    Classification::Decided(true) => retained.push(root),
                    Classification::Decided(false) => {}
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            Ok(crate::policy::decided_after_work(retained))
        })
    }
}

/// Test both bounds in increasing order. Either strict exclusion suffices,
/// including equality at an open endpoint. The caller has established the
/// order and disabled terminal comparisons. Keep its fiber replay authority.
fn parameter_is_in_ordered_range(
    parameter: &CurveParameter2,
    lower: &CurveParameter2,
    upper: &CurveParameter2,
    inclusion: [bool; 2],
    policy: &CurveContext,
) -> CurveResult<Classification<bool>> {
    crate::classify::all_required_results(
        [
            (lower, Ordering::Greater, inclusion[0]),
            (upper, Ordering::Less, inclusion[1]),
        ],
        &policy.strict_counterpart(),
        |(bound, inside, included), _| {
            Ok(parameter
                .cmp_by_refinement(bound, policy)?
                .map(|order| order == inside || (order.is_eq() && included)))
        },
    )
}

impl CurveParameterRange2 {
    /// Keep both endpoints when the active policy orders them strictly
    /// in either direction. Equal cuts, incompatible charts and undecided
    /// comparisons return errors. Under [`crate::provisional`], retain the
    /// enclosing receipt for the comparison. The caller must check
    /// membership on the intended curve.
    pub fn try_new(start: CurveParameter2, end: CurveParameter2) -> crate::ExactCurveResult<Self> {
        Self::try_new_with_policy(start, end, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Construction,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided(crate::CurveOperation2::Construction, value)
            })
    }

    /// [`Self::try_new`] under an explicit predicate policy.
    pub(crate) fn try_new_with_policy(
        start: CurveParameter2,
        end: CurveParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        Ok(match start.cmp_by_refinement(&end, policy)? {
            Classification::Decided(Ordering::Less | Ordering::Greater) => {
                Classification::Decided(Self { start, end })
            }
            Classification::Decided(Ordering::Equal) => {
                return Err(CurveError::InvalidBezierRange);
            }
            Classification::Uncertain(reason) => Classification::Uncertain(reason),
        })
    }

    /// Returns the ascending unit range `[0, 1]`.
    pub fn unit() -> Self {
        Self::new_validated(Real::zero().into(), Real::one().into())
    }

    /// Store endpoints whose order and distinctness the caller has established.
    /// Preserve traversal order, including descending ranges.
    pub(crate) fn new_validated(start: CurveParameter2, end: CurveParameter2) -> Self {
        Self { start, end }
    }

    /// Borrows the increasing endpoints without replacing their exact authority.
    pub(crate) fn ordered_endpoints(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<[&CurveParameter2; 2]>> {
        Ok(match self.start.cmp_by_refinement(&self.end, policy)? {
            Classification::Decided(Ordering::Less) => {
                Classification::Decided([&self.start, &self.end])
            }
            Classification::Decided(Ordering::Greater) => {
                Classification::Decided([&self.end, &self.start])
            }
            Classification::Decided(Ordering::Equal) => {
                return Err(CurveError::DegenerateOverlapRange);
            }
            Classification::Uncertain(reason) => Classification::Uncertain(reason),
        })
    }

    /// Choose a represented scalar strictly between the retained endpoints
    /// in either orientation under strict predicates. Disjoint certified
    /// enclosures suffice. Otherwise use the endpoints' shared parameter
    /// authority or return its typed blocker. A direct real and a semicircle
    /// cut can share a chart even when the latter has no stored scalar.
    /// A point-ordered chord has no scalar interior coordinate.
    pub fn interior_scalar(&self) -> crate::ExactCurveResult<Real> {
        let result = self
            .strict_interior_scalar(&CurveContext::STRICT)
            .map_err(|cause| {
                crate::ExactCurveError::invalid_unattributed(
                    crate::CurveOperation2::Evaluation,
                    cause,
                )
            })?;
        crate::ExactCurveError::decided(
            crate::CurveOperation2::Evaluation,
            crate::policy::classification_after_work(result),
        )
    }

    /// Constructs one represented scalar strictly inside this oriented range.
    pub(crate) fn strict_interior_scalar(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Real>> {
        match self.start.cmp_by_refinement(&self.end, policy)? {
            Classification::Decided(Ordering::Less) => {
                self.start.strict_scalar_between_ordered(&self.end, policy)
            }
            Classification::Decided(Ordering::Greater) => {
                self.end.strict_scalar_between_ordered(&self.start, policy)
            }
            Classification::Decided(Ordering::Equal) => Err(CurveError::InvalidBezierRange),
            Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
        }
    }

    /// Returns the oriented range start.
    pub const fn start(&self) -> &CurveParameter2 {
        &self.start
    }

    /// Returns the oriented range end.
    pub const fn end(&self) -> &CurveParameter2 {
        &self.end
    }

    /// Returns both ordinary Bezier parameters when this range uses that domain.
    pub fn as_bezier_parameters(&self) -> Option<(&BezierParameter2, &BezierParameter2)> {
        Some((
            self.start.as_bezier_parameter()?,
            self.end.as_bezier_parameter()?,
        ))
    }

    /// Returns both directly represented endpoints.
    pub fn scalar_endpoints(&self) -> Option<(&Real, &Real)> {
        Some((self.start.scalar()?, self.end.scalar()?))
    }

    /// Lift both source cuts in their existing order without refining either root.
    pub(crate) fn from_bezier_range(range: BezierParameterRange2) -> Self {
        Self::new_validated(
            CurveParameter2::from(range.start().clone()),
            CurveParameter2::from(range.end().clone()),
        )
    }
}

/// Positive overlap after forward mapping and clipping. Keep the initial
/// cuts and their images so inverse clipping can reuse unchanged selections.
struct ForwardCorrespondingParameterClip2 {
    /// Lower first-chart cut after intersecting the first fragment and overlap.
    first_start: CurveParameter2,
    /// Upper first-chart cut before clipping against the second fragment.
    first_end: CurveParameter2,
    /// Forward image of the lower cut, possibly the larger image.
    mapped_start: CurveParameter2,
    /// Forward image of the upper cut before second-chart clipping.
    mapped_end: CurveParameter2,
    /// Clipped second-chart endpoint corresponding to the beginning of the first interval.
    second_start: CurveParameter2,
    /// Clipped second-chart endpoint reached last in increasing first-chart order.
    second_end: CurveParameter2,
}

/// Intersect the first span, map its endpoints, and clip against both
/// second-chart ranges. Preserve the map’s orientation. Empty or point
/// intersections yield no span. A missing certified image is a topology
/// error and an undecided comparison leaves clipping unresolved.
fn forward_corresponding_parameter_ranges(
    first_overlap: &CurveParameterRange2,
    second_overlap: &CurveParameterRange2,
    first_fragment: &CurveParameterRange2,
    second_fragment: &CurveParameterRange2,
    policy: &CurveContext,
    mut map_first_to_second: impl FnMut(
        &CurveParameter2,
    ) -> CurveResult<Classification<Option<CurveParameter2>>>,
) -> CurveResult<Classification<Option<ForwardCorrespondingParameterClip2>>> {
    let [first_start, first_end] =
        match intersect_parameter_ranges(first_fragment, first_overlap, policy)? {
            Classification::Decided(Some(bounds)) => bounds,
            Classification::Decided(None) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
    let mapped_start = match map_first_to_second(&first_start)? {
        Classification::Decided(Some(parameter)) => parameter,
        Classification::Decided(None) => {
            return Err(CurveError::Topology(
                "a certified overlap omitted its forward parameter correspondence".into(),
            ));
        }
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    let mapped_end = match map_first_to_second(&first_end)? {
        Classification::Decided(Some(parameter)) => parameter,
        Classification::Decided(None) => {
            return Err(CurveError::Topology(
                "a certified overlap omitted its forward parameter correspondence".into(),
            ));
        }
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    let mapped_order = match mapped_start.cmp_by_refinement(&mapped_end, policy)? {
        Classification::Decided(Ordering::Equal) => return Ok(Classification::Decided(None)),
        Classification::Decided(order) => order,
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    let mapped_range =
        CurveParameterRange2::new_validated(mapped_start.clone(), mapped_end.clone());
    let [second_low, second_high] =
        match intersect_parameter_ranges(&mapped_range, second_overlap, policy)? {
            Classification::Decided(Some(bounds)) => bounds,
            Classification::Decided(None) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
    let second_candidate = CurveParameterRange2::new_validated(second_low, second_high);
    let [second_low, second_high] =
        match intersect_parameter_ranges(second_fragment, &second_candidate, policy)? {
            Classification::Decided(Some(bounds)) => bounds,
            Classification::Decided(None) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
    let (second_start, second_end) = if mapped_order == Ordering::Less {
        (second_low, second_high)
    } else {
        (second_high, second_low)
    };
    Ok(Classification::Decided(Some(
        ForwardCorrespondingParameterClip2 {
            first_start,
            first_end,
            mapped_start,
            mapped_end,
            second_start,
            second_end,
        },
    )))
}

/// Decides whether one exact correspondence retains a positive span without
/// constructing inverse cuts that no caller will publish.
pub(crate) fn corresponding_parameter_ranges_are_positive(
    first_overlap: &CurveParameterRange2,
    second_overlap: &CurveParameterRange2,
    first_fragment: &CurveParameterRange2,
    second_fragment: &CurveParameterRange2,
    policy: &CurveContext,
    map_first_to_second: impl FnMut(
        &CurveParameter2,
    ) -> CurveResult<Classification<Option<CurveParameter2>>>,
) -> CurveResult<Classification<bool>> {
    Ok(forward_corresponding_parameter_ranges(
        first_overlap,
        second_overlap,
        first_fragment,
        second_fragment,
        policy,
        map_first_to_second,
    )?
    .map(|clipped| clipped.is_some()))
}

/// Clips one exact parameter correspondence to two retained carrier ranges.
///
/// The supplied maps own only the mathematical parameter relation. Range
/// intersection, orientation, inverse clipping, and preservation of unchanged
/// selected-fiber boundaries live here so Boolean and corner editing cannot
/// disagree about the same retained overlap.
pub(crate) fn clip_corresponding_parameter_ranges(
    first_overlap: &CurveParameterRange2,
    second_overlap: &CurveParameterRange2,
    first_fragment: &CurveParameterRange2,
    second_fragment: &CurveParameterRange2,
    policy: &CurveContext,
    map_first_to_second: impl FnMut(
        &CurveParameter2,
    ) -> CurveResult<Classification<Option<CurveParameter2>>>,
    mut map_second_to_first: impl FnMut(
        &CurveParameter2,
    ) -> CurveResult<Classification<Option<CurveParameter2>>>,
) -> CurveResult<Classification<Option<(CurveParameterRange2, CurveParameterRange2)>>> {
    let ForwardCorrespondingParameterClip2 {
        first_start,
        first_end,
        mapped_start,
        mapped_end,
        second_start,
        second_end,
    } = match forward_corresponding_parameter_ranges(
        first_overlap,
        second_overlap,
        first_fragment,
        second_fragment,
        policy,
        map_first_to_second,
    )? {
        Classification::Decided(Some(clipped)) => clipped,
        Classification::Decided(None) => return Ok(Classification::Decided(None)),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    let mut lift = |second: &CurveParameter2,
                    mapped: &CurveParameter2,
                    original: &CurveParameter2|
     -> CurveResult<Classification<Option<CurveParameter2>>> {
        Ok(match second.cmp_by_refinement(mapped, policy)? {
            Classification::Decided(Ordering::Equal) => {
                Classification::Decided(Some(original.clone()))
            }
            Classification::Decided(_) => map_second_to_first(second)?,
            Classification::Uncertain(reason) => Classification::Uncertain(reason),
        })
    };
    let first_start = match lift(&second_start, &mapped_start, &first_start)? {
        Classification::Decided(Some(parameter)) => parameter,
        Classification::Decided(None) => {
            return Err(CurveError::Topology(
                "a certified overlap omitted its inverse parameter correspondence".into(),
            ));
        }
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    let first_end = match lift(&second_end, &mapped_end, &first_end)? {
        Classification::Decided(Some(parameter)) => parameter,
        Classification::Decided(None) => {
            return Err(CurveError::Topology(
                "a certified overlap omitted its inverse parameter correspondence".into(),
            ));
        }
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    match first_start.cmp_by_refinement(&first_end, policy)? {
        Classification::Decided(Ordering::Less) => {}
        Classification::Decided(Ordering::Equal | Ordering::Greater) => {
            return Ok(Classification::Decided(None));
        }
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    }
    Ok(Classification::Decided(Some((
        CurveParameterRange2::new_validated(first_start, first_end),
        CurveParameterRange2::new_validated(second_start, second_end),
    ))))
}

/// Return the increasing endpoints of the positive intersection, or
/// no interval for disjoint ranges or a single contact. On equal bounds
/// prefer a retained scalar, then the first operand. Propagate invalid
/// ranges, incompatible charts and unresolved comparisons.
pub(crate) fn intersect_parameter_ranges(
    first: &CurveParameterRange2,
    second: &CurveParameterRange2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<[CurveParameter2; 2]>>> {
    let [first_low, first_high] = decided!(first.ordered_endpoints(policy)?, Ok);
    let [second_low, second_high] = decided!(second.ordered_endpoints(policy)?, Ok);
    let low = match first_low.cmp_by_refinement(second_low, policy)? {
        Classification::Decided(Ordering::Less) => second_low,
        Classification::Decided(Ordering::Equal) => {
            if !first_low.is_retained_scalar() && second_low.is_retained_scalar() {
                second_low
            } else {
                first_low
            }
        }
        Classification::Decided(Ordering::Greater) => first_low,
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    let high = match first_high.cmp_by_refinement(second_high, policy)? {
        Classification::Decided(Ordering::Greater) => second_high,
        Classification::Decided(Ordering::Equal) => {
            if !first_high.is_retained_scalar() && second_high.is_retained_scalar() {
                second_high
            } else {
                first_high
            }
        }
        Classification::Decided(Ordering::Less) => first_high,
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    Ok(match low.cmp_by_refinement(high, policy)? {
        Classification::Decided(Ordering::Less) => {
            Classification::Decided(Some([low.clone(), high.clone()]))
        }
        Classification::Decided(Ordering::Equal | Ordering::Greater) => {
            Classification::Decided(None)
        }
        Classification::Uncertain(reason) => Classification::Uncertain(reason),
    })
}

/// A native Bezier subcurve produced by exact split materialization.
#[allow(clippy::large_enum_variant)]
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum BezierSubcurve2 {
    /// Polynomial quadratic Bezier subcurve.
    Quadratic(
        /// Three affine controls with any retained line evidence.
        QuadraticBezier2,
    ),
    /// Polynomial cubic Bezier subcurve.
    Cubic(
        /// Four affine controls in increasing local parameter order.
        CubicBezier2,
    ),
    /// Rational quadratic Bezier/conic subcurve.
    RationalQuadratic(
        /// Weighted controls and any retained conic or circle relations.
        RationalQuadraticBezier2,
    ),
    /// General exact rational Bezier subcurve.
    Rational(
        /// Homogeneous controls of the restricted rational map.
        RationalBezier2,
    ),
}

/// One exact analytic Bezier-parallel image restricted to a source-parameter range.
///
/// The carrier remains procedural: no fitted Bezier or sampled endpoint is
/// introduced. `range` is stored in ascending source-parameter order and
/// `reversed` records boundary traversal independently. This is important for
/// algebraic endpoints, which remain isolating-root evidence rather than
/// rounded coordinates.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct BezierParallelFragment2 {
    /// Original source and signed normal distance used for evaluation.
    parallel: BezierParallel2,
    /// Increasing interval on the source, retaining any isolated endpoint roots.
    range: BezierParameterRange2,
    /// Traverse from the upper to the lower parameter when set.
    reversed: bool,
}

/// Native carrier retained by a selected-fiber fragment.
///
/// Selected roots are a property of the parameter boundary, not of the curve
/// family. Keeping the source in one compact enum lets rational and genuinely
/// analytic parallels share one split/traversal owner without rationalizing or
/// fitting the latter.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum BezierSelectedFiberSource2 {
    /// Evaluate in the rational source chart without a normal displacement.
    Rational(
        /// Rational map before restriction to the selected interval.
        RationalBezier2,
    ),
    /// Evaluate a signed normal displacement in the original source chart.
    AnalyticParallel(
        /// Procedural parallel before restriction to the selected interval.
        BezierParallel2,
    ),
}

/// One exact curve fragment bounded by scalar roots retained in a selected
/// algebraic fiber.
///
/// The native curve stays in its authored parameterization. Its compact local
/// range and endpoint evidence avoid both a global norm polynomial and an
/// approximate split construction.
#[derive(Clone, Debug, PartialEq)]
pub struct BezierSelectedFiberFragment2 {
    /// Carrier on which the range and both endpoint selections were established.
    source: BezierSelectedFiberSource2,
    /// Ordered source cuts, unchanged by traversal reversal.
    range: CurveParameterRange2,
    /// Exchange the endpoint roles without modifying the source chart.
    reversed: bool,
    /// Selected point at the stored range start, even in reverse traversal.
    start_point: CurvePoint2,
    /// Selected point at the stored range end, even in reverse traversal.
    end_point: CurvePoint2,
}

/// One fragment between adjacent split boundaries.
#[allow(clippy::large_enum_variant)]
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum BezierSplitFragment2 {
    /// Both boundaries were represented exactly and the native subcurve exists.
    Materialized {
        /// Start split boundary in the original parameter space.
        start: BezierParameter2,
        /// End split boundary in the original parameter space.
        end: BezierParameter2,
        /// Native subcurve over this range.
        curve: BezierSubcurve2,
    },
    /// A source Bezier and an exact range in its unchanged parameter chart.
    /// Algebraic boundaries retain lazy point/tangent evidence without
    /// requiring a native subcurve or scalar reconstruction.
    RetainedBezier {
        /// Whether traversal runs from the source end boundary to its start boundary.
        reversed: bool,
        /// Start split boundary in the original parameter space.
        start: BezierParameter2,
        /// End split boundary in the original parameter space.
        end: BezierParameter2,
        /// Source curve that generated this fragment.
        ///
        /// This is not a native subcurve over the restricted parameter range.
        /// It is retained construction evidence for conservative exact
        /// measurements, such as source-curve envelopes, that can safely
        /// overbound the subrange without evaluating an algebraic
        /// split point as a floating coordinate.
        source_curve: BezierSubcurve2,
        /// Exact point/tangent image when the start boundary is algebraic.
        start_image: Option<BezierAlgebraicEndpointImage2>,
        /// Exact point/tangent image when the end boundary is algebraic.
        end_image: Option<BezierAlgebraicEndpointImage2>,
    },
    /// Exact analytic parallel retained over represented or algebraic source parameters.
    AnalyticParallel(
        /// Signed parallel, ordered range and independent traversal flag.
        BezierParallelFragment2,
    ),
    /// Exact straight chord with represented or retained algebraic endpoints.
    ///
    /// Local cuts retain exact points ordered by one certified monotone chord
    /// coordinate. Endpoint fields stay independent, so a chamfer between
    /// unrelated selected roots needs no artificial primitive element.
    AlgebraicChord(
        /// Directed chord retaining both selected endpoints.
        BezierAlgebraicChord2,
    ),
    /// Exact semicircular join centered at a selected algebraic cusp.
    ///
    /// Its local monotone parameter is retained by the carrier rather than
    /// coerced into [`BezierParameter2`]. Interior cuts may depend on two
    /// independent selected roots and therefore deliberately remain compact
    /// predicate evidence instead of an artificial primitive-element scalar.
    AlgebraicCuspSemicircle(
        /// Selected arc with its own monotone cut coordinates.
        BezierAlgebraicCuspSemicircleFragment2,
    ),
    /// Exact rational or analytic carrier restricted by selected-fiber scalar roots.
    SelectedFiber(
        /// Source span, selected range, traversal and endpoint images.
        BezierSelectedFiberFragment2,
    ),
    /// A selected polynomial graph with its original source and closed domain.
    Polynomial(
        /// Immutable graph shared with supports on this domain and traversal.
        triomphe::Arc<crate::PolynomialCurveBranch2>,
    ),
}

/// Ordered split result for one Bezier segment.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct BezierSplitMaterialization2 {
    /// Nonempty sequence in source order with each piece’s original cuts.
    fragments: Vec<BezierSplitFragment2>,
}

impl BezierSplitMaterialization2 {
    /// Package the splitter’s ordered output. A debug assertion checks
    /// nonemptiness. Ordering and coverage come from the generating pass.
    fn from_generated_fragments(fragments: Vec<BezierSplitFragment2>) -> Self {
        debug_assert!(!fragments.is_empty());
        Self { fragments }
    }

    /// Returns fragments in increasing source-parameter order.
    pub fn fragments(&self) -> &[BezierSplitFragment2] {
        &self.fragments
    }
}

impl BezierSplitFragment2 {
    /// Move a selected graph into its fragment without changing its chart
    /// or endpoints. Withhold the fragment on owner refusal or interrupted work.
    pub(crate) fn polynomial(branch: crate::PolynomialCurveBranch2) -> Classification<Self> {
        crate::storage::proof_owner(branch)
            .map(Self::Polynomial)
            .into()
    }

    /// Whether traversal opposes this retained support's parameter order.
    /// Materialized curves and chords embody reversal in their support itself.
    pub(crate) fn source_is_reversed(&self) -> bool {
        match self {
            Self::Materialized { .. } | Self::AlgebraicChord(_) => false,
            Self::RetainedBezier { reversed, .. } => *reversed,
            Self::AnalyticParallel(fragment) => fragment.is_reversed(),
            Self::AlgebraicCuspSemicircle(fragment) => fragment.is_reversed(),
            Self::SelectedFiber(fragment) => fragment.is_reversed(),
            Self::Polynomial(branch) => branch.is_reversed(),
        }
    }

    /// Recover the stored cuts in their carrier chart without applying a
    /// separate reversal flag. Materialized pieces retain their original
    /// split boundaries even though evaluation uses local coordinates.
    pub(crate) fn curve_region_parameter_range(&self) -> CurveParameterRange2 {
        match self {
            Self::Materialized { start, end, .. } | Self::RetainedBezier { start, end, .. } => {
                CurveParameterRange2::new_validated(
                    CurveParameter2::from(start.clone()),
                    CurveParameter2::from(end.clone()),
                )
            }
            Self::AnalyticParallel(fragment) => CurveParameterRange2::new_validated(
                CurveParameter2::from(fragment.range.start().clone()),
                CurveParameter2::from(fragment.range.end().clone()),
            ),
            Self::AlgebraicChord(chord) => CurveParameterRange2::new_validated(
                CurveParameter2::from_algebraic_chord(chord.start_parameter()),
                CurveParameter2::from_algebraic_chord(chord.end_parameter()),
            ),
            Self::AlgebraicCuspSemicircle(fragment) => CurveParameterRange2::new_validated(
                CurveParameter2::from_algebraic_cusp(fragment.start_parameter().clone()),
                CurveParameter2::from_algebraic_cusp(fragment.end_parameter().clone()),
            ),
            Self::SelectedFiber(fragment) => fragment.range.clone(),
            Self::Polynomial(branch) => branch.parameter_range().clone(),
        }
    }
}

impl BezierSelectedFiberFragment2 {
    /// Pair a source and its ordered cuts with the supplied endpoint images
    /// in forward orientation. The producer establishes incidence and order.
    pub(crate) fn new(
        source: BezierSelectedFiberSource2,
        range: CurveParameterRange2,
        start_point: CurvePoint2,
        end_point: CurvePoint2,
    ) -> Self {
        Self {
            source,
            range,
            reversed: false,
            start_point,
            end_point,
        }
    }

    /// Borrow the unrestricted carrier for subsequent parameter queries.
    pub(crate) const fn source(&self) -> &BezierSelectedFiberSource2 {
        &self.source
    }

    /// Borrow a rational source directly. An analytic parallel has no such view here.
    pub(crate) const fn rational_curve(&self) -> Option<&RationalBezier2> {
        match &self.source {
            BezierSelectedFiberSource2::Rational(curve) => Some(curve),
            BezierSelectedFiberSource2::AnalyticParallel(_) => None,
        }
    }

    /// Borrow a stored normal parallel without lifting a rational source.
    pub(crate) const fn analytic_parallel(&self) -> Option<&BezierParallel2> {
        match &self.source {
            BezierSelectedFiberSource2::Rational(_) => None,
            BezierSelectedFiberSource2::AnalyticParallel(parallel) => Some(parallel),
        }
    }

    /// Returns the analytic carrier in the fragment's native source chart.
    ///
    /// Rational selected fibers are the zero-distance member of the same
    /// parallel family. Keeping that conversion here gives every downstream
    /// curve operation one carrier authority without globalizing either
    /// selected range boundary. Lifting a rational source can fail when either
    /// parallel record is refused. Existing parallels only need a clone.
    pub(crate) fn parallel_carrier(&self) -> CurveResult<BezierParallel2> {
        match &self.source {
            BezierSelectedFiberSource2::Rational(curve) => BezierParallel2::from_source(
                crate::BezierParallelSource2::Rational(curve.clone()),
                Real::zero(),
            ),
            BezierSelectedFiberSource2::AnalyticParallel(parallel) => Ok(parallel.clone()),
        }
    }

    /// Borrow the source interval in its stored order for either traversal.
    pub(crate) const fn range(&self) -> &CurveParameterRange2 {
        &self.range
    }

    /// Whether the first point visited lies at the stored range end.
    pub(crate) const fn is_reversed(&self) -> bool {
        self.reversed
    }

    /// Borrow the entry point, using the upper cut on reverse traversal.
    pub(crate) const fn start_point(&self) -> &CurvePoint2 {
        if self.reversed {
            &self.end_point
        } else {
            &self.start_point
        }
    }

    /// Borrow the exit point, using the lower cut on reverse traversal.
    pub(crate) const fn end_point(&self) -> &CurvePoint2 {
        if self.reversed {
            &self.start_point
        } else {
            &self.end_point
        }
    }

    /// Select a scalar strictly between the source cuts and evaluate it on
    /// the carrier. Rational extensions use the affine chart. Failure to
    /// separate the cuts or evaluate a finite point propagates to the caller.
    pub(crate) fn representative_point(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Point2>> {
        let parameter = decided!(
            self.range
                .start()
                .strict_scalar_between_ordered(self.range.end(), policy)?,
            Ok
        );
        match &self.source {
            // Selected ranges may lie on the source's extension beyond the
            // unit span; the affine chart evaluates any finite parameter.
            BezierSelectedFiberSource2::Rational(curve) => {
                Ok(curve.point_at_affine_classified(&parameter, policy))
            }
            BezierSelectedFiberSource2::AnalyticParallel(parallel) => {
                parallel.point_at_with_policy(&parameter, policy)
            }
        }
    }

    /// Flip traversal while preserving the source, cuts and their point evidence.
    pub(crate) fn reversed(&self) -> Self {
        let mut reversed = self.clone();
        reversed.reversed = !reversed.reversed;
        reversed
    }
}

impl BezierParallelFragment2 {
    /// Retain a nonempty ordered range and record descending traversal separately.
    /// At zero distance a rational source needs a finite chart but no normal.
    /// Otherwise reject undefined normals and unsplit interior cusps. An
    /// undecided domain predicate or resource refusal blocks admission.
    pub(crate) fn try_new(
        parallel: BezierParallel2,
        range: BezierParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        crate::policy::classify_result_with_work(|| {
            let order = decided!(
                range
                    .start()
                    .cmp_by_refinement_with_policy(range.end(), policy)?,
                Ok
            );
            let (range, reversed) = match order {
                Ordering::Less => (range, false),
                Ordering::Greater => (range.reversed(), true),
                Ordering::Equal => return Err(CurveError::InvalidBezierRange),
            };
            let distance_sign = match crate::classify::real_sign(parallel.distance(), policy) {
                Some(sign) => sign,
                None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
            };
            let active_range = CurveParameterRange2::from_bezier_range(range.clone());
            if distance_sign == RealSign::Zero {
                if let crate::BezierParallelSource2::Rational(source) = parallel.source() {
                    match source.denominator_sign(&active_range) {
                        Classification::Decided(RealSign::Positive | RealSign::Negative) => {}
                        Classification::Decided(RealSign::Zero) => {
                            return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                        }
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                }
            } else {
                let analysis = decided!(
                    parallel.singularity_analysis_with_policy(&active_range, policy)?,
                    Ok
                );
                for singularity in analysis.source_singularities() {
                    match parameter_in_range(singularity, &range, true, policy)? {
                        Classification::Decided(true) => {
                            return Err(CurveError::Topology(
                                "analytic parallel range contains an undefined source normal"
                                    .into(),
                            ));
                        }
                        Classification::Decided(false) => {}
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                }
                for cusp in analysis.parallel_cusps() {
                    match parameter_in_range(cusp, &range, false, policy)? {
                        Classification::Decided(true) => {
                            return Err(CurveError::Topology(
                                "analytic parallel range contains an unsplit interior cusp".into(),
                            ));
                        }
                        Classification::Decided(false) => {}
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                }
            }
            Ok(Classification::Decided(Self {
                parallel,
                range,
                reversed,
            }))
        })
    }

    /// Store a previously certified increasing range and its traversal flag.
    /// The caller owns the domain and regularity checks normally made by `try_new`.
    pub(crate) fn from_certified_range(
        parallel: BezierParallel2,
        range: BezierParameterRange2,
        reversed: bool,
    ) -> Self {
        Self {
            parallel,
            range,
            reversed,
        }
    }

    /// Returns the clone-shared exact analytic parallel.
    pub const fn parallel(&self) -> &BezierParallel2 {
        &self.parallel
    }

    /// Returns the ascending exact source-parameter range.
    pub const fn range(&self) -> &BezierParameterRange2 {
        &self.range
    }

    /// Returns whether boundary traversal opposes source-parameter order.
    pub const fn is_reversed(&self) -> bool {
        self.reversed
    }

    /// Returns this same exact range in the opposite boundary direction.
    pub fn reversed(&self) -> Self {
        Self {
            parallel: self.parallel.clone(),
            range: self.range.clone(),
            reversed: !self.reversed,
        }
    }

    /// Constructs an exact represented point strictly inside this range.
    pub fn representative_point(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Point2>> {
        let parameter = decided!(
            self.range
                .start()
                .strict_scalar_between_ordered(self.range.end(), policy)?,
            Ok
        );
        self.parallel.point_at_with_policy(&parameter, policy)
    }
}

/// Compare against both ends of an increasing range by refinement.
/// Request closed or open membership and preserve unresolved comparisons.
fn parameter_in_range(
    parameter: &BezierParameter2,
    range: &BezierParameterRange2,
    include_endpoints: bool,
    policy: &CurveContext,
) -> CurveResult<Classification<bool>> {
    let start = decided!(
        parameter.cmp_by_refinement_with_policy(range.start(), policy)?,
        Ok
    );
    let end = decided!(
        parameter.cmp_by_refinement_with_policy(range.end(), policy)?,
        Ok
    );
    Ok(Classification::Decided(if include_endpoints {
        !start.is_lt() && !end.is_gt()
    } else {
        start.is_gt() && end.is_lt()
    }))
}

impl BezierSubcurve2 {
    /// Classifies the complete support image, not just its two endpoints.
    pub(crate) fn point_image(&self, policy: &CurveContext) -> Classification<Option<Point2>> {
        use crate::rational_bezier::point_image_from_residuals;
        let start = self.start();
        match self {
            Self::Quadratic(curve) => point_image_from_residuals(
                start,
                curve
                    .control_points()
                    .into_iter()
                    .skip(1)
                    .map(|point| [point.x() - start.x(), point.y() - start.y()]),
                policy,
            ),
            Self::Cubic(curve) => point_image_from_residuals(
                start,
                curve
                    .control_points()
                    .into_iter()
                    .skip(1)
                    .map(|point| [point.x() - start.x(), point.y() - start.y()]),
                policy,
            ),
            Self::RationalQuadratic(curve) => {
                point_image_from_residuals(
                    start,
                    curve.control_points().into_iter().zip(curve.weights()).map(
                        |(point, weight)| {
                            [
                                (point.x() - start.x()) * weight,
                                (point.y() - start.y()) * weight,
                            ]
                        },
                    ),
                    policy,
                )
            }
            Self::Rational(curve) => point_image_from_residuals(
                start,
                curve.homogeneous_controls().iter().map(|control| {
                    [
                        control.x() - start.x() * control.weight(),
                        control.y() - start.y() * control.weight(),
                    ]
                }),
                policy,
            ),
        }
    }

    /// Classifies whether one coordinate is a certified injective parameter for
    /// this complete subcurve image.
    pub(crate) fn certified_injective_axis(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        crate::policy::classify_result_with_work(|| {
            match self {
                Self::Quadratic(curve)
                    if polynomial_control_polygon_has_injective_axis(
                        curve.control_points(),
                        policy,
                    ) =>
                {
                    return Ok(Classification::Decided(true));
                }
                Self::Cubic(curve)
                    if polynomial_control_polygon_has_injective_axis(
                        curve.control_points(),
                        policy,
                    ) =>
                {
                    return Ok(Classification::Decided(true));
                }
                Self::Quadratic(_)
                | Self::Cubic(_)
                | Self::RationalQuadratic(_)
                | Self::Rational(_) => {}
            }

            if let Self::Rational(curve) = self {
                return rational_curve_has_injective_axis(curve, policy);
            }
            let curve = RationalBezier2::try_from_subcurve(self)?;
            rational_curve_has_injective_axis(&curve, policy)
        })
    }

    /// Classifies injectivity of the complete image, including retained conic
    /// spans whose provenance is stronger than a coordinate-axis certificate.
    pub(crate) fn certified_injective_image(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        crate::policy::classify_result_with_work(|| {
            let circular_quadratic = match self {
                Self::RationalQuadratic(curve) => curve.retained_circular_conic().is_some(),
                Self::Rational(curve) => {
                    curve.retained_circular_conic().is_some()
                        && decided!(
                            optional_predicate(curve.quadratic_homogeneous_controls(policy)?),
                            Ok
                        )
                        .flatten()
                        .is_some()
                }
                _ => false,
            };
            // A circle equation alone says nothing about repeated traversal.
            // The retained nondegenerate quadratic chart supplies injectivity;
            // degree elevations retain that proof only after exact reduction.
            // Distinct endpoints exclude a collapsed chart with inherited support.
            if circular_quadratic
                && crate::classify::is_zero(
                    &self.start().distance_squared(self.end()),
                    &policy.strict_counterpart(),
                ) == Some(false)
            {
                return Ok(Classification::Decided(true));
            }
            self.certified_injective_axis(policy)
        })
    }

    #[cfg(test)]
    /// Test for a positive injectivity proof. False also covers a declined
    /// proof or an error and cannot establish that the image retraces.
    pub(crate) fn has_certified_injective_image(&self, policy: &CurveContext) -> bool {
        matches!(
            self.certified_injective_image(policy),
            Ok(Classification::Decided(true))
        )
    }

    /// Returns the exact local-parameter start point.
    pub fn start(&self) -> &Point2 {
        match self {
            Self::Quadratic(curve) => curve.start(),
            Self::Cubic(curve) => curve.start(),
            Self::RationalQuadratic(curve) => curve.start(),
            Self::Rational(curve) => curve.start(),
        }
    }

    /// Returns the exact local-parameter end point.
    pub fn end(&self) -> &Point2 {
        match self {
            Self::Quadratic(curve) => curve.end(),
            Self::Cubic(curve) => curve.end(),
            Self::RationalQuadratic(curve) => curve.end(),
            Self::Rational(curve) => curve.end(),
        }
    }

    /// Evaluate at an exact local parameter. Preserve work and result
    /// storage refusals. The general rational evaluator checks its unit
    /// chart. For a retained extension use [`Self::point_at_affine_with_policy`].
    pub(crate) fn point_at_with_policy(
        &self,
        parameter: &Real,
        policy: &CurveContext,
    ) -> Classification<Point2> {
        match self {
            Self::Quadratic(curve) => curve
                .point_at(parameter.clone())
                .map_or_else(crate::policy::projection_failure, Classification::Decided),
            Self::Cubic(curve) => curve
                .point_at(parameter.clone())
                .map_or_else(crate::policy::projection_failure, Classification::Decided),
            Self::RationalQuadratic(curve) => curve.point_at_with_policy(parameter.clone(), policy),
            Self::Rational(curve) => curve.point_at_classified(parameter, policy),
        }
    }

    /// Evaluate a retained support at an admitted finite affine parameter.
    /// The general rational chart checks the local weight even outside [0, 1].
    pub(crate) fn point_at_affine_with_policy(
        &self,
        parameter: &Real,
        policy: &CurveContext,
    ) -> Classification<Point2> {
        match self {
            Self::Rational(curve) => curve.point_at_affine_classified(parameter, policy),
            _ => self.point_at_with_policy(parameter, policy),
        }
    }

    /// Splits one certified ordered finite source range, preserving algebraic
    /// endpoint images and materializing represented intervals when possible.
    /// A refused source or image owner withholds the entire partition.
    pub(crate) fn split_at_parameters_refined(
        &self,
        range: &BezierParameterRange2,
        parameters: &[BezierParameter2],
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierSplitMaterialization2>> {
        split_curve_at_parameters(
            range,
            parameters,
            policy,
            true,
            false,
            |start, end| {
                // Keep compact native kernels on their certified domain. An
                // exterior interval gets a fresh affine chart; unit-domain
                // injectivity facts must not escape with that extension.
                if in_closed_unit_interval(start, policy) == Some(true)
                    && in_closed_unit_interval(end, policy) == Some(true)
                {
                    self.subcurve_between_exact(start, end, policy)
                } else {
                    self.subcurve_between_affine_exact(start, end, policy)
                }
            },
            |parameter| {
                Ok(
                    BezierAlgebraicEndpointImage2::from_source_curve_first_order(
                        self, parameter, policy,
                    ),
                )
            },
            self.clone(),
        )
    }

    /// Restrict to ordered cuts in the closed unit interval. The conic path
    /// may require general homogeneous controls. Return validation errors
    /// or unresolved rational constructions to the caller.
    pub(crate) fn subcurve_between_exact(
        &self,
        start: &Real,
        end: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        match self {
            Self::Quadratic(curve) => Ok(Classification::Decided(Self::Quadratic(
                curve.subcurve_between_exact_with_policy(start, end, policy)?,
            ))),
            Self::Cubic(curve) => Ok(Classification::Decided(Self::Cubic(
                curve.subcurve_between_exact_with_policy(start, end, policy)?,
            ))),
            Self::RationalQuadratic(curve) => {
                curve.subcurve_between_exact_native(start, end, policy)
            }
            Self::Rational(curve) => curve
                .subcurve_between_exact_with_policy(start, end, policy)
                .map(|result| result.map(Self::Rational)),
        }
    }

    /// Restrict in the affine chart, allowing exterior cuts. Rational
    /// quadratics use the general rational path. Propagate range errors
    /// and unresolved denominators.
    pub(crate) fn subcurve_between_affine_exact(
        &self,
        start: &Real,
        end: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        Ok(match self {
            Self::Quadratic(curve) => Classification::Decided(Self::Quadratic(
                curve.subcurve_between_affine_exact(start, end, policy)?,
            )),
            Self::Cubic(curve) => Classification::Decided(Self::Cubic(
                curve.subcurve_between_affine_exact(start, end, policy)?,
            )),
            Self::RationalQuadratic(curve) => RationalBezier2::try_from(curve)?
                .subcurve_between_affine_exact(start, end, policy)?
                .map(Self::Rational),
            Self::Rational(curve) => curve
                .subcurve_between_affine_exact(start, end, policy)?
                .map(Self::Rational),
        })
    }

    /// Reverse the control order and preserve directed support evidence.
    /// A refused rational row, span or quadratic proof blocks publication.
    pub fn reversed(&self) -> CurveResult<Self> {
        Ok(match self {
            Self::Quadratic(curve) => Self::Quadratic(curve.reversed_with_retained_provenance()?),
            Self::Cubic(curve) => Self::Cubic(CubicBezier2::new(
                curve.end().clone(),
                curve.control2().clone(),
                curve.control1().clone(),
                curve.start().clone(),
            )),
            Self::RationalQuadratic(curve) => Self::RationalQuadratic(
                RationalQuadraticBezier2::try_new_with_common_weight_sign_and_implicit_conic(
                    curve.end().clone(),
                    curve.control().clone(),
                    curve.start().clone(),
                    curve.end_weight().clone(),
                    curve.control_weight().clone(),
                    curve.start_weight().clone(),
                    curve.common_nonzero_weight_sign(&CurveContext::STRICT),
                    curve.retained_implicit_quadratic_conic().cloned(),
                    curve.retained_circular_conic().cloned(),
                )?,
            ),
            Self::Rational(curve) => Self::Rational(curve.reversed_controls()?),
        })
    }
}

/// Seek a monotone axis with distinct endpoint coordinates, x before y.
/// A positive proof on either axis suffices. Otherwise return the first
/// uncertainty or false if both axes failed conclusively. A resource refusal
/// stops the proof before another axis can supersede it.
fn rational_curve_has_injective_axis(
    curve: &RationalBezier2,
    policy: &CurveContext,
) -> CurveResult<Classification<bool>> {
    prove_on_either_axis(|axis| curve.injective_axis_proof(axis, policy))
}

/// For a nonempty control polygon, seek one coordinate that changes
/// overall and never steps against its endpoint order. An unresolved
/// step defeats that axis. Failure gives no proof of self-intersection.
fn polynomial_control_polygon_has_injective_axis<const N: usize>(
    control_points: [&Point2; N],
    policy: &CurveContext,
) -> bool {
    [Axis2::X, Axis2::Y].into_iter().any(|axis| {
        let Some(direction) = compare_reals(
            point_coordinate(control_points[0], axis),
            point_coordinate(control_points[N - 1], axis),
            policy,
        ) else {
            return false;
        };
        if direction == Ordering::Equal {
            return false;
        }
        control_points.windows(2).all(|pair| {
            compare_reals(
                point_coordinate(pair[0], axis),
                point_coordinate(pair[1], axis),
                policy,
            )
            .is_some_and(|ordering| ordering == Ordering::Equal || ordering == direction)
        })
    })
}

/// Borrow the component used for a control polygon monotonicity check.
fn point_coordinate(point: &Point2, axis: Axis2) -> &Real {
    match axis {
        Axis2::X => point.x(),
        Axis2::Y => point.y(),
    }
}

impl BezierSplitFragment2 {
    /// Returns the retained fragment in reverse traversal direction.
    ///
    /// Materialized fragments reverse exactly. Algebraic endpoint-image
    /// carriers retain their source-oriented parameter range and exact images,
    /// while recording the opposite traversal direction. Consumers transform
    /// endpoint and derivative evidence when they traverse the carrier.
    /// Reversing a selected polynomial branch requires a fresh owner.
    /// A refused allocation or interrupted work prevents publication.
    pub fn reversed(&self) -> CurveResult<Self> {
        match self {
            Self::Materialized { start, end, curve } => Ok(Self::Materialized {
                start: start.clone(),
                end: end.clone(),
                curve: curve.reversed()?,
            }),
            Self::RetainedBezier {
                reversed,
                start,
                end,
                source_curve,
                start_image,
                end_image,
            } => Ok(Self::RetainedBezier {
                reversed: !reversed,
                start: start.clone(),
                end: end.clone(),
                source_curve: source_curve.clone(),
                start_image: start_image.clone(),
                end_image: end_image.clone(),
            }),
            Self::AnalyticParallel(fragment) => Ok(Self::AnalyticParallel(fragment.reversed())),
            Self::AlgebraicChord(chord) => Ok(Self::AlgebraicChord(chord.reversed()?)),
            Self::AlgebraicCuspSemicircle(fragment) => {
                Ok(Self::AlgebraicCuspSemicircle(fragment.reversed()?))
            }
            Self::SelectedFiber(fragment) => Ok(Self::SelectedFiber(fragment.reversed())),
            Self::Polynomial(branch) => {
                crate::storage::require_slots(Self::polynomial(branch.reversed()))
            }
        }
    }
}

impl QuadraticBezier2 {
    #[cfg(test)]
    /// Exercise unit cuts with witness promotion and interval ordering.
    /// Retain quadratic endpoint images for algebraic boundaries.
    pub(crate) fn split_at_parameters(
        &self,
        parameters: &[BezierParameter2],
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierSplitMaterialization2>> {
        split_curve_at_parameters(
            &BezierParameterRange2::from_exact(Real::zero(), Real::one()),
            parameters,
            policy,
            false,
            true,
            |start, end| {
                Ok(Classification::Decided(BezierSubcurve2::Quadratic(
                    self.subcurve_between_exact_with_policy(start, end, policy)?,
                )))
            },
            |parameter| BezierAlgebraicEndpointImage2::quadratic(self, parameter, policy),
            BezierSubcurve2::Quadratic(self.clone()),
        )
    }

    /// Restrict to nondecreasing cuts in the closed unit interval.
    /// Equal cuts give a constant curve. Proved exterior or descending cuts
    /// are invalid. Either exterior cut suffices even if membership at the
    /// other cut is unresolved. A proved descent also suffices if unit
    /// membership is unknown. A required undecided comparison blocks subdivision.
    pub fn subcurve_between_exact(
        &self,
        start: &Real,
        end: &Real,
    ) -> crate::ExactCurveResult<QuadraticBezier2> {
        self.subcurve_between_exact_with_policy(start, end, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid(
                    crate::CurveOperation2::Subdivision,
                    crate::CurveFamily2::QuadraticBezier,
                    cause,
                )
            })
    }

    /// [`Self::subcurve_between_exact`] under an explicit predicate policy.
    pub(crate) fn subcurve_between_exact_with_policy(
        &self,
        start: &Real,
        end: &Real,
        policy: &CurveContext,
    ) -> CurveResult<QuadraticBezier2> {
        let order = require_projection(unit_range_order(start, end, policy)?)?;
        self.subcurve_between_ordered(start, end, order, policy)
    }

    /// Restrict the quadratic at ordered affine cuts by subdivision. Equal
    /// cuts give a constant. For an interval ending at zero split at the
    /// start first to avoid division by zero. Invalid order or division fails.
    pub(crate) fn subcurve_between_affine_exact(
        &self,
        start: &Real,
        end: &Real,
        policy: &CurveContext,
    ) -> CurveResult<QuadraticBezier2> {
        let order = require_projection(ordered_range(start, end, policy)?)?;
        self.subcurve_between_ordered(start, end, order, policy)
    }

    /// Apply the nondecreasing order established by the caller's unit
    /// or affine check. A repeated cut gives the constant point image.
    fn subcurve_between_ordered(
        &self,
        start: &Real,
        end: &Real,
        order: Ordering,
        policy: &CurveContext,
    ) -> CurveResult<Self> {
        if order.is_eq() {
            let point = self.point_at(start.clone())?;
            return Ok(QuadraticBezier2::new(point.clone(), point.clone(), point));
        }
        if compare_reals(start, &Real::zero(), policy) == Some(Ordering::Equal)
            && compare_reals(end, &Real::one(), policy) == Some(Ordering::Equal)
        {
            return Ok(self.clone());
        }
        if compare_reals(start, &Real::zero(), policy) == Some(Ordering::Equal) {
            let (left, _) = self.split_at_exact(end.clone())?;
            return Ok(left);
        }
        if compare_reals(end, &Real::one(), policy) == Some(Ordering::Equal) {
            let (_, right) = self.split_at_exact(start.clone())?;
            return Ok(right);
        }
        if compare_reals(end, &Real::zero(), policy) == Some(Ordering::Equal) {
            // The usual split-at-end construction computes `start / end`.
            // An exterior interval `[start, 0]` is perfectly finite, so use
            // the equivalent split-at-start chart and avoid manufacturing a
            // projective pole at the represented endpoint.
            let (_, right) = self.split_at_exact(start.clone())?;
            let local_end = ((end - start) / (Real::one() - start))?;
            let (middle, _) = right.split_at_exact(local_end)?;
            return Ok(middle);
        }

        let (left, _) = self.split_at_exact(end.clone())?;
        let local_start = (start.clone() / end.clone())?;
        let (_, middle) = left.split_at_exact(local_start)?;
        Ok(middle)
    }

    /// Split the quadratic at a represented parameter by de Casteljau
    /// interpolation. The two unit charts cover `[0,t]` and `[t,1]` in
    /// that order, including reversed and extrapolated intervals.
    ///
    /// A promoted line retains directed support and incident contacts on
    /// each noncollapsed child when its orientation is known. A point child
    /// needs no line proof. An unresolved orientation cannot carry directed
    /// contacts. A refused control, support, contact list or proof owner returns
    /// [`CurveError::StorageUnavailable`] without publishing either child.
    /// An interrupted work scope also fails. Scalar allocations have
    /// separate limits.
    pub fn split_at_exact(&self, t: Real) -> CurveResult<(Self, Self)> {
        crate::storage::require_slots(crate::policy::poll_work())?;
        let one_minus_t = Real::one() - &t;
        let [left, cut, right] = self.subdivision_coordinates(&t, &one_minus_t);
        let p01 = Point2::try_from(left)?;
        let p12 = Point2::try_from(right)?;
        let p012 = Point2::try_from(cut)?;
        let children = if self.retained_exact_line_image().is_none() {
            (
                Self::new(self.start().clone(), p01, p012.clone()),
                Self::new(p012, p12, self.end().clone()),
            )
        } else if t == Real::zero() {
            (
                Self::new(
                    self.start().clone(),
                    self.start().clone(),
                    self.start().clone(),
                ),
                self.clone(),
            )
        } else if t == Real::one() {
            (
                self.clone(),
                Self::new(self.end().clone(), self.end().clone(), self.end().clone()),
            )
        } else {
            let left_contacts = self.line_contacts_at(BezierEndpoint::Start)?;
            let right_contacts = self.line_contacts_at(BezierEndpoint::End)?;
            (
                self.with_retained_line_fragment(
                    self.start().clone(),
                    p01,
                    p012.clone(),
                    &t,
                    left_contacts,
                )?,
                self.with_retained_line_fragment(
                    p012,
                    p12,
                    self.end().clone(),
                    &one_minus_t,
                    right_contacts,
                )?,
            )
        };
        crate::storage::require_slots(crate::policy::decided_after_work(children))
    }
}

impl CubicBezier2 {
    /// Restrict to nondecreasing cuts in the closed unit interval.
    /// Equal cuts give a constant curve. Proved exterior or descending cuts
    /// are invalid. Either exterior cut suffices even if membership at the
    /// other cut is unresolved. A proved descent also suffices if unit
    /// membership is unknown. A required undecided comparison blocks subdivision.
    pub fn subcurve_between_exact(
        &self,
        start: &Real,
        end: &Real,
    ) -> crate::ExactCurveResult<CubicBezier2> {
        self.subcurve_between_exact_with_policy(start, end, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid(
                    crate::CurveOperation2::Subdivision,
                    crate::CurveFamily2::CubicBezier,
                    cause,
                )
            })
    }

    /// [`Self::subcurve_between_exact`] under an explicit predicate policy.
    pub(crate) fn subcurve_between_exact_with_policy(
        &self,
        start: &Real,
        end: &Real,
        policy: &CurveContext,
    ) -> CurveResult<CubicBezier2> {
        let order = require_projection(unit_range_order(start, end, policy)?)?;
        self.subcurve_between_ordered(start, end, order, policy)
    }

    /// Restrict the cubic at ordered affine cuts, including extensions.
    /// Repeat one point for equal cuts and split from the start when the
    /// end is zero. Propagate ordering and division errors.
    pub(crate) fn subcurve_between_affine_exact(
        &self,
        start: &Real,
        end: &Real,
        policy: &CurveContext,
    ) -> CurveResult<CubicBezier2> {
        let order = require_projection(ordered_range(start, end, policy)?)?;
        self.subcurve_between_ordered(start, end, order, policy)
    }

    /// Apply the nondecreasing order established by the caller's unit
    /// or affine check. A repeated cut gives the constant point image.
    fn subcurve_between_ordered(
        &self,
        start: &Real,
        end: &Real,
        order: Ordering,
        policy: &CurveContext,
    ) -> CurveResult<Self> {
        if order.is_eq() {
            let point = self.point_at(start.clone())?;
            return Ok(CubicBezier2::new(
                point.clone(),
                point.clone(),
                point.clone(),
                point,
            ));
        }
        if compare_reals(start, &Real::zero(), policy) == Some(Ordering::Equal)
            && compare_reals(end, &Real::one(), policy) == Some(Ordering::Equal)
        {
            return Ok(self.clone());
        }
        if compare_reals(start, &Real::zero(), policy) == Some(Ordering::Equal) {
            let (left, _) = self.split_at_exact(end.clone())?;
            return Ok(left);
        }
        if compare_reals(end, &Real::one(), policy) == Some(Ordering::Equal) {
            let (_, right) = self.split_at_exact(start.clone())?;
            return Ok(right);
        }
        if compare_reals(end, &Real::zero(), policy) == Some(Ordering::Equal) {
            let (_, right) = self.split_at_exact(start.clone())?;
            let local_end = ((end - start) / (Real::one() - start))?;
            let (middle, _) = right.split_at_exact(local_end)?;
            return Ok(middle);
        }

        let (left, _) = self.split_at_exact(end.clone())?;
        let local_start = (start.clone() / end.clone())?;
        let (_, middle) = left.split_at_exact(local_start)?;
        Ok(middle)
    }

    /// Split at any represented parameter, including extrapolation.
    /// The children map their unit intervals to `[0,t]` and `[t,1]`
    /// and share the exact cut. Refusal of any control allocation
    /// returns [`CurveError::StorageUnavailable`]. Denied work blocks
    /// both children. Scalar arithmetic has separate resource costs.
    pub fn split_at_exact(&self, t: Real) -> CurveResult<(Self, Self)> {
        crate::policy::curve_result_with_work(|| {
            let [p01, p012, cut, p123, p23] = self.subdivision_coordinates(&t);
            let cut = Point2::try_from(cut)?;
            Ok((
                Self::new(
                    self.start().clone(),
                    Point2::try_from(p01)?,
                    Point2::try_from(p012)?,
                    cut.clone(),
                ),
                Self::new(
                    cut,
                    Point2::try_from(p123)?,
                    Point2::try_from(p23)?,
                    self.end().clone(),
                ),
            ))
        })
    }
}

impl RationalQuadraticBezier2 {
    #[cfg(test)]
    /// Use interval ordering and witness promotion on the unit conic.
    /// Keep homogeneous children when an interior weight vanishes.
    pub(crate) fn split_at_parameters(
        &self,
        parameters: &[BezierParameter2],
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierSplitMaterialization2>> {
        split_curve_at_parameters(
            &BezierParameterRange2::from_exact(Real::zero(), Real::one()),
            parameters,
            policy,
            false,
            true,
            |start, end| self.subcurve_between_exact_native(start, end, policy),
            |parameter| BezierAlgebraicEndpointImage2::rational_quadratic(self, parameter, policy),
            BezierSubcurve2::RationalQuadratic(self.clone()),
        )
    }

    /// Materializes the exact conic subcurve over `[start, end]` as general
    /// curve geometry. Strict predicates require nondecreasing unit cuts.
    /// A proved exterior cut or descending range is invalid, even if
    /// membership of one cut is unresolved. A repeated cut needs a finite
    /// image. A required undecided comparison blocks the restriction.
    ///
    /// A finite conic may have a zero interior homogeneous weight after a cut.
    /// Such a result retains its homogeneous quadratic instead of requiring an
    /// affine control point that does not exist.
    pub fn subcurve_between_exact(
        &self,
        start: &Real,
        end: &Real,
    ) -> crate::ExactCurveResult<crate::CurveGeometry2> {
        self.subcurve_between_exact_with_policy(start, end, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid(
                    crate::CurveOperation2::Subdivision,
                    crate::CurveFamily2::RationalQuadraticBezier,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided_for(
                    crate::CurveOperation2::Subdivision,
                    crate::CurveFamily2::RationalQuadraticBezier,
                    value,
                )
            })
    }

    /// [`Self::subcurve_between_exact`] under an explicit predicate policy.
    pub(crate) fn subcurve_between_exact_with_policy(
        &self,
        start: &Real,
        end: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<crate::CurveGeometry2>> {
        Ok(self
            .subcurve_between_exact_native(start, end, policy)?
            .map(crate::CurveGeometry2::from_bezier))
    }

    /// Validate the unit range strictly and evaluate the homogeneous
    /// quadratic blossom at the two cuts. A repeated cut needs a finite
    /// point. A nonprojectable middle control can require a general rational span.
    pub(crate) fn subcurve_between_exact_native(
        &self,
        start: &Real,
        end: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierSubcurve2>> {
        crate::policy::classify_result_with_work(|| {
            let strict = policy.strict_counterpart();
            if require_projection(unit_range_order(start, end, &strict)?)?.is_eq() {
                let point = decided!(self.point_at_with_policy(start.clone(), &strict), Ok);
                return Ok(Classification::Decided(BezierSubcurve2::RationalQuadratic(
                    RationalQuadraticBezier2::try_new(
                        point.clone(),
                        point.clone(),
                        point,
                        Real::one(),
                        Real::one(),
                        Real::one(),
                    )?,
                )));
            }
            if compare_reals(start, &Real::zero(), &strict) == Some(Ordering::Equal)
                && compare_reals(end, &Real::one(), &strict) == Some(Ordering::Equal)
            {
                return Ok(Classification::Decided(BezierSubcurve2::RationalQuadratic(
                    self.clone(),
                )));
            }
            let points = self.control_points();
            let weights = self.weights();
            let controls: [_; 3] = std::array::from_fn(|i| {
                HomogeneousControl2::from_affine(points[i], weights[i].clone())
            });
            // The symmetric quadratic blossom gives H(start,start),
            // H(start,end), H(end,end) directly. No local start/end division or
            // intermediate affine control net is needed.
            let first = controls[0].lerp(&controls[1], start);
            let second = controls[1].lerp(&controls[2], start);
            let last_first = controls[0].lerp(&controls[1], end);
            let last_second = controls[1].lerp(&controls[2], end);
            self.materialize_homogeneous_subcurve(
                [
                    first.lerp(&second, start),
                    first.lerp(&second, end),
                    last_first.lerp(&last_second, end),
                ],
                self.common_nonzero_weight_sign(&strict),
                &strict,
            )
        })
    }

    /// Splits this rational quadratic at one exact finite parameter.
    ///
    /// Finite endpoints are required; an interior homogeneous control need
    /// not have a finite affine projection. Exterior cuts do not inherit the
    /// source's unit-domain weight-sign certificate.
    pub fn split_at_exact(
        &self,
        t: Real,
    ) -> crate::ExactCurveResult<(crate::CurveGeometry2, crate::CurveGeometry2)> {
        self.split_at_exact_with_policy(t, &crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid(
                    crate::CurveOperation2::Subdivision,
                    crate::CurveFamily2::RationalQuadraticBezier,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided_for(
                    crate::CurveOperation2::Subdivision,
                    crate::CurveFamily2::RationalQuadraticBezier,
                    value,
                )
            })
    }

    /// [`Self::split_at_exact`] under an explicit predicate policy.
    pub(crate) fn split_at_exact_with_policy(
        &self,
        t: Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<(crate::CurveGeometry2, crate::CurveGeometry2)>> {
        Ok(self
            .split_at_exact_native(t, policy)?
            .map(|(first, second)| {
                (
                    crate::CurveGeometry2::from_bezier(first),
                    crate::CurveGeometry2::from_bezier(second),
                )
            }))
    }

    /// Subdivide in homogeneous coordinates under strict predicates.
    /// Only a certified unit cut carries the common weight sign into the
    /// children. Either half can fail construction or projection.
    pub(crate) fn split_at_exact_native(
        &self,
        t: Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<(BezierSubcurve2, BezierSubcurve2)>> {
        crate::policy::classify_result_with_work(|| {
            let strict = policy.strict_counterpart();
            let retained_common_weight_sign = if in_closed_unit_interval(&t, &strict) == Some(true)
            {
                self.common_nonzero_weight_sign(&strict)
            } else {
                None
            };
            let points = self.control_points();
            let weights = self.weights();
            let [start, control, end] = std::array::from_fn(|i| {
                HomogeneousControl2::from_affine(points[i], weights[i].clone())
            });
            let first = start.lerp(&control, &t);
            let second = control.lerp(&end, &t);
            let contact = first.lerp(&second, &t);
            let left = decided!(
                self.materialize_homogeneous_subcurve(
                    [start, first, contact.clone()],
                    retained_common_weight_sign,
                    &strict,
                )?,
                Ok
            );
            Ok(self
                .materialize_homogeneous_subcurve(
                    [contact, second, end],
                    retained_common_weight_sign,
                    &strict,
                )?
                .map(|right| (left, right)))
        })
    }

    /// Project the three controls when possible. Unresolved endpoints stop
    /// construction. If only the middle projection fails, retain homogeneous
    /// controls and transfer the available conic evidence to a general rational span.
    fn materialize_homogeneous_subcurve(
        &self,
        controls: [HomogeneousControl2; 3],
        retained_common_weight_sign: Option<RealSign>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierSubcurve2>> {
        let points = controls.each_ref().map(|control| {
            crate::policy::classify_with_work(|| {
                project_homogeneous(&control.weight, || [&control.x, &control.y], policy)
            })
        });
        for point in &points {
            if let Classification::Uncertain(reason) = point
                && reason.is_resource_failure()
            {
                return Ok(Classification::Uncertain(*reason));
            }
        }
        match points {
            [
                Classification::Decided(start),
                Classification::Decided(control),
                Classification::Decided(end),
            ] => {
                let [start_weight, control_weight, end_weight] =
                    controls.map(|control| control.weight().clone());
                Ok(Classification::Decided(BezierSubcurve2::RationalQuadratic(
                    RationalQuadraticBezier2::try_new_with_common_weight_sign_and_implicit_conic(
                        start,
                        control,
                        end,
                        start_weight,
                        control_weight,
                        end_weight,
                        retained_common_weight_sign,
                        self.retained_implicit_quadratic_conic().cloned(),
                        self.retained_circular_conic().cloned(),
                    )?,
                )))
            }
            [Classification::Uncertain(reason), _, _]
            | [_, _, Classification::Uncertain(reason)] => Ok(Classification::Uncertain(reason)),
            [_, Classification::Uncertain(_), _] => {
                Ok(RationalBezier2::from_homogeneous_controls_with_policy(
                    decided!(crate::storage::copy(&controls), Ok),
                    policy,
                )?
                .map(|curve| {
                    let curve = match self.retained_implicit_quadratic_conic() {
                        Some(conic) => curve.with_implicit_quadratic_conic(
                            conic.clone(),
                            self.retained_circular_conic().cloned(),
                        ),
                        None => curve,
                    };
                    BezierSubcurve2::Rational(curve)
                }))
            }
        }
    }
}

impl RationalBezier2 {
    #[cfg(test)]
    /// Split the unit span with interval ordering and witness promotion.
    /// Require finite scalar cuts and retain selected rational endpoint images.
    pub(crate) fn split_at_parameters(
        &self,
        parameters: &[BezierParameter2],
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierSplitMaterialization2>> {
        split_curve_at_parameters(
            &BezierParameterRange2::from_exact(Real::zero(), Real::one()),
            parameters,
            policy,
            false,
            true,
            |start, end| {
                self.subcurve_between_exact_with_policy(start, end, policy)
                    .map(|result| result.map(BezierSubcurve2::Rational))
            },
            |parameter| BezierAlgebraicEndpointImage2::rational(self, parameter, policy),
            BezierSubcurve2::Rational(self.clone()),
        )
    }
}

/// Insert and order cuts, optionally promoting witnessed points and
/// refining comparisons. Reject cuts outside the supplied range. Check
/// scalar denominators after endpoint queries, materialize rational pairs
/// and retain the source chart at other cuts. Missing required evidence
/// leaves the split unresolved.
fn split_curve_at_parameters<F, G>(
    range: &BezierParameterRange2,
    parameters: &[BezierParameter2],
    policy: &CurveContext,
    refine_ordering: bool,
    promote_exact_points: bool,
    mut materialize: F,
    mut endpoint_image: G,
    source_curve: BezierSubcurve2,
) -> CurveResult<Classification<BezierSplitMaterialization2>>
where
    F: FnMut(&Real, &Real) -> CurveResult<Classification<BezierSubcurve2>>,
    G: FnMut(
        &BezierAlgebraicParameter2,
    ) -> CurveResult<Classification<BezierAlgebraicEndpointImage2>>,
{
    decided!(decided_after_work(()), Ok);
    let mut boundaries = decided!(crate::storage::workspace(2), Ok);
    boundaries.extend([range.start().clone(), range.end().clone()]);
    for parameter in parameters {
        decided!(parameter.known_interval_with_policy(policy)?, Ok);
        let parameter = if promote_exact_points {
            decided!(
                parameter
                    .clone()
                    .promote_represented_exact_point_with_policy(policy)?,
                Ok
            )
        } else {
            parameter.clone()
        };
        decided!(
            push_boundary(&mut boundaries, parameter, policy, refine_ordering)?,
            Ok
        );
    }
    match sort_boundaries(&mut boundaries, policy, refine_ordering)? {
        Classification::Decided(()) => {}
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    }

    for (actual, expected) in [
        (boundaries.first().unwrap(), range.start()),
        (boundaries.last().unwrap(), range.end()),
    ] {
        match compare_boundary_parameters(actual, expected, policy, refine_ordering)? {
            Classification::Decided(Ordering::Equal) => {}
            Classification::Decided(_) => return Err(CurveError::InvalidBezierParameter),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
    }

    let mut endpoint_images = decided!(crate::storage::workspace(boundaries.len()), Ok);
    for boundary in &boundaries {
        match crate::policy::classify_result_with_work(|| {
            endpoint_image_for(boundary, &mut endpoint_image)
        })? {
            Classification::Decided(image) => endpoint_images.push(image),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
    }
    // Ordering and endpoint images may publish scalar witnesses shared by
    // retained parameter clones. A pole cannot become a finite split endpoint
    // merely because its scalar view became available, nor can cloning undo
    // that evidence. Check every scalar boundary before materializing fragments.
    for parameter in boundaries.iter().filter_map(BezierParameter2::scalar) {
        let regular = match &source_curve {
            BezierSubcurve2::Quadratic(_) | BezierSubcurve2::Cubic(_) => true,
            BezierSubcurve2::RationalQuadratic(curve) => {
                is_zero(&curve.denominator_at(parameter), policy) == Some(false)
            }
            BezierSubcurve2::Rational(curve)
                if in_closed_unit_interval(parameter, policy) == Some(true)
                    && matches!(
                        curve.control_weight_sign(),
                        Classification::Decided(RealSign::Positive | RealSign::Negative)
                    ) =>
            {
                true
            }
            BezierSubcurve2::Rational(curve) => {
                is_zero(
                    &Real::eval_poly(&curve.homogeneous_power_basis()?.weight, parameter),
                    policy,
                ) == Some(false)
            }
        };
        decided!(decided_after_work(()), Ok);
        if !regular {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        }
    }
    let mut fragments = decided!(crate::storage::workspace(boundaries.len() - 1), Ok);
    for (pair, image_pair) in boundaries.windows(2).zip(endpoint_images.windows(2)) {
        let start = pair[0].clone();
        let end = pair[1].clone();
        // Rational cuts materialize compactly. An irrational cut would give
        // the piece nested-surd controls, so the piece keeps its unchanged
        // source chart instead: later incidence then works on the source's
        // own exact data and compares parameters in their fields.
        match (start.scalar(), end.scalar()) {
            (Some(start_exact), Some(end_exact))
                if start_exact.exact_rational_ref().is_some()
                    && end_exact.exact_rational_ref().is_some() =>
            {
                let curve = decided!(
                    crate::policy::classify_result_with_work(|| materialize(
                        start_exact,
                        end_exact
                    ))?,
                    Ok
                );
                fragments.push(BezierSplitFragment2::Materialized { start, end, curve });
            }
            _ => {
                // The constructor already admitted every image. Materialized
                // records own both images and lazy ones retain their source.
                // Splitting must not force the lazy projections.
                fragments.push(BezierSplitFragment2::RetainedBezier {
                    reversed: false,
                    start,
                    end,
                    source_curve: source_curve.clone(),
                    start_image: image_pair[0].clone(),
                    end_image: image_pair[1].clone(),
                });
            }
        }
    }

    Ok(decided_after_work(
        BezierSplitMaterialization2::from_generated_fragments(fragments),
    ))
}

/// Request a selected endpoint image only for algebraic cuts. A direct
/// real needs no image. Preserve callback uncertainty and errors.
fn endpoint_image_for<G>(
    parameter: &BezierParameter2,
    endpoint_image: &mut G,
) -> CurveResult<Classification<Option<BezierAlgebraicEndpointImage2>>>
where
    G: FnMut(
        &BezierAlgebraicParameter2,
    ) -> CurveResult<Classification<BezierAlgebraicEndpointImage2>>,
{
    match parameter {
        BezierParameter2::Exact(_) => Ok(Classification::Decided(None)),
        BezierParameter2::Algebraic(parameter) => {
            endpoint_image(parameter).map(|image| image.map(Some))
        }
    }
}

/// Keep the first proved representative. An ordinary comparison decline
/// leaves the candidate for sorting. A resource refusal stops before insertion.
fn push_boundary(
    boundaries: &mut Vec<BezierParameter2>,
    candidate: BezierParameter2,
    policy: &CurveContext,
    refine_ordering: bool,
) -> CurveResult<Classification<()>> {
    for existing in boundaries.iter() {
        let order = compare_boundary_parameters(&candidate, existing, policy, refine_ordering)?;
        if decided!(optional_predicate(order), Ok) == Some(Ordering::Equal) {
            return Ok(Classification::Decided(()));
        }
    }
    Ok(crate::policy::classification_after_work(
        crate::storage::push(boundaries, candidate),
    ))
}

/// Insertion-sort cuts in increasing order without moving equal cuts
/// past each other. An error or undecided order can leave a sorted prefix.
fn sort_boundaries(
    boundaries: &mut [BezierParameter2],
    policy: &CurveContext,
    refine_ordering: bool,
) -> CurveResult<Classification<()>> {
    for index in 1..boundaries.len() {
        let mut cursor = index;
        while cursor > 0 {
            match compare_boundary_parameters(
                &boundaries[cursor],
                &boundaries[cursor - 1],
                policy,
                refine_ordering,
            )? {
                Classification::Decided(Ordering::Less) => {
                    boundaries.swap(cursor, cursor - 1);
                    cursor -= 1;
                }
                Classification::Decided(Ordering::Equal | Ordering::Greater) => break,
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
        }
    }
    Ok(Classification::Decided(()))
}

/// Use the selected ordering mode, permitting refinement only when
/// requested. Either path may leave overlapping intervals unresolved.
fn compare_boundary_parameters(
    first: &BezierParameter2,
    second: &BezierParameter2,
    policy: &CurveContext,
    refine_ordering: bool,
) -> CurveResult<Classification<Ordering>> {
    if refine_ordering {
        first.cmp_by_refinement_with_policy(second, policy)
    } else {
        first.cmp_by_interval_with_policy(second, policy)
    }
}

/// Check the two unit memberships and the nondecreasing order in one
/// strict pass. Report a proved exterior cut first. A descent invalidates
/// the range even if membership remains uncertain. Only unresolved checks
/// may use a permitted terminal. Keep the order for the split itself.
pub(crate) fn unit_range_order(
    start: &Real,
    end: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<Ordering>> {
    /// Independent predicates required to restrict the unit chart.
    #[derive(Clone, Copy)]
    enum Check<'a> {
        /// The indicated cut lies in the closed unit interval.
        Membership(
            /// Original represented cut, without rounding or projection.
            &'a Real,
        ),
        /// The end is at or after the start.
        Order,
    }
    let mut order = None;
    let valid = crate::classify::all_required_results(
        [
            Check::Membership(start),
            Check::Membership(end),
            Check::Order,
        ],
        policy,
        |check, context| match check {
            Check::Membership(cut) => {
                Ok::<_, CurveError>(in_closed_unit_interval(cut, context).map_or(
                    Classification::Uncertain(UncertaintyReason::Ordering),
                    Classification::Decided,
                ))
            }
            Check::Order => Ok(ordered_range(start, end, context)?.map(|proved| {
                order = Some(proved);
                true
            })),
        },
    )?;
    if !decided!(valid, Ok) {
        return Err(CurveError::InvalidBezierParameter);
    }
    Ok(Classification::Decided(
        order.expect("a valid unit range includes its order"),
    ))
}

/// Accept nondecreasing affine cuts, including equality. Reject descent
/// as an invalid range and retain an undecided order as a blocker.
fn ordered_range(
    start: &Real,
    end: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<Ordering>> {
    crate::policy::classify_result_with_work(|| match compare_reals(start, end, policy) {
        Some(Ordering::Greater) => Err(CurveError::InvalidBezierRange),
        Some(order) => Ok(Classification::Decided(order)),
        None => Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
    })
}

#[cfg(test)]
/// Check exact line provenance through subdivision, reversal and another offset.
mod line_split_provenance_tests {
    use super::*;

    /// A materialized fragment must propagate a refused control row even
    /// when the entire interval is retained. Retry on the same source.
    #[test]
    fn materialized_reversal_preserves_refusal() {
        let source = crate::test_support::weighted_cubic();
        let fragment = BezierSplitFragment2::Materialized {
            curve: BezierSubcurve2::Rational(source.clone()),
            start: BezierParameter2::Exact(Real::zero()),
            end: BezierParameter2::Exact(Real::one()),
        };
        let reverse = || fragment.reversed();
        assert_eq!(
            crate::storage::refuse_workspace_for::<crate::HomogeneousControl2, _>(4, reverse)
                .unwrap_err(),
            CurveError::StorageUnavailable
        );
        let image = reverse().unwrap();
        let BezierSplitFragment2::Materialized {
            curve: BezierSubcurve2::Rational(reversed),
            ..
        } = &image
        else {
            panic!("a reversed rational span")
        };
        assert_eq!(reversed.start(), source.end());
        assert_eq!(reversed.source_parameter_range().start(), &Real::one());
        assert_eq!(image.reversed().unwrap(), fragment);
    }

    /// Verify contact ownership, endpoint incidence and directed tangent
    /// agreement on each split piece and its reversal.
    #[test]
    fn affine_line_splits_keep_endpoint_contacts_and_their_direction() {
        use crate::bezier::BezierParallelLineTangentContact2;
        let policy = CurveContext::STRICT;
        let half = r!(1 / 2);
        let start = Point2::from_values(0, 0);
        let end = Point2::from_values(1, 0);
        let first = QuadraticBezier2::new(
            start.clone(),
            Point2::new(half.clone(), Real::zero()),
            Point2::from_values(1, 1),
        )
        .parallel_left(Real::zero())
        .unwrap();
        let last = QuadraticBezier2::new(
            Point2::from_values(0, 1),
            Point2::new(half, Real::zero()),
            end.clone(),
        )
        .parallel_left(Real::zero())
        .unwrap();
        let line = crate::LineSeg2::try_new(start, end).unwrap();
        let contacts = [
            BezierParallelLineTangentContact2::new(
                first,
                Real::zero(),
                BezierEndpoint::Start,
                false,
            ),
            BezierParallelLineTangentContact2::new(last, Real::one(), BezierEndpoint::End, false),
        ];
        let promote = || QuadraticBezier2::from_line_and_contacts(line.clone(), contacts.clone());
        for result in [
            crate::storage::interrupt_owner::<[BezierParallelLineTangentContact2], _>(
                0, None, promote,
            ),
            crate::bezier::refuse_line_image(0, promote),
        ] {
            assert_eq!(result, Err(CurveError::StorageUnavailable));
        }
        let curve = promote().unwrap();
        assert_eq!(curve.retained_parallel_line_tangent_contacts(), &contacts);
        let split = || curve.split_at_exact(r!(1 / 2));
        for skip in 0..2 {
            for result in [
                crate::storage::interrupt_workspace_for::<BezierParallelLineTangentContact2, _>(
                    1, skip, None, split,
                ),
                crate::storage::interrupt_owner::<[BezierParallelLineTangentContact2], _>(
                    skip, None, split,
                ),
                crate::bezier::refuse_line_image(skip, split),
            ] {
                assert_eq!(result, Err(CurveError::StorageUnavailable));
            }
        }
        assert_eq!(curve.retained_parallel_line_tangent_contacts(), &contacts);
        for (cut, counts) in [
            (r!(1 / 2), [1, 1]),
            (Real::zero(), [0, 2]),
            (Real::one(), [2, 0]),
            (
                (Real::one() / Real::from(3).sqrt().unwrap()).unwrap(),
                [1, 1],
            ),
            (-Real::from(2).sqrt().unwrap(), [1, 1]),
            (Real::from(2).sqrt().unwrap(), [1, 1]),
        ] {
            let (left, right) = curve.split_at_exact(cut).unwrap();
            for (part, count) in [(left, counts[0]), (right, counts[1])] {
                for image in [
                    part.clone(),
                    part.reversed_with_retained_provenance().unwrap(),
                ] {
                    assert_eq!(image.retained_parallel_line_tangent_contacts().len(), count);
                    for contact in image.retained_parallel_line_tangent_contacts() {
                        let endpoint = match contact.line_endpoint() {
                            BezierEndpoint::Start => image.start(),
                            BezierEndpoint::End => image.end(),
                        };
                        assert_eq!(
                            &contact.parallel().point_at(contact.parameter()).unwrap(),
                            endpoint
                        );
                        let Classification::Decided((tx, ty)) = contact
                            .parallel()
                            .source_tangent_at(contact.parameter(), &policy)
                            .unwrap()
                        else {
                            panic!("an exact parabola endpoint tangent");
                        };
                        let (dx, dy) = image
                            .retained_exact_line_image()
                            .unwrap()
                            .directed_support_delta();
                        assert_eq!(
                            crate::classify::real_sign(
                                &Real::diff_of_products(&dx, &ty, &dy, &tx),
                                &policy
                            ),
                            Some(hyperreal::RealSign::Zero)
                        );
                        assert_eq!(
                            crate::classify::real_sign(&(dx * tx + dy * ty), &policy),
                            Some(if contact.parallel_fragment_reversed() {
                                hyperreal::RealSign::Negative
                            } else {
                                hyperreal::RealSign::Positive
                            })
                        );
                    }
                }
            }
        }
    }

    /// Check signed traversal and repeated offsets on both sides of each cut.
    /// A collapsed piece must drop its directed line image.
    #[test]
    fn affine_line_splits_keep_support_offset_and_traversal() {
        let policy = CurveContext::STRICT;
        let half = r!(1 / 2);
        let step = r!(1 / 8);
        let root = Real::from(2).sqrt().unwrap();
        let center = Point2::new(root.clone(), Real::from(3).sqrt().unwrap());
        let source = crate::LineSeg2::try_new(
            center.clone(),
            center.translated(Real::from(5), Real::from(-3)),
        )
        .unwrap();
        let offset = source.offset_left(half.clone()).unwrap();
        let other = source.offset_left(-half.clone()).unwrap();
        let curve = QuadraticBezier2::from_line_segment(offset.clone()).unwrap();
        for (cut_index, t) in [
            Real::zero(),
            Real::one(),
            (Real::one() / Real::from(3).sqrt().unwrap()).unwrap(),
            -root.clone(),
            root,
        ]
        .into_iter()
        .enumerate()
        {
            let attempt = crate::evaluate_with_budget(
                policy.predicate_policy(),
                crate::WorkBudget {
                    refinements: 4096,
                    promotions: 128,
                },
                || curve.split_at_exact(t.clone()),
            );
            let (left, right) = attempt.result.unwrap().certified().unwrap().unwrap();
            let cut = offset.point_at(t.clone()).unwrap();
            for (part_index, (part, scale, start, end)) in [
                (left, t.clone(), offset.start().clone(), cut.clone()),
                (right, Real::one() - &t, cut, offset.end().clone()),
            ]
            .into_iter()
            .enumerate()
            {
                assert_eq!(
                    CurvePoint2::from(part.start().clone()).same_point(&start.into(), &policy),
                    Classification::Decided(true)
                );
                assert_eq!(
                    CurvePoint2::from(part.end().clone()).same_point(&end.into(), &policy),
                    Classification::Decided(true)
                );
                if scale == Real::zero() {
                    assert!(part.retained_exact_line_image().is_none());
                    continue;
                }
                let image = part
                    .retained_exact_line_image()
                    .expect("a noncollapsed line image");
                assert!(
                    image.shares_support_line(&offset),
                    "cut={cut_index} part={part_index} retained={} scale_sign={:?}",
                    image.has_retained_support(),
                    scale.structural_facts().sign
                );
                assert_eq!(
                    image.retained_offset_relation(&other, &policy),
                    Some(crate::segment::RetainedLineRelation2::ParallelDistinct)
                );
                let sign = crate::classify::real_sign(&scale, &policy).unwrap();
                let (dx, dy) = image.directed_support_delta();
                assert_eq!(
                    crate::classify::real_sign(&(Real::from(5) * dx - Real::from(3) * dy), &policy),
                    Some(sign)
                );
                let repeated = image.offset_left(step.clone()).unwrap();
                let expected_distance = if sign == hyperreal::RealSign::Positive {
                    &half + &step
                } else {
                    &half - &step
                };
                let expected = source.offset_left(expected_distance).unwrap();
                assert_eq!(
                    repeated.retained_offset_relation(&expected, &policy),
                    Some(crate::segment::RetainedLineRelation2::Coincident)
                );
            }
        }
    }
}

#[cfg(test)]
/// Exercise conic subdivision at projective controls and exterior singularities.
mod finite_conic_split_regression {
    use super::*;

    /// Construct an exact fractional control or cut with a nonzero denominator.
    fn q(n: i32, d: i32) -> Real {
        (Real::from(n) / Real::from(d)).unwrap()
    }

    use crate::test_support::{decided, decided_ok};

    /// Split at two thirds where the denominator stays positive but an
    /// intermediate weight vanishes. Require finite homogeneous children.
    #[test]
    fn finite_conic_split_retains_zero_intermediate_homogeneous_weight() {
        // D(t)=1-3t+3t²=1/4+3(t-1/2)² is positive everywhere.
        // At t=2/3, the first split has weights [1,0,1/3], and its
        // middle homogeneous numerator is (-1/3,-1/3), not an affine point.
        let expected = CurvePoint2::from(Point2::new(Real::from(2), q(-2, 3)));
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for scale in [-1, 1] {
                let conic = RationalQuadraticBezier2::try_new(
                    Point2::from_values(0, 0),
                    Point2::from_values(1, 1),
                    Point2::from_values(2, 0),
                    scale.into(),
                    q(-scale, 2),
                    scale.into(),
                )
                .unwrap();
                let (native_left, native_right) =
                    decided_ok(conic.split_at_exact_native(q(2, 3), &policy));
                assert!(
                    matches!(&native_left, BezierSubcurve2::Rational(curve) if curve.affine_control_points().unwrap().is_none())
                );
                assert!(matches!(
                    native_right,
                    BezierSubcurve2::RationalQuadratic(_)
                ));
                for (general, source) in [
                    (
                        true,
                        crate::Curve2::try_from(RationalBezier2::try_from(&conic).unwrap())
                            .unwrap(),
                    ),
                    (false, crate::Curve2::try_from(conic.clone()).unwrap()),
                ] {
                    for reversed in [false, true] {
                        let source = if reversed {
                            source.reversed_with_policy(&policy).unwrap().value
                        } else {
                            source.clone()
                        };
                        let cut = if reversed { q(1, 3) } else { q(2, 3) };
                        let Ok(split) = source.split_at_with_policy(cut.clone().into(), &policy)
                        else {
                            panic!(
                                "finite conic cut failed: general={general}, reversed={reversed}, scale={scale}"
                            );
                        };
                        let (left, right) = split.value;
                        for point in [left.end(), right.start()] {
                            assert!(matches!(
                                point.coincides_with_with_policy(&expected, &policy).value,
                                Classification::Decided(true)
                            ));
                        }
                        assert!(
                            crate::CurvePath2::try_new_with_policy(
                                vec![left.clone(), right.clone()],
                                &policy
                            )
                            .is_ok()
                        );
                        for part in [&left, &right] {
                            assert!(
                                part.split_at_with_policy(q(1, 2).into(), &policy).is_ok(),
                                "the exact result must admit a subsequent cut"
                            );
                        }
                        for n in 0..=4 {
                            let local = q(n, 4);
                            for (part, original) in [
                                (&left, &local * &cut),
                                (&right, &cut + &local * (Real::one() - &cut)),
                            ] {
                                let actual = part
                                    .point_at_with_policy(&local.clone().into(), &policy)
                                    .unwrap()
                                    .value;
                                let expected = source
                                    .point_at_with_policy(&original.into(), &policy)
                                    .unwrap()
                                    .value;
                                assert!(matches!(
                                    actual.coincides_with_with_policy(&expected, &policy).value,
                                    Classification::Decided(true)
                                ));
                            }
                        }
                    }
                }
                let materialized = decided(
                    conic
                        .split_at_parameters(&[BezierParameter2::Exact(q(2, 3))], &policy)
                        .unwrap(),
                );
                assert!(
                    materialized.fragments().iter().all(|fragment| matches!(
                        fragment,
                        BezierSplitFragment2::Materialized { .. }
                    ))
                );
                assert_eq!(materialized.fragments().len(), 2);
            }
        }
    }

    /// Check that an exterior cut with a zero middle weight keeps circular
    /// support and the associated tangent evidence.
    #[test]
    fn conic_homogeneous_cuts_retain_circle_and_tangent_evidence() {
        let start = Point2::new(q(-3, 5), q(4, 5));
        let end = Point2::new(q(-3, 5), q(-4, 5));
        let arc = crate::CircularArc2::try_from_center(
            start.clone(),
            end.clone(),
            Point2::from_values(0, 0),
            false,
        )
        .unwrap();
        let (implicit, mut circle) = crate::arc_bezier::circular_conic_provenance(&arc).unwrap();
        triomphe::Arc::make_mut(&mut circle).tangent_contacts =
            Some(crate::test_support::decided(crate::storage::share_slice([
                crate::rational_bezier::RationalQuadraticCircleTangentContact2::Line {
                    line: LineSeg2::try_new(start.clone(), Point2::new(q(-7, 5), q(1, 5))).unwrap(),
                    point: start.clone(),
                },
            ])));
        let conic = RationalQuadraticBezier2::try_unit_end_weights(
            start,
            Point2::new(q(-5, 3), Real::zero()),
            end,
            q(3, 5),
        )
        .unwrap()
        .with_retained_conic_provenance(Some(implicit.clone()), Some(circle.clone()));
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            // D(t)=1-4t/5+4t²/5 > 0 everywhere. The exterior cut creates
            // a zero middle weight without a pole or a change of support.
            let (left, right) = decided_ok(conic.split_at_exact_native(q(5, 2), &policy));
            assert!(
                matches!(&left, BezierSubcurve2::Rational(curve) if curve.affine_control_points().unwrap().is_none())
            );
            for part in [
                left.clone(),
                right,
                decided(
                    left.subcurve_between_exact(&q(1, 4), &q(3, 4), &policy)
                        .unwrap(),
                ),
                left.reversed().unwrap(),
            ] {
                let rational = RationalBezier2::try_from_subcurve(&part).unwrap();
                assert!(
                    rational
                        .retained_implicit_quadratic_conic()
                        .is_some_and(|value| triomphe::Arc::ptr_eq(value, &implicit))
                );
                assert!(
                    rational
                        .retained_circular_conic()
                        .is_some_and(|value| triomphe::Arc::ptr_eq(value, &circle))
                );
                assert!(matches!(
                    rational.denominator_sign(&crate::CurveParameterRange2::unit()),
                    Classification::Decided(RealSign::Positive)
                ));
            }
        }
    }

    /// A double pole at two prevents extending a unit weight certificate
    /// through the singularity during exterior subdivision.
    #[test]
    fn conic_exterior_cuts_do_not_export_unit_weight_signs_across_poles() {
        let conic = RationalQuadraticBezier2::try_new(
            Point2::from_values(0, 0),
            Point2::from_values(1, 1),
            Point2::from_values(2, 0),
            4.into(),
            2.into(),
            1.into(),
        )
        .unwrap();
        // D(t)=(t-2)²: the positive authored weights prove only the unit domain.
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            assert!(matches!(
                conic.split_at_exact_with_policy(2.into(), &policy).unwrap(),
                Classification::Uncertain(UncertaintyReason::Boundary)
            ));
            let (left, _) = decided_ok(conic.split_at_exact_native(3.into(), &policy));
            let rational = RationalBezier2::try_from_subcurve(&left).unwrap();
            assert!(matches!(
                rational.denominator_sign(&crate::CurveParameterRange2::unit()),
                Classification::Uncertain(UncertaintyReason::Boundary)
            ));
        }
    }
}

#[cfg(test)]
mod work_tests;

#[cfg(test)]
#[path = "polynomial_fragment_tests.rs"]
mod polynomial_fragment_tests;
