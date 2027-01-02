//! Certified staged offsets for polynomial and rational Bezier curves.
//!
//! General parallels remain retained analytic expressions because they are not
//! generally finite rational Beziers. Exact source and offset cusps are isolated before
//! construction. Line images and Pythagorean hodographs materialize exactly;
//! other regular spans use Blend2D degree reduction and Levien-style tangent
//! cubics only as candidates, with a conservative same-parameter/Hausdorff
//! verifier controlling acceptance. Connected smooth paths and `CurveRegion2`
//! expose this lane while keeping corner joins and weaker chord fallback
//! explicit in their evidence.
//!
//! Candidate construction follows Raph Levien's parallel-curve and path-
//! simplification analyses and Blend2D's exact same-parameter degree-reduction
//! identities. Hypercurve deliberately replaces their sampling/error heuristics
//! with exact-scalar interval certification at the acceptance boundary.

mod affine_form;
mod algebraic_chord;
mod approximation;
mod bivariate_replay;
#[cfg(test)]
mod budget_tests;
mod cusp_overlap;
mod cusp_semicircle;
mod dense_sign;
mod fiber_sign;
mod multivariate_sign;
mod parallel;
mod parallel_components;
mod parallel_construction;
mod parallel_pair_sets;
#[path = "curve_parameter_component.rs"]
mod parameter_component;
mod polynomial_field;
mod rational_form;
pub(crate) use polynomial_field::*;
mod recursive_field;
mod recursive_identity;
use recursive_field::foreign_embedding_projective_point;
#[cfg(test)]
use recursive_field::recursive_field_retained_parameter_value;
#[cfg(test)]
mod projective_gauge_tests;
mod recursive_quadratic;
mod represented;
mod selected_dense;
mod selected_fiber;
pub(crate) use selected_fiber::with_admitted_fibers;
mod similarity_point;
pub(crate) use similarity_point::BezierSimilarityPoint2;

pub(crate) use affine_form::*;
/// A radial bound or a midpoint fit alone cannot certify an offset. The verifier
/// bounds separation at matching parameters, with separate checks for topology.
///
pub use approximation::*;
pub(crate) use bivariate_replay::*;
pub(crate) use cusp_overlap::overlap_parameter_is_in_range;
use cusp_overlap::*;
#[cfg(feature = "svg")]
pub(crate) use cusp_semicircle::{
    CircleChordNormalDefinition2, CircleParallelNormalDefinition2, CircleParameterDefinition2,
};
pub(crate) use fiber_sign::*;
use multivariate_sign::*;
pub(crate) use parallel_components::*;
/// A regular span can still have a nonrational parallel. The hodograph construction
/// needs a polynomial speed witness in addition to regularity.
///
pub use parallel_construction::*;
pub(crate) use parallel_pair_sets::*;
use parameter_component::{
    ComponentParameterChart2, ComponentParameterInterval2, retain_component_charts,
    retain_finite_parallel_components,
};
pub(crate) use parameter_component::{CurveParameterComponent2, CurveParameterComponentSelection2};
pub(crate) use rational_form::*;
pub(crate) use recursive_quadratic::*;
use represented::*;
use selected_dense::*;

use crate::CurvePointData2;
use crate::classify::product_sign;
use crate::policy::{optional_coordinate_proof, polynomial_proof};
use crate::storage::{coefficient_storage, shared_events};
use hypersolve::RealInterval;
use hypersolve::algebraic_fiber::isolate_bivariate_fiber_roots_at_algebraic_parameter_complete;
use hypersolve::bivariate_arithmetic::{
    bivariate_add, bivariate_multiply, bivariate_multiply_first_parameter,
    bivariate_on_parameter_lift_cleared, bivariate_outer_product, bivariate_parameter_difference,
    bivariate_scale, bivariate_scaled_difference, bivariate_specialize_first,
    bivariate_specialize_second, bivariate_substitute_second_equal_affine_first,
    bivariate_substitute_second_equal_first, bivariate_substitute_second_equal_one_minus_first,
    bivariate_subtract, bivariate_swap_parameters, polynomial_add, polynomial_multiply,
    polynomial_power, polynomial_scale, polynomial_subtract, try_bivariate_multiply,
};
use hypersolve::bivariate_arithmetic::{
    bivariate_complement_second_parameter, bivariate_first_active_degree,
    bivariate_parameter_derivative, bivariate_second_parameter_coefficient,
    bivariate_storage_bidegree_sum, bivariate_tensor_product,
    deflate_bivariate_parameter_diagonal_exact, polynomial_derivative,
    polynomial_quotient_derivative_numerator, polynomial_trim_structural_zeros,
};
use hypersolve::bivariate_arithmetic::{
    divide_bivariate_system_component, parameter_component_union_support,
    proper_parameter_component_split,
};
use hypersolve::bivariate_components::{
    extract_bivariate_axis_components, extract_bivariate_system_components,
    merge_parameter_component_support, parameter_component_bivariate_polynomial_system_complete,
    rational_parameter_component_support,
};
use hypersolve::curve_resultant::{
    linear_parameter_lifts_bivariate_polynomial_system_complete,
    resultant_bivariate_polynomial_system_complete,
};
#[cfg(test)]
use hypersolve::exact_factor::bivariate_bilinear_factor_from_roots;
use hypersolve::exact_factor::{
    bivariate_add_scaled_assign, bivariate_evaluate_exact, bivariate_exact_nonzero_metadata,
    bivariate_exact_square_root, bivariate_linear_root_resultant,
    bivariate_quadratic_constraint_resultant, bivariate_trim_exact,
    cubic_specialization_rejects_repeated_factor,
};
use hypersolve::radical_expression::{SquareRootExpression, TwoSquareRootExpression};
use hypersolve::real_interval::{
    rational_interval_bernstein_strict_sign, strict_signs_are_opposite,
};
use hypersolve::recursive_quadratic_field::*;
use hypersolve::represented_root::{
    DenseIntervalOptions, QuarterTurns, dense_image_interval, dense_polynomial_interval,
    dense_polynomial_tuple_sign, dense_polynomial_tuple_sign_owned,
    dense_positive_square_root_interval, dense_positive_square_root_sum_sign,
    dense_strict_interval_sign, dense_two_positive_square_root_interval,
    dense_two_positive_square_root_sum_sign, positive_root_sum_sign_from_components,
    refine_source_bounds, represented_affine_coordinate, represented_affine_relation,
    represented_dense_value_refined, represented_order, represented_order_to_real,
    represented_policy_sign, represented_projective_line_intersection, represented_quarter_turns,
    represented_ratio, represented_tensor_coordinates, represented_tensor_nested_ratio,
    represented_tensor_ratio, represented_univariate_coordinate, represented_vector_dot_cross,
    same_positive_root_sheet_signs,
};
use hypersolve::tensor_support::{
    bivariate_dense_tensor, bivariate_tensor_with_output_axis,
    dense_reduce_selected_tuple_relations, dense_tensor_with_output_axis,
};
use hypersolve::tensor_support::{
    dense_last_axis_coefficient, dense_last_axis_derivative, dense_reduce_selected_root_relations,
    dense_specialize_last_axis,
};
use hypersolve::trivariate_arithmetic::{
    MAX_TRIVARIATE_EXACT_FACTOR_COEFFICIENTS, MAX_TRIVARIATE_EXACT_FACTOR_SPLITS,
    trivariate_axis_bivariate_coefficients, trivariate_axis_content,
    trivariate_divide_axis_content, trivariate_divide_linear_axis_factor,
    trivariate_from_axis_bivariate_coefficients, trivariate_from_bivariate_axes,
    trivariate_linear_axis_coefficients, trivariate_normalize_and_divide_linear_axis_factor,
    trivariate_quadratic_axis_factorizations, trivariate_rational_multi_affine_axis_factorizations,
    trivariate_reduce_axis_mod_defining, trivariate_restrict_to_box_bounds,
    trivariate_specialize_axis_bivariate, trivariate_substitute_affine_axis,
    trivariate_substitute_product_axis, trivariate_substitute_sum_axis,
    zero_trivariate_coefficients,
};
use std::borrow::Cow;
use std::ops::ControlFlow;
use std::sync::{Arc, Mutex, OnceLock, Weak};

use crate::bezier_algebraic_image::RationalBezierAlgebraicPointPredicate2;
use crate::bezier_algebraic_image::{
    certified_parameter_representation, parameter_representation,
    rational_point_image_from_power_basis, rational_tangent_image_from_power_basis,
};
use crate::bezier_parameter::{
    BezierParameterRay2, BezierParameterRefinement2, bernstein_to_power_coefficients,
    coefficients_value_interval_on_parameter_interval,
    coefficients_value_interval_on_real_interval, deep_exact_coefficients_sign_at_parameter,
    isolation_equation, power_to_bernstein_coefficients, signed_coefficients_at_parameter,
    square_free_projection, strict_coefficients_sign_on_parameter_interval,
    univariate_unit_interval_strict_bernstein_sign,
};
use crate::bezier_split::CurveParameterDomain2;
use crate::classify::{classify_oriented_line, compare_reals, in_closed_unit_interval, real_sign};
use crate::rational_bezier_general::{
    RationalBezierOverlapParameterCorrespondence2, RationalParameterImageMap2,
    ResultantParameterProjection, exact_contact_point_evidence, resultant_parameter_polynomial,
    resultant_parameter_projection,
};
use crate::{
    Aabb2, Axis2, BezierAlgebraicParameter2, BezierLineContact, BezierLineContactKind,
    BezierLineContactRelation, BezierLineCrossingDirection, BezierLineImageFitRelation,
    BezierParameter2, BezierParameterInterval, BezierParameterPolynomial, BezierParameterRange2,
    BezierParameterRayDirection2, Classification, CubicBezier2, Curve2, CurveContext,
    CurveDerivative2, CurveError, CurveGeometry2, CurveIntersectionCandidates2, CurveOperation2,
    CurveOverlapOrientation2, CurveParameter2, CurveParameterRange2, CurvePath2, CurvePoint2,
    CurveResult, ExactCurveError, ExactCurveResult, LineCircleRelation, LineSeg2, Point2,
    QuadraticBezier2, RationalBezier2, RationalBezierAlgebraicPointImage2,
    RationalBezierAlgebraicTangentImage2, RationalBezierIntersectionContacts2,
    RationalBezierIntersectionOverlap2, RationalQuadraticBezier2, Real, Similarity2,
    UncertaintyReason,
};
#[cfg(test)]
use hyperreal::Rational as HyperRational;
use hyperreal::{RealSign, ZeroKnowledge};
use hypersolve::{
    AlgebraicFiberDiagonalDeflationStatus, AlgebraicFiberPolynomialImageProjectionConfig,
    AlgebraicFiberPolynomialImageProjectionStatus, AlgebraicFiberProjectionStatus,
    AlgebraicFiberRationalReductionStatus, AlgebraicFiberRootCountStatus,
    AlgebraicFiberRootIsolationConfig, AlgebraicFiberRootIsolationStatus, PredicateCertainty,
    count_bivariate_common_fiber_roots_at_algebraic_parameter,
    count_bivariate_fiber_roots_at_algebraic_parameter,
    count_bivariate_fiber_roots_at_algebraic_parameter_closed,
    count_bivariate_fiber_roots_at_algebraic_parameter_intervals,
    deflate_bivariate_fiber_diagonal_root_at_algebraic_parameter,
    project_algebraic_fiber_polynomial_image, project_algebraic_fiber_polynomial_image_relation,
    project_bivariate_fiber_at_algebraic_parameter,
    reduce_bivariate_rational_function_at_algebraic_parameter,
};
use hypersolve::{
    AlgebraicRootMobiusTransformStatus, AlgebraicRootRepresentation, AlgebraicRootSquareRootStatus,
    DenseTensorPolynomial, IsolatedRootInterval, OrderedFieldRootIsolationConfig,
    OrderedFieldRootIsolationStatus, divide_univariate_polynomial_exact,
    greatest_common_divisor_univariate_polynomials_exact, isolate_ordered_field_polynomial_roots,
    project_selected_tensor_fiber_via_tagged_norm, square_root_algebraic_root_representation,
    transform_algebraic_root_mobius,
};
use hypersolve::{
    BivariatePolynomial, BivariatePolynomialAxisFactorStatus, BivariatePolynomialComponentStatus,
    CurveIntersectionParameterLiftMap, CurveIntersectionParameterLiftReport,
    CurveIntersectionParameterLiftStatus, CurveIntersectionResultantConfig,
    CurveIntersectionResultantStatus, CurveResultantParameter, RationalParametricCurve2,
    extract_bivariate_polynomial_system_axis_factors, resultant_bivariate_polynomial_system,
    subresultant_chain_univariate_polynomials,
};
use hypersolve::{
    TrivariateConstraintResultantStatus, TrivariateConstraintSubresultantStatus,
    TrivariatePolynomial, TrivariatePolynomialAxis,
    resultant_trivariate_polynomial_univariate_constraint,
    subresultant_trivariate_polynomial_univariate_constraint,
};

/// Exact source representation retained by an analytic Bezier parallel.
///
/// This structural view is the carrier's lossless serialization and
/// diagnostic boundary: together with the signed distance it reconstructs the
/// procedural map. A fragment retains its selected parameter range and
/// traversal separately.
#[derive(Clone, Debug, PartialEq)]
pub enum BezierParallelSource2 {
    /// Polynomial quadratic Bezier source.
    Quadratic(
        /// Retained source control net in its authored parameter.
        QuadraticBezier2,
    ),
    /// Polynomial cubic Bezier source.
    Cubic(
        /// Retained source control net in its authored parameter.
        CubicBezier2,
    ),
    /// Arbitrary-degree rational Bezier source.
    Rational(
        /// Retained source control net in its authored parameter.
        RationalBezier2,
    ),
}

impl BezierParallelSource2 {
    /// Returns whether the source parameter itself is an exact affine line
    /// coordinate. Every parallel of such a source is a translation with the
    /// same nonzero derivative, so its derivative scale is identically
    /// positive and needs no curvature/speed predicate.
    fn has_exact_affine_line_parameterization(&self) -> bool {
        match self {
            Self::Quadratic(source) => {
                if source.retained_exact_line_image().is_some() {
                    return true;
                }
                let Ok(line) = LineSeg2::try_new(source.start().clone(), source.end().clone())
                else {
                    return false;
                };
                let half =
                    (Real::one() / Real::from(2_i8)).expect("two is a nonzero exact denominator");
                Point2::coordinates_match(
                    [source.control().x(), source.control().y()],
                    line.coordinates_at(half).each_ref(),
                )
            }
            Self::Cubic(source) => {
                let Ok(line) = LineSeg2::try_new(source.start().clone(), source.end().clone())
                else {
                    return false;
                };
                let third =
                    (Real::one() / Real::from(3_i8)).expect("three is a nonzero exact denominator");
                Point2::coordinates_match(
                    [source.control1().x(), source.control1().y()],
                    line.coordinates_at(third.clone()).each_ref(),
                ) && Point2::coordinates_match(
                    [source.control2().x(), source.control2().y()],
                    line.coordinates_at(Real::from(2_i8) * third).each_ref(),
                )
            }
            Self::Rational(source) => source.exact_linear_parameterization_line().is_some(),
        }
    }

    /// Recognize reversed control order within the same source family. Rational sources
    /// compare the homogeneous triples in reverse order, so equivalent projective rescalings
    /// can miss this shortcut.
    fn is_reversal_of(&self, other: &Self) -> bool {
        match (self, other) {
            (Self::Quadratic(first), Self::Quadratic(second)) => first
                .control_points()
                .into_iter()
                .eq(second.control_points().into_iter().rev()),
            (Self::Cubic(first), Self::Cubic(second)) => first
                .control_points()
                .into_iter()
                .eq(second.control_points().into_iter().rev()),
            (Self::Rational(first), Self::Rational(second)) => first
                .homogeneous_controls()
                .iter()
                .eq(second.homogeneous_controls().iter().rev()),
            (Self::Quadratic(_) | Self::Cubic(_) | Self::Rational(_), _) => false,
        }
    }

    /// Reverse the control net for parameter 1 − t, carrying a quadratic line’s directed
    /// support through reversal. The parallel caller negates its signed distance to follow
    /// the same displaced image.
    fn reversed(&self) -> CurveResult<Self> {
        Ok(match self {
            Self::Quadratic(source) => Self::Quadratic(source.reversed_with_retained_provenance()?),
            Self::Cubic(source) => Self::Cubic(CubicBezier2::new(
                source.end().clone(),
                source.control2().clone(),
                source.control1().clone(),
                source.start().clone(),
            )),
            Self::Rational(source) => Self::Rational(source.reversed_controls()?),
        })
    }

    /// Split the source at the parameter admitted by the parallel caller. Each child has a
    /// fresh unit parameter. Both polynomial families can refuse control storage. A quadratic
    /// may also need line and contact evidence. Rational
    /// subdivision propagates its classified result or construction error.
    fn split_at_exact(
        &self,
        parameter: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<(Self, Self)>> {
        match self {
            Self::Quadratic(source) => {
                let (left, right) = source.split_at_exact(parameter.clone())?;
                Ok(Classification::Decided((
                    Self::Quadratic(left),
                    Self::Quadratic(right),
                )))
            }
            Self::Cubic(source) => {
                let (left, right) = source.split_at_exact(parameter.clone())?;
                Ok(Classification::Decided((
                    Self::Cubic(left),
                    Self::Cubic(right),
                )))
            }
            Self::Rational(source) => {
                source
                    .split_at_exact_with_policy(parameter, policy)
                    .map(|split| {
                        split.map(|(left, right)| (Self::Rational(left), Self::Rational(right)))
                    })
            }
        }
    }

    /// Pull the source back to the affine chart from start to end. The parallel caller admits
    /// an increasing unit subinterval before delegating. Preserve the rational restriction’s
    /// failure or uncertainty.
    fn subcurve_between_exact(
        &self,
        start: &Real,
        end: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        match self {
            Self::Quadratic(source) => source
                .subcurve_between_exact_with_policy(start, end, policy)
                .map(Self::Quadratic)
                .map(Classification::Decided),
            Self::Cubic(source) => source
                .subcurve_between_exact_with_policy(start, end, policy)
                .map(Self::Cubic)
                .map(Classification::Decided),
            Self::Rational(source) => source
                .subcurve_between_exact_with_policy(start, end, policy)
                .map(|subcurve| subcurve.map(Self::Rational)),
        }
    }

    /// Enclose the authored unit span. A rational source may lack a certified finite box. The
    /// parallel caller expands a decided box by the absolute displacement.
    fn certified_bounds(&self) -> Classification<Aabb2> {
        match self {
            Self::Quadratic(source) => source.certified_bounds(),
            Self::Cubic(source) => source.certified_bounds(),
            Self::Rational(source) => source.certified_bounds_classified(),
        }
    }

    /// Embed a polynomial source with unit weights at the same Bernstein degree and
    /// parameter. Preserve a quadratic’s directed line support when present. A rational
    /// source shares its existing representation.
    pub(crate) fn to_rational_bezier(&self) -> CurveResult<RationalBezier2> {
        match self {
            Self::Quadratic(source) => RationalBezier2::try_from_quadratic(source),
            Self::Cubic(source) => RationalBezier2::try_new(
                source.control_points().into_iter().cloned().collect(),
                vec![Real::one(); 4],
            ),
            Self::Rational(source) => Ok(source.clone()),
        }
    }

    /// Transport source controls through the similarity. A quadratic also transports its
    /// retained line evidence. The parallel caller handles the scale and orientation of the
    /// normal displacement.
    fn transform_similarity(&self, transform: &Similarity2) -> CurveResult<Self> {
        let transformed = match self {
            Self::Quadratic(source) => {
                Self::Quadratic(source.transform_similarity_with_retained_provenance(transform)?)
            }
            Self::Cubic(source) => {
                let points = source
                    .control_points()
                    .map(|point| transform.transform_point(point));
                Self::Cubic(CubicBezier2::new(
                    points[0].clone(),
                    points[1].clone(),
                    points[2].clone(),
                    points[3].clone(),
                ))
            }
            Self::Rational(source) => Self::Rational(source.transform_similarity(transform)?),
        };
        Ok(transformed)
    }
}

/// Immutable source and distance-independent evidence shared across offsets of this
/// parameterization.
#[derive(Debug)]
struct BezierParallelSourceData2 {
    /// Authored control net and any geometric evidence retained by its native family.
    source: BezierParallelSource2,
    /// Ascending coordinate coefficients for a polynomial source. A certified affine
    /// quadratic uses its degree-one form. Rational sources supply their own homogeneous
    /// basis.
    polynomial_power_basis: OnceLock<(Vec<Real>, Vec<Real>)>,
    /// Tangent numerator and its parameter derivative, computed on first demand.
    differential: OnceLock<BezierParallelDifferential2>,
    /// Successful exact common-factor analysis of the tangent coordinates. A stored None
    /// means the computed GCD had degree at most zero. Failed normalization leaves the slot
    /// available for retry.
    primitive_tangent: OnceLock<Option<BezierParallelPrimitiveTangent2>>,
    /// Decision from the polynomial-square and root-exclusion tests on the whole unit
    /// interval. Only a decided result is stored. Local regular charts can have different
    /// speed sheets.
    unit_ph_speed: OnceLock<Option<triomphe::Arc<BezierParameterPolynomial>>>,
}

/// One signed offset of a shared source, with distance-specific rational materialization
/// evidence.
#[derive(Debug)]
struct BezierParallelData2 {
    /// Source and hodograph evidence reused by other signed offsets.
    source: triomphe::Arc<BezierParallelSourceData2>,
    /// Signed Euclidean displacement along the unit left normal on regular source parameters.
    distance: Real,
    /// Identity of this signed offset in a circle's equation cache. A cache
    /// entry shares only this token, so the target can drop without leaving
    /// a reusable address key. Other operations need no token allocation.
    equation_key: once_cell::sync::OnceCell<triomphe::Arc<()>>,
    /// Cached result of the strict whole-unit Pythagorean-hodograph construction. A stored
    /// None declines this construction, while an unresolved attempt leaves the slot empty.
    certified_ph_offset: OnceLock<Option<triomphe::Arc<CertifiedPythagoreanHodographOffset2>>>,
}

/// Power-basis differential data. For homogeneous coordinates (X,Y,W), the source derivative
/// is H/W² on W ≠ 0. A polynomial source takes W = 1.
#[derive(Debug)]
struct BezierParallelDifferential2 {
    /// Ascending coefficients of Hₓ = X′W − XW′.
    tangent_x: Vec<Real>,
    /// Ascending coefficients of Hᵧ = Y′W − YW′.
    tangent_y: Vec<Real>,
    /// Parameter derivative of the horizontal tangent numerator.
    tangent_derivative_x: Vec<Real>,
    /// Parameter derivative of the vertical tangent numerator.
    tangent_derivative_y: Vec<Real>,
}

/// Successful exact factorization of the source hodograph. The factor sign
/// selects its normal sheet; the primitive field is shared across ranges,
/// retained point witnesses, and all offsets of this source.
#[derive(Debug)]
struct BezierParallelPrimitiveTangent2 {
    /// Nonconstant common factor removed from both tangent coordinates. Its sign at a regular
    /// interior parameter selects the oriented field.
    factor: Vec<Real>,
    /// Exact polynomial quotient of the source tangent numerator by the common factor.
    field: Arc<BezierAnalyticParallelTangentField2>,
    /// Negated quotient cached for intervals on which the common factor is negative.
    reversed_field: OnceLock<Arc<BezierAnalyticParallelTangentField2>>,
}

/// Borrowed homogeneous source coefficients for predicate and evaluation kernels.
struct BezierParallelPowerBasisRef<'a> {
    /// Horizontal coordinate numerator in increasing powers of the source parameter.
    x_numerator: &'a [Real],
    /// Vertical coordinate numerator in increasing powers of the source parameter.
    y_numerator: &'a [Real],
    /// Denominator of a rational source, including its original zero guards. None denotes a
    /// polynomial source with denominator one.
    weight: Option<&'a [Real]>,
}

/// Exact analytic parallel of a polynomial or rational Bezier curve.
///
/// A general parallel is not itself a finite rational Bezier. This compact,
/// clone-shared carrier retains
/// the exact expression `P(t) + d * left_normal(P'(t))`; fitted Beziers are
/// separate approximation products and can therefore be verified against this
/// object without confusing exact scalar coordinates with exact curve image.
/// Polynomial sources retain their native compact representation; rational
/// sources use homogeneous coordinates. The tangent numerator and its
/// derivative are built lazily and shared by every clone. A zero displacement
/// evaluates the source directly, including at a stationary parameter. Rational
/// source evaluation still requires a finite point.
#[derive(Clone)]
pub struct BezierParallel2 {
    /// Shared definition and construction evidence for this signed offset.
    data: triomphe::Arc<BezierParallelData2>,
}

carrier_traits!(BezierParallel2 { data });

/// Shared rational functions for a center and its unit normal at one selected algebraic parameter.
///
/// The frame retains the source point `P`, unit left normal `N`, and common
/// denominator as power-basis polynomials in the selected parameter. Every point
/// `P + d N` on a parallel of the shared source is then one affine combination
/// of these five vectors. Keeping the frame once avoids rebuilding the same
/// high-degree products for a cusp join's center and both endpoints. A direct
/// retained-center construction can supply the same frame without a source parallel.
#[derive(Clone, Debug)]
pub(crate) struct BezierParallelAlgebraicCuspFrame2 {
    /// Common root selection, homogeneous coordinates and any retained source evidence.
    data: triomphe::Arc<BezierParallelAlgebraicCuspFrameData2>,
}

/// Exact center/radial frame shared by the authoritative selected-circle
/// carrier. Rational one-field frames remain the compact fast path; a general
/// selected parallel normal retains its speed radical procedurally instead of
/// flattening it into a primitive element.
#[derive(Clone, Debug)]
enum BezierSelectedCircleFrame2 {
    /// Center and oriented unit normal are rational functions of one selected root.
    Rational(
        /// Shared coefficients and the parameter at which to evaluate them.
        BezierParallelAlgebraicCuspFrame2,
    ),
    /// Use the regular source tangent to orient the circle at a point on its parallel.
    ParallelNormal(
        /// Offset center locus and the parameter that selects its center and source normal.
        triomphe::Arc<BezierSelectedParallelNormalFrameData2>,
    ),
    /// The center is retained point evidence and the parameter-zero radius is
    /// the exact unit left normal of one algebraic chord.  Points in this
    /// frame remain lazy chord-normal/tangent displacements, so independent
    /// endpoint and center fields never need a primitive-element compositum.
    ChordNormal(
        /// Independent center evidence and the chord supplying the orthonormal axes.
        triomphe::Arc<BezierSelectedChordNormalFrameData2>,
    ),
    /// The circle center is one mapped point on an existing selected circle,
    /// and its parameter-zero radius is that source circle's certified radial
    /// direction at the same point.  This keeps a genuinely correlated
    /// circle-pair fillet in its existing pair field instead of constructing a
    /// primitive element for the two selected centers and contact radical.
    SelectedRadial(
        /// Mapped contact and signed divisor selecting the unit radial direction.
        triomphe::Arc<BezierSelectedRadialFrameData2>,
    ),
}

/// Places a circle at a selected parallel point. The source speed must be nonzero
/// even when the derivative of the offset locus vanishes at that parameter.
#[derive(Debug, PartialEq)]
struct BezierSelectedParallelNormalFrameData2 {
    /// Parallel evaluated for the center; its source supplies the unit left normal.
    center_support: BezierParallel2,
    /// Source parameter shared by the offset center and its normal.
    center_parameter: CurveParameter2,
    /// Retained construction policy checked before consuming this frame.
    policy: CurveContext,
}

/// A circle frame whose center and oriented reference chord can live in different fields.
#[derive(Debug, PartialEq)]
struct BezierSelectedChordNormalFrameData2 {
    /// Oriented chord whose left normal supplies the parameter-zero direction.
    anchor: BezierAlgebraicChord2,
    /// Retained point to which the chord-frame displacements are added.
    center: CurvePoint2,
    /// Retained construction policy checked before consuming this frame.
    policy: CurveContext,
}

/// Reuses an incident point and its supporting circle to define a new center and radial axis.
#[derive(Debug)]
struct BezierSelectedRadialFrameData2 {
    /// Mapped parameter carrying the new center and its incidence on the parent circle.
    center_parameter: Arc<BezierAlgebraicCuspSemicircleMappedParameterData2>,
    /// Signed source-circle radius whose quotient with the contact radial is
    /// the parameter-zero unit direction of this frame.
    normal_denominator: Real,
    /// Ultimate pre-similarity frame. One shared pointer preserves the exact
    /// authored coefficient field and replaces much larger independently
    /// rebuilt composita on transformed line/circle predicates.
    similarity_source: Option<triomphe::Arc<BezierSelectedRadialSimilaritySource2>>,
    /// Retained construction policy checked before consuming this frame.
    policy: CurveContext,
}

/// One successful formal equation system for a circle/parallel pair under the recorded policy.
/// Query range, denominator guards and regularity still require validation by the consumer.
#[derive(Debug)]
struct BezierCircleParallelSystemCacheEntry2 {
    /// Identity shared with the target, independent of the lifetime of its data.
    target: triomphe::Arc<()>,
    /// Requested curve policy of the equation builder.
    policy: CurveContext,
    /// Effective terminal permission, which can change inside a strict predicate pass.
    permits_approximate_512: bool,
    /// Pair-owned equations shared across incidence, ordering and tangent queries.
    system: triomphe::Arc<BezierRecursiveCircleTargetSystem2>,
}

/// Original radial circle retained when a similarity transports its dependent coordinate field.
#[derive(Debug)]
struct BezierSelectedRadialSimilaritySource2 {
    /// Radial frame before the chain of similarities.
    frame: triomphe::Arc<BezierSelectedRadialFrameData2>,
    /// Signed radius of the circle in that frame.
    radial_distance: Real,
    /// Traversal before reflections in the transport chain.
    clockwise: bool,
}

/// Homogeneous center and normal coordinates sharing one algebraic parameter selection.
#[derive(Debug)]
struct BezierParallelAlgebraicCuspFrameData2 {
    /// Analytic source provenance when this frame was built at a parallel
    /// cusp. A direct retained-center frame has no source parallel; all circle
    /// equations use the shared polynomial frame below in either case.
    parallel: Option<BezierParallel2>,
    /// Fixed unit normal for a direct axis-aligned retained center. This is a
    /// structural tangent certificate for adjacent round-join chords; general
    /// transformed and analytic-cusp frames leave it absent.
    cardinal_normal: Option<(i8, i8)>,
    /// Direct certified unit-normal provenance when this one-field frame was
    /// authored from a represented vector. Keeping one shared pointer avoids
    /// trying to factor that vector back out of expanded algebraic
    /// homogeneous coefficients at every endpoint query.
    represented_unit_normal: Option<triomphe::Arc<(Real, Real)>>,
    /// Original retained center image for a directly framed circle. This is a
    /// cache/provenance handle only; the polynomial frame remains authoritative.
    direct_center: Option<RationalBezierAlgebraicPointImage2>,
    /// Selected real root at which all five polynomials are evaluated.
    parameter: BezierAlgebraicParameter2,
    /// Power-basis numerator of the frame origin’s X coordinate.
    source_x_numerator: Vec<Real>,
    /// Power-basis numerator of the frame origin’s Y coordinate.
    source_y_numerator: Vec<Real>,
    /// Power-basis numerator of the oriented unit normal’s X component.
    normal_x_numerator: Vec<Real>,
    /// Power-basis numerator of the oriented unit normal’s Y component.
    normal_y_numerator: Vec<Real>,
    /// Common coordinate denominator, nonzero at the admitted root.
    denominator: Vec<Real>,
}

impl PartialEq for BezierParallelAlgebraicCuspFrame2 {
    /// Recognize shared storage or matching source, root, coefficients and normal provenance.
    /// The optional direct-center cache does not participate.
    fn eq(&self, other: &Self) -> bool {
        triomphe::Arc::ptr_eq(&self.data, &other.data)
            || (self.data.parallel == other.data.parallel
                && self.data.cardinal_normal == other.data.cardinal_normal
                && self.data.represented_unit_normal == other.data.represented_unit_normal
                && self.data.parameter == other.data.parameter
                && self.data.source_x_numerator == other.data.source_x_numerator
                && self.data.source_y_numerator == other.data.source_y_numerator
                && self.data.normal_x_numerator == other.data.normal_x_numerator
                && self.data.normal_y_numerator == other.data.normal_y_numerator
                && self.data.denominator == other.data.denominator)
    }
}

impl PartialEq for BezierSelectedCircleFrame2 {
    /// Compare like frame variants. A selected-radial frame proves a match here only
    /// through shared storage; a negative result alone cannot separate geometric circles.
    fn eq(&self, other: &Self) -> bool {
        match (self, other) {
            (Self::Rational(first), Self::Rational(second)) => first == second,
            (Self::ParallelNormal(first), Self::ParallelNormal(second)) => {
                triomphe::Arc::ptr_eq(first, second) || first == second
            }
            (Self::ChordNormal(first), Self::ChordNormal(second)) => {
                triomphe::Arc::ptr_eq(first, second) || first == second
            }
            (Self::SelectedRadial(first), Self::SelectedRadial(second)) => {
                triomphe::Arc::ptr_eq(first, second)
            }
            (
                Self::Rational(_),
                Self::ParallelNormal(_) | Self::ChordNormal(_) | Self::SelectedRadial(_),
            )
            | (
                Self::ParallelNormal(_),
                Self::Rational(_) | Self::ChordNormal(_) | Self::SelectedRadial(_),
            )
            | (
                Self::ChordNormal(_),
                Self::Rational(_) | Self::ParallelNormal(_) | Self::SelectedRadial(_),
            )
            | (
                Self::SelectedRadial(_),
                Self::Rational(_) | Self::ParallelNormal(_) | Self::ChordNormal(_),
            ) => false,
        }
    }
}

/// Selected semicircle in a retained algebraic frame, including cusp joins and fillet carriers.
///
/// For center `C`, signed radial distance `r` and unit direction `N`, the
/// diameter endpoints are `C + r N` and `C - r N`. Traversal selects the half.
/// Clones share both the definition and the pair-equation cache.
/// A change to the chart, radius or turn requires a fresh owner and
/// empty cache. Failure to reserve the frame or carrier returns a
/// storage error. The original selection remains available for retry.
#[derive(Clone, Debug)]
pub(crate) struct BezierAlgebraicCuspSemicircle2 {
    /// Shared diameter, turn and target-equation cache.
    data: triomphe::Arc<BezierAlgebraicCuspSemicircleData2>,
}

/// Oriented diameter and local frame defining one half of a circle.
#[derive(Debug)]
struct BezierAlgebraicCuspSemicircleData2 {
    /// Evidence for the center and parameter-zero unit direction.
    frame: BezierSelectedCircleFrame2,
    /// Signed displacement from the center along that direction at parameter zero.
    radial_distance: Real,
    /// Selects the clockwise half-turn when true, counterclockwise otherwise.
    clockwise: bool,
    /// A query reuses its circle/target field across incidence, parameter order
    /// and tangent replay. The shared identity token does not retain the curve.
    parallel_system_cache: Mutex<Option<BezierCircleParallelSystemCacheEntry2>>,
}

impl PartialEq for BezierAlgebraicCuspSemicircle2 {
    /// Compare definition identity or matching frame, signed radius and turn, ignoring cached systems.
    fn eq(&self, other: &Self) -> bool {
        triomphe::Arc::ptr_eq(&self.data, &other.data)
            || (self.data.frame == other.data.frame
                && self.data.radial_distance == other.data.radial_distance
                && self.data.clockwise == other.data.clockwise)
    }
}

/// Cleared polynomial relations for rational-curve contacts with a one-field semicircle.
/// Incidence generates candidates; the selected root, domain and half-plane select usable contacts.
#[derive(Debug)]
pub(crate) struct BezierAlgebraicCuspCircleRationalSystem2 {
    /// Circle incidence, equal to zero at every contact.
    pub(crate) incidence: BivariatePolynomial,
    /// Nonnegative exactly on the selected closed semicircle.
    pub(crate) selected_half_plane: BivariatePolynomial,
    /// Positive at the start diameter endpoint and negative at the end.
    pub(crate) diameter_side: BivariatePolynomial,
    /// The squared radius over the same positive squared common denominator.
    pub(crate) radius_squared_denominator: BivariatePolynomial,
    /// Signed tangent cross product after multiplication by a positive square.
    pub(crate) tangent_cross: BivariatePolynomial,
    /// Signed angular velocity `cross(Q-C,Q')` after multiplication by a
    /// positive square. Its selected-fiber roots partition every coincident
    /// circle component into regular monotone parameter cells.
    pub(crate) angular_tangent: BivariatePolynomial,
}

/// A certified rational bracket or represented witness for one semicircle
/// contact parameter.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum BezierAlgebraicCuspSemicircleParameterBracket2 {
    /// Contact has a represented parameter value.
    Exact(
        /// Value on the oriented semicircle chart.
        Real,
    ),
    /// Contact is located within a certified parameter enclosure.
    Interval(
        /// Bounds on the chart parameter; a midpoint is not an exact contact.
        BezierParameterInterval,
    ),
}

/// Shared correspondence from rational-curve visits to the selected
/// semicircle's monotone chart. Retain the actual field or recursive
/// system and any inverse witnesses needed for replay.
#[derive(Clone, Debug)]
pub(crate) struct BezierAlgebraicCuspSemicircleRationalParameterMap2 {
    /// Shared equations and replay cache for this circle and rational chart.
    data: triomphe::Arc<BezierAlgebraicCuspSemicircleRationalParameterMapData2>,
}

/// Shared exact map for a rational-curve contact whose source parameter stays
/// in the selected circle-center fiber rather than a global norm field.
#[derive(Clone, Debug)]
pub(crate) struct BezierAlgebraicCuspSemicircleSelectedFiberRationalParameterMap2 {
    /// Shared incidence evidence for all contacts in the selected center field.
    data: triomphe::Arc<BezierAlgebraicCuspSemicircleSelectedFiberRationalParameterMapData2>,
}

/// Equations evaluated at a selected center root and a rational curve parameter.
/// Keeping both selections together permits angular comparison without projecting
/// the second root to a global scalar.
#[derive(Debug)]
struct BezierAlgebraicCuspSemicircleSelectedFiberRationalParameterMapData2 {
    /// Oriented half whose start radius defines the diameter coordinate.
    semicircle: BezierAlgebraicCuspSemicircle2,
    /// Rational chart contributing the free parameter of each contact.
    curve: RationalBezier2,
    /// A singleton of the complete circle incidence, excluding overlap
    /// boundary equations and candidate-only tangent constraints.
    isolated_incidence: Option<BezierAlgebraicSelectedFiberAuthority2>,
    /// Scaled radial dot product with the start radius, decreasing along the
    /// half.
    diameter: BezierAlgebraicCuspTwoTermExpression2,
    /// Common scale for normalizing the diameter projection by the squared
    /// radius.
    radius_squared_denominator: BivariatePolynomial,
    /// Squared source speed selecting the positive normal radical of the frame.
    speed_squared: BivariatePolynomial,
    /// Circle tangent crossed with the rational tangent, under the map's
    /// common positive selected-fiber scale.
    tangent_cross: BezierAlgebraicCuspTwoTermExpression2,
    /// Circle radius crossed with the rational tangent. The circle turn sign
    /// converts this into the corresponding tangent dot product.
    angular_tangent: BezierAlgebraicCuspTwoTermExpression2,
    /// Predicate policy retained when the contact equations were constructed.
    policy: CurveContext,
    /// Projections and inverse visits shared by cuts of this pair.
    parameter_cache: BezierAlgebraicCuspSemicircleParameterCache2,
}

/// Shared local-field map for a genuinely analytic parallel contact with a
/// general selected circle. The target root is selected over the center
/// field and need not be a member of that field. On replay,
/// both source-speed radicals are replayed from the pair-owned expressions.
#[derive(Clone, Debug)]
pub(crate) struct BezierAlgebraicCuspSemicircleSelectedFiberParallelParameterMap2 {
    /// Common two-normal expressions for the selected center and parallel.
    data: triomphe::Arc<BezierAlgebraicCuspSemicircleSelectedFiberParallelParameterMapData2>,
}

/// Signed predicates for a circle meeting an analytic parallel in the selected
/// center field. Each normal uses its own positive speed root.
#[derive(Debug)]
struct BezierAlgebraicCuspSemicircleSelectedFiberParallelParameterMapData2 {
    /// Oriented circle half used for angular order and endpoint identity.
    semicircle: BezierAlgebraicCuspSemicircle2,
    /// Offset carrier whose source chart supplies the candidate parameter.
    parallel: BezierParallel2,
    /// Scaled projection of the contact radius onto the initial radius.
    diameter: BezierParallelTwoNormalExpression2,
    /// Scale converting the diameter expression to a unit radial dot product.
    radius_squared_denominator: BivariatePolynomial,
    /// Cross product sign against the source tangent before offset orientation
    /// correction.
    tangent_cross_source: BezierAlgebraicCuspTwoTermExpression2,
    /// Dot product against the source tangent before offset orientation
    /// correction.
    tangent_dot_source: BezierParallelTwoNormalExpression2,
    /// Squared speed under the selected center's normal radical.
    center_speed_squared: BivariatePolynomial,
    /// Squared speed under the parallel's source normal radical.
    candidate_speed_squared: BivariatePolynomial,
    /// Construction policy required to reuse the signed expressions.
    policy: CurveContext,
}

/// Immutable carrier pair and angular equations shared across visits. Only the
/// replay cache changes as queries refine a cut.
#[derive(Debug)]
struct BezierAlgebraicCuspSemicircleRationalParameterMapData2 {
    /// Stable exact carrier identity for comparisons against contacts replayed
    /// through a correlated retained chord.
    semicircle: BezierAlgebraicCuspSemicircle2,
    /// Source chart in which the rational contact parameters are expressed.
    curve: RationalBezier2,
    /// Frame-specific evidence for ordering and inverting angular cuts.
    system: BezierAlgebraicCuspSemicircleRationalParameterMapSystem2,
    /// Construction policy checked before reusing the map.
    policy: CurveContext,
    /// Derived values scoped to this carrier pair and its chart.
    parameter_cache: BezierAlgebraicCuspSemicircleParameterCache2,
}

/// Each fact carries its applicable key. Ordinary scalar projections keep
/// their compact Bezier parameter; inverse correspondences accept every exact
/// curve parameter without a dummy key, an extra tag, or a boxed key.
#[derive(Clone, Debug)]
enum BezierAlgebraicCuspSemicircleParameterCacheEntry2 {
    /// Scalar projection obtained without consuming the approximate terminal.
    ScalarValue {
        /// Source parameter whose angular coordinate was requested.
        parameter: BezierParameter2,
        /// Representable coordinate, or `None` when this projection yielded no
        /// scalar.
        value: Option<Real>,
    },
    /// Scalar projection whose derivation consumed the 512-bit terminal.
    Approximate512ScalarValue {
        /// Source cut in the same chart as the certified scalar cache.
        parameter: BezierParameter2,
        /// Optional result reused only by queries permitting the inherited
        /// qualification.
        value: Box<Option<Real>>,
    },
    /// Algebraic projection used to compare contacts in a represented frame.
    RepresentedDiameterCoordinate {
        /// Source cut selecting the contact radius.
        parameter: BezierParameter2,
        /// Represented diameter coordinate paired with its construction policy.
        evidence: Box<(AlgebraicRootRepresentation, CurveContext)>,
    },
    /// Enclosure from a completed stage of angular refinement.
    ParameterBracket {
        /// Source cut whose angular bracket was refined.
        parameter: BezierParameter2,
        /// Location, refinement depth and policy for resuming the enclosure.
        evidence: Box<BezierAlgebraicCuspSemicircleCachedParameterBracket2>,
    },
    /// The correspondence survives expiry of its weak source handle; the
    /// overlap can replay the certified incidence without an ownership cycle.
    RetainedCusp {
        /// Inverse image in the parameter map's own chart.
        parameter: CurveParameter2,
        /// Non-owning angular witness, upgradeable while another owner retains
        /// it.
        cusp: Weak<BezierAlgebraicCuspSemicircleMappedParameterData2>,
        /// Policy needed to replay this inverse even if the witness expires.
        policy: CurveContext,
    },
}

/// Resumable enclosure of one angular cut. A deeper bracket replaces a shallower
/// one for the same location and retained policy.
#[derive(Clone, Debug)]
struct BezierAlgebraicCuspSemicircleCachedParameterBracket2 {
    /// Distinguishes endpoint brackets from interior refinement.
    location: BezierAlgebraicCuspSemicircleContactLocation2,
    /// Number of refinement steps already applied to this bracket.
    refinement_steps: usize,
    /// Angular bounds from which the next comparison can proceed.
    bracket: BezierAlgebraicCuspSemicircleParameterBracket2,
    /// Qualification inherited when the bounds are reused.
    policy: CurveContext,
}

/// Completed projections, brackets and inverse relations shared by clones
/// of one parameter map. Lookups scan in insertion order under the mutex.
/// Keys use structural parameter equality in the map's chart. Brackets
/// also distinguish contact location and policy. Qualified entries
/// require a permitted pass and contribute to its certainty receipt.
///
/// Replacement preserves certified evidence. There is no eviction,
/// independent reset, entry limit or byte budget. Dropping the last
/// map releases the list. A weak inverse witness can expire earlier.
/// Refused list growth or boxed storage returns a storage error.
/// A work refusal before publication leaves the previous facts usable.
#[derive(Debug, Default)]
struct BezierAlgebraicCuspSemicircleParameterCache2 {
    /// Mutex protecting lookup and replacement. Access panics on poisoning.
    entries: Mutex<Vec<BezierAlgebraicCuspSemicircleParameterCacheEntry2>>,
}

/// Exact parameter-order authority behind the common rational-contact result.
///
/// Ordinary and selected-parallel-normal circles keep the compact two-axis
/// fast path.  A pair-radial fillet circle retains the two source roots and
/// the target parameter as three independent axes, replaying the authored
/// pair-contact radical instead of flattening it into a primitive element.
#[derive(Debug)]
enum BezierAlgebraicCuspSemicircleRationalParameterMapSystem2 {
    /// One selected frame root and one rational parameter suffice.
    OneField {
        /// Selected source parameter defining the circle frame.
        cusp_parameter: BezierParameter2,
        /// Joint equation for correlated contacts, bypassed for independent cuts.
        incidence: BivariatePolynomial,
        /// Signed projection in the frame's polynomial or normal representation.
        diameter: BezierAlgebraicCuspSemicircleRationalDiameter2,
        /// Common scale used to compare the projection with a unit coordinate.
        radius_squared_denominator: BivariatePolynomial,
    },
    /// A pair of retained roots selects the radial frame for a third parameter.
    SelectedRadial {
        /// Circle pair supplying the center selections and contact frame.
        pair_map: BezierAlgebraicCuspSemicirclePairParameterMap2,
        /// Sign selecting the retained solution of the pair equation.
        branch: i8,
        /// Radicand shared by the signed contact expressions.
        discriminant: TrivariatePolynomial,
        /// Scaled projection onto the selected initial radius.
        diameter: SquareRootExpression<TrivariatePolynomial>,
        /// Scale normalizing the projection on the three parameter axes.
        radius_squared_denominator: TrivariatePolynomial,
        /// Circle tangent crossed with the rational tangent on this branch.
        tangent_cross: SquareRootExpression<TrivariatePolynomial>,
        /// Radius crossed with the rational tangent, used to split changes of
        /// angular direction.
        angular_tangent: SquareRootExpression<TrivariatePolynomial>,
    },
    /// Arbitrary-depth selected-radial circle whose rational target parameter
    /// is embedded into the existing recursive quadratic tower. Rational
    /// incidence uses unit procedural speed, so singular target parameters
    /// remain valid contacts rather than becoming spurious speed roots.
    Recursive {
        /// Shared tower and target equations used to replay the selected branch.
        system: triomphe::Arc<BezierRecursiveCircleTargetSystem2>,
    },
    /// Direct homogeneous chord-pair center with two retained positive speed
    /// radicals. Its rank-independent tensor is the sole angular authority;
    /// immutable coefficients are allocation-shared by contacts.
    ChordNormalProjective {
        /// Shared homogeneous frame and target coefficients for the tensor
        /// predicates.
        system: Arc<BezierChordNormalDenseMapSystem2>,
    },
    /// Rank-independent Cartesian frame selected under STRICT.  The target
    /// curve parameter remains its own retained algebraic root; angular order
    /// is evaluated from the exact represented contact point on demand.
    Represented {
        /// Exact center and radial data used to order represented contact points.
        frame: BezierRepresentedSelectedRadialCircleFrame2,
    },
}

/// Position on the full oriented semicircle. A trim boundary can still be
/// interior to that semicircle.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum BezierAlgebraicCuspSemicircleContactLocation2 {
    /// Strictly between the two ends of the diameter in angular order.
    Interior,
    /// Initial radius at parameter zero.
    Start,
    /// Opposite radius at parameter one.
    End,
}

/// Exact finite-chord endpoint incidence retained by an owning boundary
/// construction. This says only that the named chord endpoint lies on the
/// supporting circle; it makes no tangency, selected-half, or uniqueness
/// claim, so the common quadratic kernel must still classify every root.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum BezierCertifiedFiniteChordEndpointIncidence2 {
    /// Incidence is known at the chord's first endpoint.
    Start,
    /// Incidence is known at the chord's last endpoint.
    End,
}

/// One rational parameter visit on the selected half, with point and tangent
/// evidence for splitting and classifying the contact.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct BezierAlgebraicCuspSemicircleRationalContact2 {
    /// Exact visit in the rational carrier's chart.
    pub(crate) other_parameter: CurveParameter2,
    /// Point evidence shared by both incident carriers.
    pub(crate) point: CurvePoint2,
    /// Sign of the oriented circle tangent crossed with the rational tangent.
    pub(crate) tangent_cross_sign: RealSign,
    /// Exact circle-tangent dot rational-tangent sign when the intersection
    /// kernel already evaluated the corresponding angular predicate.
    pub(crate) tangent_dot_sign: Option<RealSign>,
    /// Membership relative to the full semicircle's endpoints.
    pub(crate) location: BezierAlgebraicCuspSemicircleContactLocation2,
}

/// One exact general selected-circle/rational contact retained wholly in the
/// selected center fiber. The contact and both carrier parameters share one
/// mapped-data allocation.
#[derive(Clone, Debug)]
pub(crate) struct BezierAlgebraicCuspSemicircleSelectedFiberContact2 {
    /// Shared selected parameter, map and contact predicates.
    data: Arc<BezierAlgebraicCuspSemicircleMappedParameterData2>,
}

impl PartialEq for BezierAlgebraicCuspSemicircleSelectedFiberContact2 {
    /// Recognize the same contact allocation. Independently selected visits
    /// require a geometric comparison.
    fn eq(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.data, &other.data)
    }
}

/// One positive-length rational-circle component interval retained in the
/// selected center field. Both rational endpoints are one-word local scalars;
/// no norm polynomial or algebraic subcurve is constructed.
#[derive(Clone, Debug)]
pub(crate) struct BezierAlgebraicCuspSemicircleSelectedFiberRationalOverlap2 {
    /// Least rational chart parameter in the closed cell.
    other_start: BezierAlgebraicSelectedFiberParameter2,
    /// Greatest rational chart parameter in the closed cell.
    other_end: BezierAlgebraicSelectedFiberParameter2,
    /// Lower angular cut, paired with `other_end` for reversed orientation.
    cusp_start: BezierAlgebraicCuspSemicircleParameter2,
    /// Upper angular cut, paired with `other_start` for reversed orientation.
    cusp_end: BezierAlgebraicCuspSemicircleParameter2,
    /// Agreement of increasing chart directions on this monotone visit.
    orientation: CurveOverlapOrientation2,
    /// Selected center equations shared with the other cells of the pair.
    map: BezierAlgebraicCuspSemicircleSelectedFiberRationalParameterMap2,
}

impl PartialEq for BezierAlgebraicCuspSemicircleSelectedFiberRationalOverlap2 {
    /// Compare the stored endpoints, their angular evidence and orientation.
    /// Cache state and map allocation do not participate.
    fn eq(&self, other: &Self) -> bool {
        self.other_start == other.other_start
            && self.other_end == other.other_end
            && self.cusp_start.shares_exact_evidence(&other.cusp_start)
            && self.cusp_end.shares_exact_evidence(&other.cusp_end)
            && self.orientation == other.orientation
    }
}

/// Evidence relating a rational visit to the circle's selected frame root.
#[derive(Clone, Debug, PartialEq)]
enum BezierAlgebraicCuspSemicircleRationalCorrelation2 {
    /// Use the relation retained by the pair-shared parameter map.
    Map,
    /// The represented line map is only a compact kernel for this retained
    /// chord. Preserve its tangent authority without enlarging every mapped
    /// contact with a second optional payload.
    MapWithChordTangent {
        /// Original chord defining the tangent across the represented line
        /// conversion.
        chord: BezierAlgebraicChord2,
        /// Sign of the oriented circle tangent crossed with that chord.
        circle_cross_chord: RealSign,
    },
    /// The other parameter is independently represented, normally an exact
    /// authored range endpoint.
    Independent,
    /// Use a component-partition relation specific to this parameter, such as
    /// a stationary angular-velocity equation.
    Relation(
        /// Shared equation selecting this cut jointly with the frame parameter.
        Arc<BivariatePolynomial>,
    ),
}

/// One source-parameter boundary of a coincident rational-circle component.
/// The same compact record serves one-field and pair-radial maps; the owning
/// exact signer interprets the retained correlation.
#[derive(Clone, Debug)]
struct BezierAlgebraicCuspSemicircleRationalComponentBoundary2 {
    /// Candidate boundary in the rational source chart.
    parameter: BezierParameter2,
    /// Equation or independent evidence used to evaluate this boundary.
    correlation: BezierAlgebraicCuspSemicircleRationalCorrelation2,
    /// Whether the selected half-plane equation already vanishes at this cut.
    selected_relation: bool,
}

/// Minimal parameter evidence retained by a mapped cusp cut. Intersection
/// point and tangent evidence stay on the transient contact instead of being
/// duplicated in every range endpoint.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct BezierAlgebraicCuspSemicircleRationalMapContact2 {
    /// Source visit retained for angular comparisons and inverse replay.
    other_parameter: CurveParameter2,
    /// Position relative to the oriented diameter endpoints.
    location: BezierAlgebraicCuspSemicircleContactLocation2,
    /// Evidence selecting the source visit with the frame.
    correlation: BezierAlgebraicCuspSemicircleRationalCorrelation2,
}

/// Isolated parameter visits and monotone overlap cells can coexist, including
/// distinct visits to the same geometric point. Both retain their original
/// mapping authority; a cell already owns its closed boundary visits.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum BezierAlgebraicCuspSemicircleRationalIntersections2 {
    /// Contacts and cells using the ordinary rational parameter map.
    Mapped {
        /// Isolated source visits outside the published cells.
        contacts: Vec<BezierAlgebraicCuspSemicircleRationalContact2>,
        /// Closed monotone cells, separated at reversals and selection
        /// boundaries.
        overlaps: Vec<BezierAlgebraicCuspSemicircleMappedOverlap2>,
    },
    /// The rational source cuts remain in the selected center field.
    SelectedFiber {
        /// Isolated visits sharing their selected fiber evidence.
        contacts: Vec<BezierAlgebraicCuspSemicircleSelectedFiberContact2>,
        /// Monotone intervals carrying both selected chart endpoints.
        overlaps: Vec<BezierAlgebraicCuspSemicircleSelectedFiberRationalOverlap2>,
    },
    /// Projection did not separate the incidence. This leaves the intersection
    /// unresolved.
    DegenerateProjection,
}

/// Outcome of projecting an equation at a retained root onto the remaining
/// parameter axis.
#[derive(Clone, Debug)]
pub(crate) enum BezierAlgebraicFiberProjection2 {
    /// Parameters isolated on the requested domain.
    Parameters(
        /// Candidate roots still subject to the original branch and domain
        /// checks.
        Vec<BezierParameter2>,
    ),
    /// The specialized equation vanishes throughout the fiber. Check for a
    /// component.
    IdenticallyZero,
    /// Projection failed to isolate a finite list or establish an identity.
    Degenerate,
}

/// Result of replaying a possible circle component on an analytic parallel.
#[derive(Debug)]
enum BezierAlgebraicCuspParallelComponentReplay2 {
    /// Replay settled the component classification.
    Resolved(
        /// Intersections with their original contact and overlap evidence.
        BezierAlgebraicCuspSemicircleParallelIntersections2,
    ),
    /// An isolated-root solve remains after component analysis.
    IsolatedCandidates {
        /// Relation used to correlate the projected candidates with the frame.
        incidence: BivariatePolynomial,
        /// Candidate source visits requiring geometric branch checks.
        parameters: Vec<BezierParameter2>,
    },
    /// Replay could not distinguish the component from isolated visits.
    Degenerate,
}

/// Polynomial coefficients of a scalar on one selected radical branch. Its owning
/// predicate supplies the radicand and specifies multiplication or division by its root.
#[derive(Clone, Debug, PartialEq)]
struct BezierAlgebraicCuspTwoTermExpression2 {
    /// Rational term `A`.
    rational: BivariatePolynomial,
    /// Radical coefficient `B`; the owning system determines whether the term
    /// is `B/sqrt(S)` or `B sqrt(K)`.
    radical: BivariatePolynomial,
}

/// Directed diameter coordinate retained by a rational-curve/circle map.
///
/// A one-field selected circle has a polynomial coordinate. A general
/// parallel-normal frame contributes exactly one source-speed radical. The
/// enum keeps the polynomial fast path allocation-identical while allowing
/// both representations to reuse the same local circle parameter map.
#[derive(Clone, Debug, PartialEq)]
enum BezierAlgebraicCuspSemicircleRationalDiameter2 {
    /// The diameter numerator can be evaluated directly in the selected parameter field.
    Rational(
        /// Signed diameter coordinate after clearing the chart denominators.
        BivariatePolynomial,
    ),
    /// Evaluate the diameter in the normal frame at the same selected center as the contact.
    ParallelNormal {
        /// Rational term and coefficient of the inverse positive source speed.
        coordinate: BezierAlgebraicCuspTwoTermExpression2,
        /// Squared source tangent magnitude defining the radical in `coordinate`.
        speed_squared: BivariatePolynomial,
    },
}

/// Exact one-radical incidence between a general selected circle and a finite
/// rational Bezier. The first parameter selects the circle center on its
/// source parallel and the second parameter selects the rational point.
#[derive(Debug)]
struct BezierSelectedParallelNormalCircleRationalSystem2 {
    /// Polynomial whose roots enumerate possible contacts. Squaring a radical can include the conjugate branch.
    incidence: BivariatePolynomial,
    /// Unsquared incidence evaluated at the selected center and candidate. A contact requires zero.
    circle: BezierAlgebraicCuspTwoTermExpression2,
    /// Negative excludes the opposite half, positive selects the interior, and zero requires an endpoint test.
    selected_half_plane: BivariatePolynomial,
    /// Directed diameter coordinate. At a half-plane boundary its positive sign selects the start and negative the end.
    diameter: BezierAlgebraicCuspTwoTermExpression2,
    /// Positive radius squared times the squared common weight, used to normalize the diameter coordinate.
    radius_squared_denominator: BivariatePolynomial,
    /// Squared source tangent magnitude, or one in the rational-frame specialization with zero radical coefficients.
    speed_squared: BivariatePolynomial,
    /// Sign expression for the oriented circle tangent crossed with the rational curve tangent at a contact.
    tangent_cross: BezierAlgebraicCuspTwoTermExpression2,
    /// Radial vector crossed with the rational tangent. Its sign orients shared arcs between isolated events.
    angular_tangent: BezierAlgebraicCuspTwoTermExpression2,
}

/// Simple radial-alignment incidence used when concentric support and signed
/// radii already certify a circle/circle tangency.  The unsquared relation and
/// radial-dot sign remove the conjugate normal and antipodal roots introduced
/// by squaring, while retaining the compact selected-fiber scalar.
#[derive(Debug)]
struct BezierSelectedParallelNormalRationalTangentCandidate2 {
    /// Squared radial-alignment equation for candidate generation.
    incidence: BivariatePolynomial,
    /// Unsquared collinearity test on the circle frame’s selected normal.
    radial_alignment: BezierAlgebraicCuspTwoTermExpression2,
    /// Dot product of the two radii, replayed to distinguish antipodal points.
    radial_dot: BezierAlgebraicCuspTwoTermExpression2,
    /// Source tangent magnitude squared at the selected center parameter.
    speed_squared: BivariatePolynomial,
    /// Required radial orientation from the signed tangency construction.
    expected_radial_dot_sign: RealSign,
}

/// Candidate and branch equations for a circle meeting a parallel. The squared
/// projection can contain the conjugate normal, so incidence alone cannot certify
/// a contact.
#[derive(Debug)]
struct BezierAlgebraicCuspSemicircleParallelSystem2 {
    /// Squared circle incidence used only for complete candidate projection.
    incidence: BivariatePolynomial,
    /// Unsquared circle equation; zero selects the geometric radical branch.
    circle: BezierAlgebraicCuspTwoTermExpression2,
    /// Nonnegative exactly on the selected closed semicircle.
    selected_half_plane: BezierAlgebraicCuspTwoTermExpression2,
    /// Positive at the traversal start diameter endpoint and negative at end.
    diameter_side: BezierAlgebraicCuspTwoTermExpression2,
    /// Squared radius over the positive common denominator.
    radius_squared_denominator: BivariatePolynomial,
    /// Squared speed of the analytic parallel's source tangent.
    speed_squared: BivariatePolynomial,
    /// Tangent cross sign before the parallel derivative-scale correction.
    tangent_cross_source: BivariatePolynomial,
    /// Circle-tangent dot source-tangent sign before the parallel
    /// derivative-scale correction.
    tangent_dot_source: BezierAlgebraicCuspTwoTermExpression2,
}

/// Shared correspondence from analytic source visits to angular cuts of a
/// selected semicircle.
#[derive(Clone, Debug)]
pub(crate) struct BezierAlgebraicCuspSemicircleParallelParameterMap2 {
    /// Immutable frame and parallel equations with a map-local replay cache.
    data: triomphe::Arc<BezierAlgebraicCuspSemicircleParallelParameterMapData2>,
}

/// Evidence used to replay a parallel contact in the chart that produced it.
#[derive(Debug)]
struct BezierAlgebraicCuspSemicircleParallelParameterMapData2 {
    /// Stable exact carrier identity for rejecting mapped point evidence that
    /// was retained across a transform without transforming this correlation.
    semicircle: BezierAlgebraicCuspSemicircle2,
    /// Analytic parallel whose source parameter selects the contact point.
    parallel: BezierParallel2,
    /// Angular predicates in the retained circle frame.
    system: BezierAlgebraicCuspSemicircleParallelParameterMapSystem2,
    /// Construction policy required to reuse this correspondence.
    policy: CurveContext,
    /// Shared projections, enclosures and weak inverse witnesses.
    parameter_cache: BezierAlgebraicCuspSemicircleParameterCache2,
}

/// Exact parameter-order authority behind a common analytic-parallel contact.
/// Ordinary one-field circles retain the compact bivariate path. Selected
/// frames retain their shared quadratic tower and add only the exact target
/// root plus its procedural positive speed radical during predicate replay.
/// Directly represented frames keep the coordinate-based path.
#[derive(Debug)]
enum BezierAlgebraicCuspSemicircleParallelParameterMapSystem2 {
    /// Evaluate the normal expressions jointly with one retained frame root.
    OneField {
        /// Root selecting the circle frame on its source.
        cusp_parameter: BezierParameter2,
        /// A nondegenerate relation selecting correlated parallel parameters
        /// jointly with the cusp root. Independently authored range endpoints
        /// retain `correlated == false` and never consume it.
        incidence: BivariatePolynomial,
        /// Diameter projection with the parallel's speed radical left explicit.
        diameter: BezierAlgebraicCuspTwoTermExpression2,
        /// Scale for comparing the projection with a normalized diameter
        /// coordinate.
        radius_squared_denominator: BivariatePolynomial,
        /// Squared source speed whose positive root normalizes the parallel.
        speed_squared: BivariatePolynomial,
    },
    /// Extend an existing selected circle tower with the parallel target.
    Recursive {
        /// Shared tower preserving the selected roots and radical dependencies.
        system: triomphe::Arc<BezierRecursiveCircleTargetSystem2>,
    },
    /// Evaluate against a frame with represented Cartesian coordinates.
    Represented {
        /// Frame and parallel equations shared across contact visits.
        system: Arc<BezierRepresentedCircleParallelSystem2>,
    },
}

/// Origin of the angular evidence associated with a parallel cut.
#[derive(Clone, Debug)]
enum BezierAlgebraicCuspSemicircleParallelCorrelation2 {
    /// The shared incidence equation correlates the source and frame roots.
    Map,
    /// The source cut is independently specified, as at an authored endpoint.
    Independent,
    /// A clipped component already owns this circle parameter. Reuse its
    /// authority instead of solving a zero incidence polynomial again.
    Retained(
        /// Existing angular selection at the clipped boundary.
        BezierAlgebraicCuspSemicircleParameter2,
    ),
}

impl PartialEq for BezierAlgebraicCuspSemicircleParallelCorrelation2 {
    /// Compare correlation kinds and, for clipped cuts, their shared angular
    /// evidence.
    fn eq(&self, other: &Self) -> bool {
        match (self, other) {
            (Self::Map, Self::Map) | (Self::Independent, Self::Independent) => true,
            (Self::Retained(first), Self::Retained(second)) => first.shares_exact_evidence(second),
            _ => false,
        }
    }
}

/// One parameter visit of an analytic parallel on a selected semicircle.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct BezierAlgebraicCuspSemicircleParallelContact2 {
    /// Cut in the original parallel source chart.
    pub(crate) parallel_parameter: BezierParameter2,
    /// Oriented circle tangent crossed with the parallel tangent when known.
    pub(crate) tangent_cross_sign: Option<RealSign>,
    /// Position on the semicircle before any overlap clipping.
    pub(crate) location: BezierAlgebraicCuspSemicircleContactLocation2,
    /// Authority to use for angular ordering and replay.
    correlation: BezierAlgebraicCuspSemicircleParallelCorrelation2,
}

/// One circle/analytic contact whose analytic source coordinate remains in a
/// compact retained scalar field. This is the line-valued counterpart of a
/// selected-fiber contact: the authoritative circle/chord solve already owns
/// the point, cusp parameter, and tangent predicates, while the exact affine
/// line coordinate is also the analytic carrier parameter.
#[derive(Clone, Debug)]
pub(crate) struct BezierAlgebraicCuspSemicircleRetainedParallelContact2 {
    /// Original chord solve retaining the contact point and circle selection.
    retained: BezierAlgebraicCuspSemicircleRetainedChordContact2,
    /// Affine line coordinate expressed in the analytic carrier chart.
    other_parameter: CurveParameter2,
    /// Sign of the circle tangent dotted with the directed parallel tangent.
    tangent_dot_sign: RealSign,
    /// Side of the oriented line occupied by the circle when determined.
    circle_side_of_parallel: Option<crate::classify::LineSide>,
}

impl PartialEq for BezierAlgebraicCuspSemicircleRetainedParallelContact2 {
    /// Require matching chord and angular evidence, source coordinate and tangent
    /// classification, including any known side.
    fn eq(&self, other: &Self) -> bool {
        self.retained
            .cusp_parameter
            .shares_exact_evidence(&other.retained.cusp_parameter)
            && self.retained.chord_parameter == other.retained.chord_parameter
            && self.retained.point == other.retained.point
            && self.retained.tangent_cross_sign == other.retained.tangent_cross_sign
            && self.other_parameter == other.other_parameter
            && self.tangent_dot_sign == other.tangent_dot_sign
            && self.circle_side_of_parallel == other.circle_side_of_parallel
    }
}

/// Chart and equations used to transport cuts across a coincident interval.
#[derive(Clone, Debug)]
enum BezierAlgebraicCuspSemicircleMappedOverlapMap2 {
    /// Invert through a rational curve chart.
    Rational(
        /// Rational source paired with the selected circle.
        BezierAlgebraicCuspSemicircleRationalParameterMap2,
    ),
    /// Invert through the source parameter of an analytic parallel.
    Parallel(
        /// Parallel map retaining its normal and speed evidence.
        BezierAlgebraicCuspSemicircleParallelParameterMap2,
    ),
}

/// One selected positive-length cusp-circle/mapped-curve overlap.
///
/// The other source range remains in ascending Bezier-parameter order.
/// Its endpoint locations identify exact cusp endpoints when the overlap is
/// clipped by the selected diameter; an interior endpoint is mapped lazily by
/// the pair-shared parameter authority. `orientation` compares
/// increasing parameters on the two supporting carriers, independently of
/// either boundary fragment's traversal bit.
#[derive(Clone, Debug)]
pub(crate) struct BezierAlgebraicCuspSemicircleMappedOverlap2 {
    /// Closed interval of this visit in the published source chart.
    other_range: CurveParameterRange2,
    /// Least angular parameter of the retained image.
    cusp_start: BezierAlgebraicCuspSemicircleParameter2,
    /// Greatest angular parameter of the retained image.
    cusp_end: BezierAlgebraicCuspSemicircleParameter2,
    /// Whether increasing source parameters follow increasing angular order.
    orientation: CurveOverlapOrientation2,
    /// Carrier equations shared across the monotone cells of the pair.
    parameter_map: BezierAlgebraicCuspSemicircleMappedOverlapMap2,
    /// Complement published parameters about one half to enter the map's chart.
    map_reversed: bool,
}

impl PartialEq for BezierAlgebraicCuspSemicircleMappedOverlap2 {
    /// Compare interval, endpoint evidence and orientation. The backing map and
    /// its internal chart direction are outside this comparison.
    fn eq(&self, other: &Self) -> bool {
        self.other_range == other.other_range
            && self.cusp_start.shares_exact_evidence(&other.cusp_start)
            && self.cusp_end.shares_exact_evidence(&other.cusp_end)
            && self.orientation == other.orientation
    }
}

/// Recover a rational carrier parameter for a scalar angular cut already checked
/// against a monotone cell. The normalized diameter coordinate is
/// `(1 - 2t) / ((1 - t)^2 + t^2)`.
///
/// Use the retained frame to evaluate the point or project the corresponding
/// diameter equation. Select a unique visit in the published range, accounting
/// for chart reversal. Unresolved predicates and unavailable projections can
/// leave the inverse undecided.
fn rational_overlap_parameter_for_exact_cusp(
    map: &BezierAlgebraicCuspSemicircleRationalParameterMap2,
    parameter: &Real,
    range: &CurveParameterRange2,
    map_reversed: bool,
    policy: &CurveContext,
) -> CurveResult<Classification<CurveParameter2>> {
    let data = &map.data;
    let map_range = if map_reversed {
        CurveParameterRange2::new_validated(
            range
                .start()
                .unit_complement()?
                .ok_or(CurveError::InvalidCurveParameter)?,
            range
                .end()
                .unit_complement()?
                .ok_or(CurveError::InvalidCurveParameter)?,
        )
    } else {
        range.clone()
    };
    if let BezierAlgebraicCuspSemicircleRationalParameterMapSystem2::Represented { frame } =
        &data.system
    {
        match in_closed_unit_interval(parameter, &policy.strict_counterpart()) {
            Some(true) => {}
            Some(false) => return Err(CurveError::InvalidBezierParameter),
            None => return Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
        }
        let one_minus = Real::one() - parameter;
        let denominator = &one_minus * &one_minus + parameter * parameter;
        match real_sign(&denominator, &CurveContext::STRICT) {
            Some(RealSign::Positive) => {}
            Some(RealSign::Zero | RealSign::Negative) => {
                return Err(CurveError::Topology(
                    "represented semicircle inverse-map denominator was not positive".into(),
                ));
            }
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        }
        let radial = Real::one() - Real::from(2_i8) * parameter;
        let candidates = if let [Some(center_x), Some(center_y), Some(unit_x), Some(unit_y)] = [
            frame.center[0].exact_point_witness(),
            frame.center[1].exact_point_witness(),
            frame.unit_radial[0].exact_point_witness(),
            frame.unit_radial[1].exact_point_witness(),
        ] {
            let tangent = data.semicircle.turn_sign() * Real::from(2_i8) * parameter * &one_minus;
            let radius_scale = (&frame.signed_radius / &denominator)?;
            let point = Point2::new(
                center_x + &radius_scale * (&radial * unit_x - &tangent * unit_y),
                center_y + &radius_scale * (&radial * unit_y + &tangent * unit_x),
            );
            match policy.strict_predicate_pass(|| {
                data.curve
                    .point_incidence_on_range(&point, &map_range, policy)
            })? {
                Classification::Decided(
                    crate::rational_bezier_general::RationalBezierPointIncidence2::Parameters(
                        candidates,
                    ),
                ) => candidates,
                Classification::Decided(
                    crate::rational_bezier_general::RationalBezierPointIncidence2::EntireCurve,
                ) => return Ok(Classification::Uncertain(UncertaintyReason::Unsupported)),
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        } else {
            // Keep the angular inverse in the frame's selected coefficient
            // field. A represented frame need not have Cartesian Real witnesses.
            let system = decided!(
                data.semicircle.represented_rational_component_system(
                    &data.curve,
                    &map_range,
                    frame,
                    policy,
                )?,
                Ok
            );
            let Some(predicate) = system.diameter.scale(&denominator).and_then(|diameter| {
                system
                    .radius_squared_denominator
                    .scale(&radial)
                    .and_then(|radius| diameter.subtract(&radius))
            }) else {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            };
            match system.parameters(&predicate, &map_range, policy)? {
                Classification::Decided(BezierAlgebraicFiberProjection2::Parameters(
                    candidates,
                )) => candidates,
                Classification::Decided(_) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
                }
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
        };
        let retained = retain_unique_overlap_parameter(
            curve_region_parameters_from_bezier(candidates),
            range,
            map_reversed,
            true,
            policy,
            |_| Ok(Classification::Decided(RealSign::Zero)),
        )?;
        if let Classification::Decided(candidate) = &retained
            && let Some(candidate) = candidate.as_bezier_parameter()
        {
            let map_parameter = if map_reversed {
                candidate.unit_complement()?
            } else {
                candidate.clone()
            };
            map.data.parameter_cache.retain_scalar_value(
                map_parameter,
                Some(parameter.clone()),
                policy,
            )?;
        }
        return Ok(retained);
    }
    if let BezierAlgebraicCuspSemicircleRationalParameterMapSystem2::ChordNormalProjective {
        system,
    } = &data.system
    {
        let one_minus = Real::one() - parameter;
        // (1-t)^2+t^2 is strictly positive for every real t.
        let denominator = &one_minus * &one_minus + parameter * parameter;
        let radial = Real::one() - Real::from(2_i8) * parameter;
        let expression = decided!(
            Classification::from(system.diameter_parameter_expression(&denominator, &radial)),
            Ok
        );
        let candidates = match chord_normal_dense_expression_parameters(
            system,
            &expression,
            SelectedThirdAxisDomain2::Finite(&map_range),
            policy,
        )? {
            Classification::Decided(BezierAlgebraicFiberProjection2::Parameters(candidates)) => {
                candidates
            }
            Classification::Decided(_) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            }
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
        return retain_unique_overlap_parameter(
            curve_region_parameters_from_bezier(candidates),
            range,
            map_reversed,
            true,
            policy,
            |_| Ok(Classification::Decided(RealSign::Zero)),
        );
    }
    if let BezierAlgebraicCuspSemicircleRationalParameterMapSystem2::Recursive { system } =
        &data.system
    {
        if !system.unit_target_speed {
            return Err(CurveError::Topology(
                "a recursive rational inverse map retained analytic target speed".into(),
            ));
        }
        let one_minus = Real::one() - parameter;
        let denominator = &one_minus * &one_minus + parameter * parameter;
        match real_sign(&denominator, policy) {
            Some(RealSign::Positive) => {}
            Some(RealSign::Zero | RealSign::Negative) => {
                return Err(CurveError::Topology(
                    "semicircle inverse-map denominator was not positive".into(),
                ));
            }
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        }
        let radial_coefficient = Real::one() - Real::from(2_i8) * parameter;
        let projection = decided!(
            Classification::from(
                system.diameter_parameter_projection(&denominator, &radial_coefficient)
            ),
            Ok
        );
        let candidates = match system.expression_parameters(
            &projection,
            SelectedThirdAxisDomain2::Finite(&map_range),
            policy,
        )? {
            Classification::Decided(BezierAlgebraicFiberProjection2::Parameters(candidates)) => {
                candidates
            }
            Classification::Decided(
                BezierAlgebraicFiberProjection2::IdenticallyZero
                | BezierAlgebraicFiberProjection2::Degenerate,
            ) => return Ok(Classification::Uncertain(UncertaintyReason::Unsupported)),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let retained = retain_unique_overlap_parameter(
            curve_region_parameters_from_bezier(candidates),
            range,
            map_reversed,
            true,
            policy,
            |candidate| {
                policy.strict_predicate_pass(|| {
                    system.diameter_parameter_sign(
                        candidate,
                        &denominator,
                        &radial_coefficient,
                        policy,
                    )
                })
            },
        )?;
        if let Classification::Decided(candidate) = &retained
            && let Some(candidate) = candidate.as_bezier_parameter()
        {
            let map_parameter = if map_reversed {
                candidate.unit_complement()?
            } else {
                candidate.clone()
            };
            map.data.parameter_cache.retain_scalar_value(
                map_parameter,
                Some(parameter.clone()),
                policy,
            )?;
        }
        return Ok(retained);
    }
    if let BezierAlgebraicCuspSemicircleRationalParameterMapSystem2::SelectedRadial {
        pair_map,
        branch,
        discriminant,
        diameter,
        radius_squared_denominator,
        ..
    } = &data.system
    {
        let one_minus = Real::one() - parameter;
        let denominator = &one_minus * &one_minus + parameter * parameter;
        match real_sign(&denominator, policy) {
            Some(RealSign::Positive) => {}
            Some(RealSign::Zero | RealSign::Negative) => {
                return Err(CurveError::Topology(
                    "semicircle inverse-map denominator was not positive".into(),
                ));
            }
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        }
        let radial_coefficient = Real::one() - Real::from(2_i8) * parameter;
        let rational = decided!(
            Classification::from(TrivariatePolynomial::linear_combination(&[
                (&diameter.rational, &denominator),
                (radius_squared_denominator, &(-radial_coefficient)),
            ])),
            Ok
        );
        let radical = decided!(
            Classification::from(diameter.radical.scale(&denominator)),
            Ok
        );
        let expression = SquareRootExpression { rational, radical };
        let Some([first_cusp_parameter, second_cusp_parameter]) =
            pair_map.compact_source_parameters()
        else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
        let (first_cusp_parameter, second_cusp_parameter) =
            (&first_cusp_parameter, &second_cusp_parameter);
        let candidates = match selected_pair_square_root_expression_third_axis_parameters(
            &expression,
            discriminant,
            first_cusp_parameter,
            second_cusp_parameter,
            *branch,
            SelectedThirdAxisDomain2::Finite(&map_range),
            policy,
        )? {
            Classification::Decided(BezierAlgebraicFiberProjection2::Parameters(candidates)) => {
                candidates
            }
            Classification::Decided(
                BezierAlgebraicFiberProjection2::IdenticallyZero
                | BezierAlgebraicFiberProjection2::Degenerate,
            ) => return Ok(Classification::Uncertain(UncertaintyReason::Unsupported)),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let retained = retain_unique_overlap_parameter(
            curve_region_parameters_from_bezier(candidates),
            range,
            map_reversed,
            true,
            policy,
            |_| Ok(Classification::Decided(RealSign::Zero)),
        )?;
        if let Classification::Decided(candidate) = &retained
            && let Some(candidate) = candidate.as_bezier_parameter()
        {
            let map_parameter = if map_reversed {
                candidate.unit_complement()?
            } else {
                candidate.clone()
            };
            map.data.parameter_cache.retain_scalar_value(
                map_parameter,
                Some(parameter.clone()),
                policy,
            )?;
        }
        return Ok(retained);
    }
    let Some((cusp_parameter, _, diameter, radius_squared_denominator)) = data.one_field_system()
    else {
        return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
    };
    let BezierParameter2::Algebraic(cusp_parameter) = cusp_parameter else {
        return Err(CurveError::Topology(
            "cusp/rational map lost its retained cusp root".into(),
        ));
    };
    let one_minus = Real::one() - parameter;
    let denominator = &one_minus * &one_minus + parameter * parameter;
    match real_sign(&denominator, policy) {
        Some(RealSign::Positive) => {}
        Some(RealSign::Zero | RealSign::Negative) => {
            return Err(CurveError::Topology(
                "semicircle inverse-map denominator was not positive".into(),
            ));
        }
        None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
    }
    let radial_coefficient = Real::one() - Real::from(2_i8) * parameter;
    let incidence = match diameter {
        BezierAlgebraicCuspSemicircleRationalDiameter2::Rational(diameter) => {
            bivariate_scaled_difference(
                diameter,
                &denominator,
                radius_squared_denominator,
                &radial_coefficient,
            )
        }
        BezierAlgebraicCuspSemicircleRationalDiameter2::ParallelNormal {
            coordinate,
            speed_squared,
        } => {
            let rational = bivariate_scaled_difference(
                &coordinate.rational,
                &denominator,
                radius_squared_denominator,
                &radial_coefficient,
            );
            let radical = bivariate_scale(coordinate.radical.clone(), &denominator);
            bivariate_subtract(
                &bivariate_multiply(&bivariate_multiply(&rational, &rational), speed_squared),
                &bivariate_multiply(&radical, &radical),
            )
        }
    };
    let incidence = decided!(
        reduce_algebraic_cusp_bivariate(incidence, cusp_parameter, policy)?,
        Ok
    );
    let candidates = match algebraic_selected_reduced_fiber_parameters(
        &incidence,
        cusp_parameter,
        &map_range,
        policy,
    )? {
        Classification::Decided(BezierAlgebraicFiberProjection2::Parameters(candidates)) => {
            candidates
        }
        Classification::Decided(
            BezierAlgebraicFiberProjection2::IdenticallyZero
            | BezierAlgebraicFiberProjection2::Degenerate,
        ) => return Ok(Classification::Uncertain(UncertaintyReason::Unsupported)),
        Classification::Uncertain(reason) => {
            return Ok(Classification::Uncertain(reason));
        }
    };
    let retained = retain_unique_overlap_parameter(
        curve_region_parameters_from_bezier(candidates),
        range,
        map_reversed,
        true,
        policy,
        |_| Ok(Classification::Decided(RealSign::Zero)),
    )?;
    if let Classification::Decided(candidate) = &retained
        && let Some(candidate) = candidate.as_bezier_parameter()
    {
        let map_parameter = if map_reversed {
            candidate.unit_complement()?
        } else {
            candidate.clone()
        };
        map.data.parameter_cache.retain_scalar_value(
            map_parameter,
            Some(parameter.clone()),
            policy,
        )?;
    }
    Ok(retained)
}

/// Analytic replay preserves both component kinds in the same parameter space
/// as rational replay, without projecting selected evidence to scalar roots.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum BezierAlgebraicCuspSemicircleParallelIntersections2 {
    /// The parallel chart supplies ordinary source parameters.
    Mapped {
        /// Isolated analytic visits with their angular location and correlation.
        contacts: Vec<BezierAlgebraicCuspSemicircleParallelContact2>,
        /// Monotone circle intervals mapped through the parallel chart.
        overlaps: Vec<BezierAlgebraicCuspSemicircleMappedOverlap2>,
    },
    /// The analytic solve retained the selected center field.
    SelectedFiber {
        /// Isolated contacts whose point and parameter share one selected fiber.
        contacts: Vec<BezierAlgebraicCuspSemicircleSelectedFiberContact2>,
        /// Coincident cells carried by the rational representation of the
        /// parallel.
        overlaps: Vec<BezierAlgebraicCuspSemicircleSelectedFiberRationalOverlap2>,
    },
    /// A line-valued parallel used the retained chord solve.
    RetainedContacts(
        /// Chord contacts with the corresponding analytic line coordinates.
        Vec<BezierAlgebraicCuspSemicircleRetainedParallelContact2>,
    ),
    /// The analytic carrier follows this circle's complete supporting
    /// component on a regular incident parameter cell. No isolated fillet
    /// center exists, and an unbounded overlap chart is intentionally not
    /// materialized merely to report that fact.
    CoincidentCircleComponent,
    /// The projection could not classify the intersection or exclude a component.
    DegenerateProjection,
}

/// One-word pair-shared maps from a retained circle-circle contact to both
/// algebraic semicircle parameters.
#[derive(Clone, Debug)]
pub(crate) struct BezierAlgebraicCuspSemicirclePairParameterMap2 {
    /// Operands and contact evidence shared by both parameter directions.
    data: triomphe::Arc<BezierAlgebraicCuspSemicirclePairParameterMapData2>,
}

/// Operand order and evidence used to recover both charts of a circle-pair contact.
#[derive(Debug)]
struct BezierAlgebraicCuspSemicirclePairParameterMapData2 {
    /// First oriented semicircle in the intersection query.
    first_semicircle: BezierAlgebraicCuspSemicircle2,
    /// Second oriented semicircle, supplying the other angular chart.
    second_semicircle: BezierAlgebraicCuspSemicircle2,
    /// Selected branches and the representation used to replay their parameters.
    system: BezierCirclePairParameterMapSystem2,
    /// Canonical compact field for the untransformed authored pair. Direct
    /// pair points and circles centered at the same contact must share this
    /// allocation so descendant quadratic generators can lift the point as
    /// an ancestor instead of treating an equivalent reconstruction as an
    /// unrelated field.
    recursive_field: OnceLock<RecursiveQuadraticField>,
    /// Construction policy retained for compatibility and certainty checks.
    policy: CurveContext,
}

/// Algebraic representations admitted for replay of an isolated pair contact.
#[derive(Debug)]
enum BezierCirclePairParameterMapSystem2 {
    /// Constant center displacements and exact chart parameters retain the
    /// original point fields without independently materializing coordinates.
    Retained(
        /// Accepted branches of the retained translation construction.
        Vec<BezierRetainedCirclePairContactData2>,
    ),
    /// Cartesian root representations together with chart evidence on both operands.
    Represented(
        /// Centers and selected per-branch coordinates.
        BezierRepresentedCirclePairParameterMapSystem2,
    ),
    /// Pair geometry and tangent expressions in a recursive field.
    Recursive(
        /// Contact records carrying the shared field and angular data.
        BezierRecursiveCirclePairParameterMapSystem2,
    ),
}

/// Contact of translated circles with directly retained scalar displacements.
#[derive(Debug)]
struct BezierRetainedCirclePairContactData2 {
    /// Selected circle-intersection branch, with zero for tangency.
    branch: i8,
    /// Angular chart position on each semicircle in operand order.
    parameters: [BezierAlgebraicCuspSemicircleParameter2; 2],
    /// Displacement from each circle center to the common contact.
    radials: [[Real; 2]; 2],
    /// Twice the determinant of the two turn-oriented, quarter-turned contact radials.
    tangent_cross: Real,
    /// Twice the dot product of the same two tangent vectors.
    tangent_dot: Real,
}

/// Materialized centers and the accepted branches of their circle intersection.
#[derive(Debug)]
struct BezierRepresentedCirclePairParameterMapSystem2 {
    /// World-space coordinates of the first circle center.
    first_center: [AlgebraicRootRepresentation; 2],
    /// World-space coordinates of the second circle center.
    second_center: [AlgebraicRootRepresentation; 2],
    /// Branch records that passed the angular restrictions of both semicircles.
    contacts: Vec<BezierRepresentedCirclePairContactData2>,
}

/// Represented coordinates and angular evidence for one common point.
#[derive(Debug)]
struct BezierRepresentedCirclePairContactData2 {
    /// Discriminant sheet identifying the contact in this pair map.
    branch: i8,
    /// Selected Cartesian coordinates in x, y order.
    point: [AlgebraicRootRepresentation; 2],
    /// Evidence used to order this point in the first semicircle chart.
    first_parameter: BezierRepresentedCircleContactParameterData2,
    /// Evidence used to order this point in the second semicircle chart.
    second_parameter: BezierRepresentedCircleContactParameterData2,
    /// Twice the signed determinant of the turn-oriented, quarter-turned contact radials.
    tangent_cross: AlgebraicRootRepresentation,
    /// Twice the dot product of those tangents, including the parallel case.
    tangent_dot: AlgebraicRootRepresentation,
    /// Stable recursive contact and both participating support centers.
    /// Descendants must reuse this allocation so either side of the pair
    /// enters the identical coefficient tower.
    recursive_contact_frame: OnceLock<BezierRecursiveQuadraticPairContactFrame2>,
}

/// Selected circle intersections evaluated in a common recursive quadratic field.
#[derive(Debug)]
struct BezierRecursiveCirclePairParameterMapSystem2 {
    /// Accepted branch records used for point, parameter and tangent queries.
    contacts: Vec<BezierRecursiveCirclePairContactData2>,
}

/// A selected branch with its joint field coordinates and tangent predicates.
#[derive(Debug)]
struct BezierRecursiveCirclePairContactData2 {
    /// Signed discriminant branch shared with the topology record.
    branch: i8,
    /// Contact point and both support centers in a common field.
    frame: BezierRecursiveQuadraticPairContactFrame2,
    /// Diameter and squared-radius expressions for each semicircle in operand order.
    angular: [BezierRecursiveCirclePairAngularData2; 2],
    /// Homogeneous determinant expression used to sign the tangent crossing.
    tangent_cross: RecursiveQuadraticValue,
    /// Homogeneous dot expression used to compare the directed tangents.
    tangent_dot: RecursiveQuadraticValue,
    /// Independent sign certificate for the zero-discriminant branch.  Its
    /// tangent cross is identically zero, while the two nonzero radial line
    /// factors and positive center-distance square decide the dot sign.
    tangent_dot_sign: Option<RealSign>,
}

/// Homogeneous angular quantities for comparing a contact in one semicircle chart.
#[derive(Debug)]
struct BezierRecursiveCirclePairAngularData2 {
    /// Scaled dot product of the start radial with the contact radial.
    diameter: RecursiveQuadraticValue,
    /// Squared radius in the same homogeneous scale as the diameter expression.
    radius_squared_denominator: RecursiveQuadraticValue,
}

/// Result of clipping a recursive contact against one oriented half-circle.
struct BezierRecursiveCirclePairContactSide2 {
    /// Whether the accepted point is at the start, at the end or in the open half.
    location: BezierAlgebraicCuspSemicircleContactLocation2,
    /// Chart quantities retained for comparisons after clipping.
    angular: BezierRecursiveCirclePairAngularData2,
}

/// Evidence used to place a represented contact in an oriented semicircle chart.
#[derive(Clone, Debug)]
enum BezierRepresentedCircleContactParameterData2 {
    /// A selected scalar in the semicircle's unit interval.
    Materialized(
        /// Parameter obtained from the signed angular coordinates.
        BezierParameter2,
    ),
    /// A world-space radial used with the semicircle's frame to recover dot and cross.
    ExactContactRadial(
        /// Displacement from the center to the contact in x, y order.
        [Real; 2],
    ),
    /// Reuse a previously selected parameter on the same or reversed chart.
    Retained {
        /// Original angular selection.
        parameter: BezierAlgebraicCuspSemicircleParameter2,
        /// True when replay uses one minus the original parameter.
        unit_complement: bool,
    },
    /// Recover angular coordinates from the tangent products of an authored contact.
    AuthoredPairAngular {
        /// Pair map owning the original tangent expressions.
        map: BezierAlgebraicCuspSemicirclePairParameterMap2,
        /// Branch whose tangent products are used.
        contact: BezierAlgebraicCuspSemicirclePairContact2,
        /// Multiplier taking the source tangent dot product to the radial dot.
        dot_scale: Real,
        /// Multiplier taking the source determinant to the oriented radial cross.
        oriented_cross_scale: Real,
        /// Squared radius in the target chart's angular denominator.
        radius_squared: Real,
    },
}

/// Topological classification of one accepted contact on both semicircles.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct BezierAlgebraicCuspSemicirclePairContact2 {
    /// `-1` and `+1` select the two transverse circle intersections; zero is
    /// the unique tangent branch.
    branch: i8,
    /// Position relative to the first semicircle endpoints.
    pub(crate) first_location: BezierAlgebraicCuspSemicircleContactLocation2,
    /// Position relative to the second semicircle endpoints.
    pub(crate) second_location: BezierAlgebraicCuspSemicircleContactLocation2,
    /// Sign of the determinant of the two directed tangents in operand order.
    pub(crate) tangent_cross_sign: RealSign,
}

/// Reduced exact line-circle system for one certified axis-aligned retained
/// chord.  The first parameter is the selected circle-center field and the
/// second is one selected point on the chord's stable supporting line.
#[derive(Debug)]
struct BezierAlgebraicCuspSemicircleChordSystem2 {
    /// Annihilating polynomial on the support axis for an algebraic selector, or the constant
    /// one for an exact support parameter.
    incidence: BivariatePolynomial,
    /// Squared radius minus squared normal separation, scaled by the square of the common
    /// denominator. Its sign counts line contacts before clipping.
    discriminant: BivariatePolynomial,
    /// Oriented cross expression that selects the occupied half of the circle for each
    /// radical branch.
    selected_half_plane: BezierAlgebraicCuspTwoTermExpression2,
    /// Dot expression with the starting radial, distinguishing the two diameter endpoints at
    /// zero oriented cross.
    diameter_side: BezierAlgebraicCuspTwoTermExpression2,
    /// Squared radius multiplied by the common and center denominators for comparison with
    /// the radial dot product.
    radius_squared_denominator: BivariatePolynomial,
    /// Product of the positive center and support denominators at their selectors.
    common_denominator: BivariatePolynomial,
    /// Center x numerator with the common denominator.
    center_x: BivariatePolynomial,
    /// Center y numerator with the common denominator.
    center_y: BivariatePolynomial,
    /// Contact x numerator including the selected signed radical along the chord direction.
    point_x: BezierAlgebraicCuspTwoTermExpression2,
    /// Contact y numerator in the same branch and denominator as x.
    point_y: BezierAlgebraicCuspTwoTermExpression2,
    /// Signed displacement from the support point along the directed axis, scaled by the
    /// common denominator.
    point_minus_support_axis: BezierAlgebraicCuspTwoTermExpression2,
    /// First polynomial variable selecting the circle frame.
    cusp_parameter: BezierParameter2,
    /// Second variable selecting the point on the supporting line.
    support_parameter: BezierParameter2,
    /// Directed coordinate axis defining the tangent and left normal of the line.
    direction: BezierAlgebraicChordAxisDirection2,
}

/// Rational circle frame with a denominator positive at the selected cusp.
struct BezierAlgebraicCuspNormalizedCircleFrame2 {
    /// Polynomial numerator of the center x coordinate.
    center_x: Vec<Real>,
    /// Polynomial numerator of the center y coordinate.
    center_y: Vec<Real>,
    /// Source normal x numerator with the same sign normalization as the center.
    normal_x: Vec<Real>,
    /// Source normal y numerator with the same sign normalization as the center.
    normal_y: Vec<Real>,
    /// Common homogeneous weight evaluated at the cusp selector.
    denominator: Vec<Real>,
    /// Source root at which the center and normal are evaluated.
    cusp_parameter: BezierParameter2,
}

/// Homogeneous coordinates of a rational Bézier point image with positive weight at its selector.
struct BezierAlgebraicCuspPositivePointField2 {
    /// Polynomial numerator for the selected x coordinate.
    x: Vec<Real>,
    /// Polynomial numerator for the selected y coordinate.
    y: Vec<Real>,
    /// Sign-normalized weight shared by both coordinates.
    denominator: Vec<Real>,
    /// Retained root used to evaluate all three polynomials.
    parameter: BezierParameter2,
}

/// Replays a selected semicircle/chord contact in both operand charts.
/// Contacts on the same pair share the frame and the selected coefficient fields.
#[derive(Clone, Debug)]
pub(crate) struct BezierAlgebraicCuspSemicircleChordParameterMap2 {
    /// Operands, domain convention and algebraic system used to recover the contact.
    data: triomphe::Arc<BezierAlgebraicCuspSemicircleChordParameterMapData2>,
}

/// Inputs and evidence needed to recover a contact by its discriminant branch.
#[derive(Debug)]
struct BezierAlgebraicCuspSemicircleChordParameterMapData2 {
    /// Supplies the center, start radial and orientation of the selected half-circle.
    semicircle: BezierAlgebraicCuspSemicircle2,
    /// Supplies the affine parameter origin and directed line vector.
    chord: BezierAlgebraicChord2,
    /// Coefficient and radical representation retained by the intersection solver.
    system: BezierAlgebraicCuspSemicircleChordParameterMapSystem2,
    /// True when contacts were clipped to the closed segment; false for its supporting line.
    finite_chord_domain: bool,
    /// Construction policy and inherited qualification checked when consuming the map.
    policy: CurveContext,
    /// Shared coefficient authority for compact maps imported into the recursive
    /// quadratic tower. Reusing it preserves the identity of each positive radical.
    recursive_import_field: OnceLock<RecursiveQuadraticField>,
}

/// Exact representations used to replay the point, parameters and tangent predicates.
#[derive(Debug)]
enum BezierAlgebraicCuspSemicircleChordParameterMapSystem2 {
    /// Axis-aligned chord with a selected support coordinate and circle parameter.
    Axis(
        /// Bivariate incidence and coordinate expressions in the cusp and support parameters.
        BezierAlgebraicCuspSemicircleAxisChordParameterMapSystem2,
    ),
    /// Two chord endpoint fields and a circle field with a selected contact radical.
    Oblique(
        /// Trivariate coordinate expressions evaluated over the center and both endpoints.
        BezierAlgebraicCuspSemicircleObliqueChordParameterMapSystem2,
    ),
    /// Strictly selected line/circle roots with materialized Cartesian coordinates.
    RepresentedOblique(
        /// World-space center and accepted contact records indexed by branch.
        BezierRepresentedCircleChordParameterMapSystem2,
    ),
    /// A procedural parallel chord whose positive speed radical enters the contact equation.
    RetainedOffset(
        /// Nested radical expressions over the two source endpoints and the circle parameter.
        BezierAlgebraicCuspSemicircleRetainedOffsetChordParameterMapSystem2,
    ),
    /// Projective contacts in a shared recursive quadratic field.
    RecursiveQuadraticLine(
        /// Normalized projective center and contacts in their selected quadratic tower.
        BezierRecursiveQuadraticLineParameterMapSystem2,
    ),
    /// Circle frame inherited from a selected circle-pair contact, including its radical sheet.
    SelectedRadial(
        /// Source pair map, selected branch and chord-contact expressions.
        BezierSelectedRadialCircleChordParameterMapSystem2,
    ),
    /// Chord-normal circle frame and target geometry with shared projective normalization.
    ChordNormalProjective(
        /// Shared frame, target geometry and tangent comparisons in the dense field.
        BezierChordNormalDenseChordParameterMapSystem2,
    ),
}

/// Retains the contacts obtained by solving the line/circle quadratic over the
/// selected center and endpoint coordinates. Construction can decline when the
/// tensor arithmetic, selected roots or parameter comparisons cannot be represented
/// or decided. Each published branch has passed the oriented semicircle test.
#[derive(Debug)]
struct BezierRepresentedCircleChordParameterMapSystem2 {
    /// Cartesian center in the same world frame as the contact points.
    center: [AlgebraicRootRepresentation; 2],
    /// Accepted discriminant branches, clipped to the segment when requested.
    contacts: Vec<BezierRepresentedCircleChordContactData2>,
}

/// Coordinates, parameters and oriented tangent relations for one accepted root.
#[derive(Debug)]
struct BezierRepresentedCircleChordContactData2 {
    /// Sign of the discriminant radical in the chord parameter; zero denotes tangency.
    branch: i8,
    /// Selected Cartesian coordinates in x, y order.
    point: [AlgebraicRootRepresentation; 2],
    /// Parameter from zero at the start radial to one at the antipodal end.
    cusp_parameter: BezierRepresentedCircleChordAngularParameter2,
    /// Affine coordinate from chord start toward chord end, potentially outside the segment
    /// on a support query.
    chord_parameter: AlgebraicRootRepresentation,
    /// Determinant of the oriented circle tangent with the directed chord vector.
    tangent_cross: AlgebraicRootRepresentation,
    /// Dot product of the same unnormalized vectors, used with the determinant for tangent
    /// ordering.
    tangent_dot: AlgebraicRootRepresentation,
}

/// Two exact representations of the same oriented semicircle chart.
#[derive(Debug)]
enum BezierRepresentedCircleChordAngularParameter2 {
    /// Selected Bézier parameter recovered from the start and contact radials.
    Materialized(
        /// A scalar in the closed unit interval of the selected half-circle.
        BezierParameter2,
    ),
    /// Projective scalar sharing the chord-normal frame's normalization and contact radicals.
    Recursive(
        /// Numerator and denominator in the shared recursive quadratic field.
        RecursiveQuadraticProjectiveScalar,
    ),
}

/// Shared exact authority for scalar roots retained directly in one selected
/// algebraic fiber `F(alpha, u) = 0`.
///
/// This is the canonical representation for high-degree local curve
/// parameters.  It keeps the already selected root `alpha` and reduced
/// incidence once, while each scalar stores only its isolating interval and a
/// pointer to this authority.  It deliberately does not construct the global
/// norm of `u`.
#[derive(Clone, Debug)]
struct BezierAlgebraicSelectedFiberAuthority2 {
    /// Immutable incidence and base, with proof state shared across this fiber.
    data: triomphe::Arc<BezierAlgebraicSelectedFiberAuthorityData2>,
}

/// Source equation, selected base and shared work for isolating or comparing its fiber roots.
#[derive(Debug)]
struct BezierAlgebraicSelectedFiberAuthorityData2 {
    /// Equation in ascending powers of the retained base and the fiber coordinate.
    incidence: BivariatePolynomial,
    /// Selected base at which the incidence specializes.
    retained_parameter: BezierAlgebraicParameter2,
    /// Retained construction policy checked before reuse.
    policy: CurveContext,
    /// Reusable base enclosure after strict refinement with a limit of 64 steps.
    retained_refinement_64: once_cell::sync::OnceCell<triomphe::Arc<BezierParameter2>>,
    /// Strict proof or refutation of the polynomial identity F(t,t) = 0.
    /// A coefficient with undecided sign alone cannot populate this shared slot.
    incidence_has_parameter_diagonal: once_cell::sync::OnceCell<bool>,
    /// Lazily prepared local field and root-count state shared by refinements.
    root_refiner: Mutex<Option<Box<hypersolve::AlgebraicFiberRootRefiner>>>,
}

impl PartialEq for BezierAlgebraicSelectedFiberAuthorityData2 {
    /// Compare incidence, base selection and policy independently of warmed caches.
    fn eq(&self, other: &Self) -> bool {
        self.incidence == other.incidence
            && self.retained_parameter == other.retained_parameter
            && self.policy == other.policy
    }
}

impl PartialEq for BezierAlgebraicSelectedFiberAuthority2 {
    /// Recognize shared storage, then compare defining data.
    fn eq(&self, other: &Self) -> bool {
        triomphe::Arc::ptr_eq(&self.data, &other.data) || self.data == other.data
    }
}

/// One exact scalar root in a selected algebraic fiber.
///
/// The isolator selects one real root of the incidence specialized at `alpha`.
/// The root may generate a further algebraic extension of the base field.
/// Clones share the defining equation, selection and alternate proofs.
#[derive(Clone, Debug)]
pub(crate) struct BezierAlgebraicSelectedFiberParameter2 {
    /// Shared definition and alternate proofs of this scalar.
    data: triomphe::Arc<BezierAlgebraicSelectedFiberParameterData2>,
}

/// Exact local image of one selected-fiber scalar.
///
/// `relation` is the residual image after source components on which the
/// authored image equation vanishes identically have been saturated. The
/// removed factor remains explicit so the selected source root, rather than
/// an unrelated conjugate, decides whether the image is positive-dimensional.
#[derive(Debug)]
struct BezierSelectedPolynomialImage2 {
    /// Residual local image equation after removing identically vanishing source factors.
    relation: Option<BivariatePolynomial>,
    /// Optional global polynomial used to enumerate candidate image roots.
    global_schedule: Option<Vec<Real>>,
    /// Source equation for the removed component, tested against the selected root.
    identically_zero_source_factor: Option<BivariatePolynomial>,
    /// Whether projection returned an identically vanishing image relation.
    identically_zero_image_relation: bool,
}

/// Alternate exact representations proved equal to one selected fiber scalar.
#[derive(Default)]
struct BezierSelectedFiberRepresentations2 {
    /// Certified native scalar or univariate root equal to this fiber root.
    bezier: OnceLock<BezierParameter2>,
    /// Linear or quadratic tower representation selected against the isolator.
    projective: OnceLock<BezierRecursiveProjectiveParameter2>,
    /// Base and fiber coordinates imported into one selected polynomial field.
    /// Definition replay reconstructs this optional pair from the original fiber.
    selected_polynomial: OnceLock<[crate::selected_field::Value; 2]>,
}

impl std::fmt::Debug for BezierSelectedFiberRepresentations2 {
    /// Show alternate scalar representations and whether a selected-field pair has been retained.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("BezierSelectedFiberRepresentations2")
            .field("bezier", &self.bezier)
            .field("projective", &self.projective)
            .field(
                "selected_polynomial",
                &self.selected_polynomial.get().is_some(),
            )
            .finish()
    }
}

/// Root-specific evidence and construction provenance over a shared base authority.
#[derive(Clone, Debug)]
struct BezierAlgebraicSelectedFiberParameterData2 {
    /// Shared incidence and base for this root.
    authority: BezierAlgebraicSelectedFiberAuthority2,
    /// Isolating interval for the selected root, with its optional exact value.
    root: IsolatedRootInterval,
    /// Alternate scalar proofs shared by clones and certified refinements.
    representations: triomphe::Arc<BezierSelectedFiberRepresentations2>,
    /// Optional retained affine definition used for subsequent exact comparisons.
    affine_form: Option<triomphe::Arc<crate::CurvePointAffineForm2>>,
}

impl PartialEq for BezierAlgebraicSelectedFiberParameterData2 {
    /// Compare the defining fiber and root record, independent of alternate proofs.
    fn eq(&self, other: &Self) -> bool {
        self.authority == other.authority && self.root == other.root
    }
}

impl PartialEq for BezierAlgebraicSelectedFiberParameter2 {
    /// Recognize shared storage, then compare the fiber definition and selection.
    fn eq(&self, other: &Self) -> bool {
        triomphe::Arc::ptr_eq(&self.data, &other.data) || self.data == other.data
    }
}

/// Attach a known scalar to the selected fiber over the supplied algebraic root so replay
/// exercises the retained dependency.
#[cfg(test)]
pub(crate) fn exact_selected_fiber_parameter_for_test(
    retained_parameter: BezierAlgebraicParameter2,
    value: Real,
    policy: &CurveContext,
) -> BezierAlgebraicSelectedFiberParameter2 {
    BezierAlgebraicSelectedFiberAuthority2::exact_parameter(retained_parameter, value, policy)
        .unwrap()
}

/// Isolate `α⁹ = retained_constant` on `[0,1]`, then require one strict unit root of
/// `fiber_scale · u¹⁵ = α` with depth 512 and eight refinement steps. The global
/// projection would have degree 135.
#[cfg(test)]
pub(crate) fn degree_nine_selected_fiber_parameter_for_test(
    retained_constant: Real,
    fiber_scale: i32,
    policy: &CurveContext,
) -> BezierAlgebraicSelectedFiberParameter2 {
    let mut retained_coefficients = vec![Real::zero(); 10];
    retained_coefficients[0] = -retained_constant;
    retained_coefficients[9] = Real::one();
    let Classification::Decided(retained_polynomial) =
        BezierParameterPolynomial::try_new_power_basis_with_policy(retained_coefficients, policy)
            .unwrap()
    else {
        panic!("the degree-nine retained polynomial must construct");
    };
    let Classification::Decided(retained_interval) =
        BezierParameterInterval::try_new_with_policy(Real::zero(), Real::one(), policy).unwrap()
    else {
        panic!("the degree-nine retained interval must construct");
    };
    let Classification::Decided(retained) = BezierAlgebraicParameter2::try_isolate_with_policy(
        retained_polynomial,
        retained_interval,
        policy,
    )
    .unwrap() else {
        panic!("the degree-nine retained root must isolate");
    };

    // `fiber_scale * u^15 - alpha = 0` makes the global projection
    // degree 9*15=135, beyond the bounded degree-128 resultant and the
    // degree-eight quotient-ring fallback. The local selected fiber is
    // nevertheless a single exact positive root.
    let mut fiber = vec![Real::zero(); 16];
    fiber[15] = Real::from(fiber_scale);
    let incidence = BivariatePolynomial::new(vec![fiber, vec![Real::from(-1_i8)]]);
    let report = hypersolve::isolate_bivariate_fiber_roots_at_algebraic_parameter(
        &incidence,
        CurveResultantParameter::First,
        &parameter_representation(&retained, policy).unwrap(),
        &Real::zero(),
        &Real::one(),
        AlgebraicFiberRootIsolationConfig {
            max_subdivision_depth: 512,
            refinement_steps: 8,
        },
        hypersolve::PredicatePolicy::STRICT,
    );
    assert_eq!(report.status, AlgebraicFiberRootIsolationStatus::Isolated);
    let [root] = report.intervals.as_slice() else {
        panic!("the odd local fiber must have one unit-interval root");
    };
    BezierAlgebraicSelectedFiberAuthority2::new(incidence, retained, policy)
        .unwrap()
        .parameter(root.clone())
        .unwrap()
}

/// Select `α⁶⁵ = retained_constant` on `[0,1]` and retain `4u² = α`. The fixture supplies
/// `[0,1/2]` as the isolator of the nonnegative fiber root without running a second
/// isolation.
#[cfg(test)]
pub(crate) fn high_degree_quadratic_selected_fiber_parameter_for_test(
    retained_constant: Real,
    policy: &CurveContext,
) -> BezierAlgebraicSelectedFiberParameter2 {
    let mut coefficients = vec![Real::zero(); 66];
    coefficients[0] = -retained_constant;
    coefficients[65] = Real::one();
    let Classification::Decided(polynomial) =
        BezierParameterPolynomial::try_new_power_basis_with_policy(coefficients, policy).unwrap()
    else {
        panic!("the degree-65 retained carrier must construct")
    };
    let Classification::Decided(interval) =
        BezierParameterInterval::try_new_with_policy(Real::zero(), Real::one(), policy).unwrap()
    else {
        panic!("the degree-65 retained interval must construct")
    };
    let Classification::Decided(retained) =
        BezierAlgebraicParameter2::try_isolate_with_policy(polynomial, interval, policy).unwrap()
    else {
        panic!("the degree-65 retained root must isolate")
    };
    BezierAlgebraicSelectedFiberAuthority2::new(
        BivariatePolynomial::new(vec![
            vec![Real::zero(), Real::zero(), Real::from(4_i8)],
            vec![Real::from(-1_i8)],
        ]),
        retained.clone(),
        policy,
    )
    .unwrap()
    .parameter(IsolatedRootInterval {
        lower: Real::zero(),
        upper: (Real::one() / Real::from(2_i8)).unwrap(),
        exact_root: None,
        distinct_root_count: 1,
    })
    .unwrap()
}

/// Replay data for a selected circle cut by a horizontal or vertical
/// line. A contact supplies the branch sign of the square root. The
/// weight and both parameter selections must accompany each numerator.
#[derive(Debug)]
struct BezierAlgebraicCuspSemicircleAxisChordParameterMapSystem2 {
    /// Polynomial of the support parameter, or one for an exact scalar.
    incidence: BivariatePolynomial,
    /// Squared chord half-length times the square of the common weight.
    discriminant: BivariatePolynomial,
    /// Radial projection distinguishing the two diameter endpoints.
    diameter_side: BezierAlgebraicCuspTwoTermExpression2,
    /// Squared radius times the contact and frame weights for radial tests.
    radius_squared_denominator: BivariatePolynomial,
    /// Product of the normalized circle and support point weights.
    common_denominator: BivariatePolynomial,
    /// Center abscissa numerator at the common weight.
    center_x: BivariatePolynomial,
    /// Center ordinate numerator at the common weight.
    center_y: BivariatePolynomial,
    /// Contact abscissa numerator with its signed radical term.
    point_x: BezierAlgebraicCuspTwoTermExpression2,
    /// Contact ordinate numerator with its signed radical term.
    point_y: BezierAlgebraicCuspTwoTermExpression2,
    /// Selected parameter defining the circle frame on the first axis.
    cusp_parameter: BezierParameter2,
    /// Selected line witness on the second axis, independent of the frame.
    support_parameter: BezierParameter2,
    /// Oriented unit tangent selecting the order of the two roots.
    direction: BezierAlgebraicChordAxisDirection2,
}

/// Target-independent pair-field geometry of a selected-radial circle.
///
/// The first two axes are the two authored source-circle roots.  Center and
/// parameter-zero radial numerators share `denominator`; their radical terms
/// use the retained `branch*sqrt(discriminant)` sheet.  Keeping this compact
/// frame authoritative avoids rebuilding the circle-pair construction for
/// rational, analytic-parallel, and later chord targets.
#[derive(Debug)]
struct BezierSelectedRadialCircleFrameSystem2 {
    /// Joint root selection and original supports behind the generated center.
    pair_map: BezierAlgebraicCuspSemicirclePairParameterMap2,
    /// Similarity-free systems may reuse the pair map's canonical recursive
    /// base. A transformed frame has different coefficient polynomials and
    /// therefore must retain a distinct base allocation.
    canonical_pair_field: bool,
    /// Sign of the pair radical in world coordinates, negated by a reflection.
    branch: i8,
    /// Polynomial under the pair radical, zero for a tangency.
    discriminant: TrivariatePolynomial,
    /// Positive common divisor from the two center weights and squared separation.
    denominator: TrivariatePolynomial,
    /// Abscissa numerator of the selected intersection used as the new center.
    center_x: SquareRootExpression<TrivariatePolynomial>,
    /// Ordinate numerator on the same sheet as the abscissa.
    center_y: SquareRootExpression<TrivariatePolynomial>,
    /// Horizontal displacement numerator from the anchoring support center to the
    /// intersection.
    radial_x: SquareRootExpression<TrivariatePolynomial>,
    /// Vertical displacement numerator from the same support.
    radial_y: SquareRootExpression<TrivariatePolynomial>,
    /// Signed divisor taking the support displacement to a unit start direction.
    normal_denominator: Real,
}

/// Generic exact frame for a recursively authored selected-radial circle.
/// `center` and `unit_radial` are independently isolated algebraic coordinates
/// of the authored center and normalized parameter-zero direction. Keeping the
/// exact signed radius separate makes reversal and concentric scaling scalar
/// operations instead of new high-degree coordinate eliminants. Together with
/// the retained turn on the owning semicircle they define every circle
/// predicate without a fixed source-field rank.
#[derive(Clone, Debug, PartialEq)]
struct BezierRepresentedSelectedRadialCircleFrame2 {
    /// Cartesian center coordinates of the selected circle.
    center: [AlgebraicRootRepresentation; 2],
    /// Selected direction used with the signed radius to reconstruct the start radial.
    unit_radial: [AlgebraicRootRepresentation; 2],
    /// Signed multiplier from the unit direction to the start radial.
    signed_radius: Real,
}

/// Two world-space centers expressed over a strictly matched source center.
struct BezierRepresentedCommonSourceCenter2 {
    /// Selected untransformed x and y roots shared by both centers.
    sources: Vec<AlgebraicRootRepresentation>,
    /// Affine components of each source-to-world similarity, in operand order.
    transforms: [[Real; 6]; 2],
}

/// A center selected on an authored support circle and its relation to the other operand.
struct BezierRepresentedAuthoredCenterRelation2 {
    /// Squared radius of the transformed support, hence the squared distance between centers.
    distance_squared: Real,
    /// Map of the original intersection defining the selected center.
    pair_map: BezierAlgebraicCuspSemicirclePairParameterMap2,
    /// Selected branch of that intersection.
    pair_contact: BezierAlgebraicCuspSemicirclePairContact2,
    /// Whether the selected-center candidate is the first current operand.
    candidate_first: bool,
    /// Whether the source radial belongs to the first original support.
    radial_support_first: bool,
    /// Whether the matching parent circle is the first original support.
    center_support_first: bool,
    /// Divisor normalizing the retained radial in its source frame.
    normal_denominator: Real,
    /// Optional map from the source frame to the candidate frame.
    source_similarity: Option<Similarity2>,
    /// True when the matching center and start direction permit reuse of angular parameters.
    direct_parameter_evidence: bool,
}

/// An accepted location and its exact ordering evidence on one selected semicircle.
struct BezierRepresentedCircleContactParameterEvidence2 {
    /// Endpoint or interior classification on this half-circle.
    location: BezierAlgebraicCuspSemicircleContactLocation2,
    /// Parameter representation used to compare subsequent cuts on the same chart.
    parameter: BezierRepresentedCircleContactParameterData2,
}

/// Result of replaying a tangent from its authored center relation.
enum BezierRepresentedAuthoredTangent2 {
    /// The contact lies on both retained halves.
    Contact {
        /// Location and chart evidence on both operands in query order.
        parameters: [BezierRepresentedCircleContactParameterEvidence2; 2],
        /// Authored point reusable without reconstructing the contact coordinates.
        point: Option<CurvePoint2>,
    },
    /// The supporting circles touch outside at least one selected half.
    OutsideRetainedHalf,
}

/// Provenance of a circle frame whose center was selected at a circle-pair contact.
struct BezierSelectedRadialCircleFrameSource2<'a> {
    /// Selected radial construction with its normalization divisor.
    frame: &'a BezierSelectedRadialFrameData2,
    /// Map owning the source contact and both supporting circles.
    pair_map: &'a BezierAlgebraicCuspSemicirclePairParameterMap2,
    /// Branch supplying the selected center.
    pair_contact: &'a BezierAlgebraicCuspSemicirclePairContact2,
    /// True when the radial belongs to the first support in the pair.
    support_first: bool,
    /// Optional transport applied after the source contact was selected.
    similarity: Option<Similarity2>,
}

/// Three-axis exact incidence for a rational curve against a circle whose
/// center and start radial are one retained contact of two selected circles.
/// The first two axes are the original circle-center roots and the third is
/// the rational curve parameter.  `incidence_projection` is squared only for
/// candidate enumeration; every accepted root is replayed against the signed
/// one-radical `incidence` expression.
#[derive(Debug)]
struct BezierSelectedRadialCircleRationalSystem2 {
    /// Supplies the first two selected parameters in the original support order.
    pair_map: BezierAlgebraicCuspSemicirclePairParameterMap2,
    /// World-space sheet used when replaying the circle-pair radical.
    branch: i8,
    /// Radicand shared by the center and radial direction after transport.
    discriminant: TrivariatePolynomial,
    /// Squared distance minus radius squared after clearing the common weight.
    incidence: SquareRootExpression<TrivariatePolynomial>,
    /// Norm over the pair radical. Its roots can also belong to the opposite sheet.
    incidence_projection: TrivariatePolynomial,
    /// Turn-adjusted radial cross product, positive in the selected interior.
    selected_half_plane: SquareRootExpression<TrivariatePolynomial>,
    /// Projection onto the start radial, positive at the start and negative at the
    /// end.
    diameter: SquareRootExpression<TrivariatePolynomial>,
    /// Squared radius times the positive factor used for the diameter projection.
    radius_squared_denominator: TrivariatePolynomial,
    /// Oriented circle tangent crossed with the rational target tangent, up to
    /// positive scale.
    tangent_cross: SquareRootExpression<TrivariatePolynomial>,
    /// Signed angular velocity `cross(Q-C,Q')`. Its exact zeros partition a
    /// coincident rational-circle component into monotone parameter cells.
    angular_tangent: SquareRootExpression<TrivariatePolynomial>,
}

/// Minimal-degree direct pair-radial backend for the authoritative recursive
/// circle/analytic-parallel kernel. It enumerates and replays the common
/// two-root case without independently materializing frame coordinates; the
/// owning recursive system handles components and every higher carrier.
#[derive(Debug)]
struct BezierDirectPairRadialParallelFastPath2 {
    /// Root pair defining the circle center and anchoring the first two tensor axes.
    pair_map: BezierAlgebraicCuspSemicirclePairParameterMap2,
    /// Sheet of the transformed pair contact, including any reversal by reflection.
    branch: i8,
    /// First radicand, shared by the selected center and radial.
    pair_discriminant: TrivariatePolynomial,
    /// Second radicand, the squared homogeneous source tangent on the target axis.
    candidate_speed_squared: TrivariatePolynomial,
    /// Circle residual on the selected pair sheet and positive source-speed sheet.
    incidence: TwoSquareRootExpression<TrivariatePolynomial>,
    /// Eliminate the target speed root first while retaining the pair radical.
    incidence_candidate_norm: SquareRootExpression<TrivariatePolynomial>,
    /// Eliminate both radicals for scheduling. Every candidate needs signed replay.
    incidence_projection: TrivariatePolynomial,
    /// Turn-adjusted cross product with the start radial after clearing both weights.
    selected_half_plane: TwoSquareRootExpression<TrivariatePolynomial>,
    /// Scaled dot product of the start radial with the displacement to the parallel.
    diameter: TwoSquareRootExpression<TrivariatePolynomial>,
    /// Squared radius at the same positive scale as the diameter on regular visits.
    radius_squared_denominator: TwoSquareRootExpression<TrivariatePolynomial>,
    /// Cross with the source tangent. The normal displacement cancels from this sign.
    tangent_cross_source: SquareRootExpression<TrivariatePolynomial>,
    /// Dot with the source tangent including the positive speed factor needed for
    /// addition.
    tangent_dot_source: TwoSquareRootExpression<TrivariatePolynomial>,
    /// Univariate source weight for rejecting poles before classifying a candidate.
    target_weight: Vec<Real>,
    /// Univariate squared tangent numerator for excluding undefined unit normals.
    target_speed_squared: Vec<Real>,
}

/// Rank-independent exact incidence of a represented selected-circle frame
/// with one rational Bezier.  Only the center coordinates participate in
/// candidate projection; the unit radial is retained in `frame` and enters
/// angular predicates after an incidence root has survived exact replay.
#[derive(Debug)]
struct BezierRepresentedCircleRationalSystem2 {
    /// Full selection retained for angular tests once incidence has been established.
    frame: BezierRepresentedSelectedRadialCircleFrame2,
    /// Independent center roots before the final rational-curve parameter axis.
    sources: Vec<AlgebraicRootRepresentation>,
    /// Squared radial residual multiplied by the square of the target weight.
    incidence: DenseTensorPolynomial,
    /// Negative turn times the radial–tangent dot product in a positive weight chart.
    tangent_cross: DenseTensorPolynomial,
}

/// Cold angular partition for a rational curve already proved to lie on a
/// rank-independent represented circle. The discrete intersection fast path
/// deliberately omits the unit-radial axes; they are joined only after its
/// incidence has proved identically zero.
#[derive(Debug)]
struct BezierRepresentedCircleRationalComponentSystem2 {
    /// Selected roots spanning both center and unit radial coordinates.
    sources: Vec<AlgebraicRootRepresentation>,
    /// Signed radial cross product that selects the closed half when nonnegative.
    selected_half_plane: DenseTensorPolynomial,
    /// Start radial dotted with the displacement, scaled by the positive target
    /// weight.
    diameter: DenseTensorPolynomial,
    /// Squared radius times the target weight for normalized angular comparisons.
    radius_squared_denominator: DenseTensorPolynomial,
    /// Radial cross tangent numerator whose zeros split the angular sweep.
    angular_tangent: DenseTensorPolynomial,
    /// Proved diameter cuts on a short quadratic arc. An empty list proves no cut.
    /// None leaves the tensor projection responsible for finding them.
    quadratic_selected_parameters: Option<Vec<BezierParameter2>>,
}

/// One exact finite interior inverse chart for a retained rational quadratic,
/// together with the represented selected-circle frame needed to evaluate its
/// two antipodal boundary points.
#[derive(Debug)]
struct BezierRepresentedQuadraticConicInverse2 {
    /// Isolated center coordinates used to build both diameter endpoints.
    center: [AlgebraicRootRepresentation; 2],
    /// Reference direction before applying the signed radius and antipodal choice.
    unit_radial: [AlgebraicRootRepresentation; 2],
    /// Multiplier from that reference to the parameter-zero displacement.
    signed_radius: Real,
    /// Dual linear form for twice the last homogeneous control coordinate.
    numerator: [Real; 3],
    /// Middle dual coordinate plus twice the last. Evaluate only for an interior
    /// inverse.
    denominator: [Real; 3],
}

impl BezierRepresentedCircleRationalComponentSystem2 {
    /// Isolate candidate zeros in the finite range. A box proof or direct sign at the
    /// selected tuple must exclude roots belonging only to algebraic conjugates.
    /// Preserve non-discrete projections. Stop on refused candidate-box
    /// storage before a direct sign query.
    fn parameters(
        &self,
        polynomial: &DenseTensorPolynomial,
        range: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierAlgebraicFiberProjection2>> {
        let projection = decided!(
            selected_dense_last_axis_parameters(
                polynomial,
                &self.sources,
                SelectedThirdAxisDomain2::Finite(range),
                policy,
            )?,
            Ok
        );
        let BezierAlgebraicFiberProjection2::Parameters(candidates) = projection else {
            return Ok(Classification::Decided(projection));
        };

        // Dense elimination projects every algebraic conjugate of the frame
        // sources. Only candidates that replay to zero on the authored tuple
        // are component boundaries; admitting the other conjugate roots
        // would subdivide a regular overlap into fictitious monotone cells.
        let mut retained = Vec::with_capacity(candidates.len());
        for candidate in candidates {
            match decided!(
                projected_selected_dense_candidate_box_incidence(
                    polynomial,
                    &self.sources,
                    &candidate,
                    64,
                    64,
                ),
                Ok
            ) {
                Some(BezierDenseCandidateBoxIncidence2::Root(_)) => {
                    retained.push(candidate);
                    continue;
                }
                Some(BezierDenseCandidateBoxIncidence2::Disjoint(_)) => continue,
                None => {}
            }
            match self.sign(polynomial, &candidate, policy)? {
                Classification::Decided(RealSign::Zero) => retained.push(candidate),
                Classification::Decided(RealSign::Positive | RealSign::Negative) => {}
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
        Ok(Classification::Decided(
            BezierAlgebraicFiberProjection2::Parameters(retained),
        ))
    }

    /// Append the target visit as the final selected axis before signing a component
    /// equation at this frame.
    fn sign(
        &self,
        polynomial: &DenseTensorPolynomial,
        parameter: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        let mut selected = Vec::with_capacity(self.sources.len() + 1);
        selected.extend(self.sources.iter().cloned());
        selected.push(match parameter {
            BezierParameter2::Exact(parameter) => {
                AlgebraicRootRepresentation::from_exact_value(parameter)?
            }
            BezierParameter2::Algebraic(parameter) => parameter_representation(parameter, policy)?,
        });
        dense_polynomial_tuple_sign(polynomial, &selected, policy)
    }

    /// A finite rational quadratic with one common weight sign traces one
    /// regular circle arc shorter than a semicircle. Its selected-half
    /// predicate therefore has no interior root when the endpoint signs
    /// agree and exactly one when they differ. The latter is retained through
    /// a linear projective conic inverse, avoiding a degree-multiplied global
    /// projection and any approximate construction decision.
    fn quadratic_selected_parameters(
        &self,
        inverse: &BezierRepresentedQuadraticConicInverse2,
        range: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<BezierParameter2>>> {
        let (lower, upper) = range
            .scalar_endpoints()
            .ok_or(CurveError::InvalidCurveParameter)?;
        let zero = BezierParameter2::Exact(lower.clone());
        let one = BezierParameter2::Exact(upper.clone());
        let lower_sign = decided!(self.sign(&self.selected_half_plane, &zero, policy)?, Ok);
        let upper_sign = decided!(self.sign(&self.selected_half_plane, &one, policy)?, Ok);
        if lower_sign == RealSign::Zero && upper_sign == RealSign::Zero {
            return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
        }
        if lower_sign == RealSign::Zero {
            return Ok(Classification::Decided(vec![zero]));
        }
        if upper_sign == RealSign::Zero {
            return Ok(Classification::Decided(vec![one]));
        }
        if lower_sign == upper_sign {
            return Ok(Classification::Decided(Vec::new()));
        }

        inverse
            .interior_parameter(policy)
            .map(|parameter| parameter.map(|parameter| vec![parameter]))
    }
}

/// Retains the interior projective inverse chart for a rational quadratic.
/// In the homogeneous control frame `H0,H1,H2`, a conic point's dual
/// coordinates are proportional to `((1-t)^2, 2t(1-t), t^2)`, giving
/// `t=2c2/(c1+2c2)`. Its denominator is nonzero for every interior `t`;
/// target endpoints are handled before this construction is needed.
fn represented_quadratic_conic_inverse(
    frame: &BezierRepresentedSelectedRadialCircleFrame2,
    controls: &[[Real; 3]; 3],
) -> BezierRepresentedQuadraticConicInverse2 {
    let cross = |first: &[Real; 3], second: &[Real; 3]| {
        [
            &first[1] * &second[2] - &first[2] * &second[1],
            &first[2] * &second[0] - &first[0] * &second[2],
            &first[0] * &second[1] - &first[1] * &second[0],
        ]
    };
    let dual = [
        cross(&controls[1], &controls[2]),
        cross(&controls[2], &controls[0]),
        cross(&controls[0], &controls[1]),
    ];
    let two = Real::from(2_i8);
    BezierRepresentedQuadraticConicInverse2 {
        center: frame.center.clone(),
        unit_radial: frame.unit_radial.clone(),
        signed_radius: frame.signed_radius.clone(),
        numerator: std::array::from_fn(|axis| &two * &dual[2][axis]),
        denominator: std::array::from_fn(|axis| &dual[1][axis] + &two * &dual[2][axis]),
    }
}

/// Constructs `(a*x+b*y+c)/(d*x+e*y+f)` directly in the compositum of two
/// selected algebraic roots. Eliminating the affine relation before
/// interpolation keeps the final degree at `deg(x)*deg(y)`; independently
/// materializing numerator and denominator would square that degree and lose
/// their shared-source correlation. A refused square-free row stops
/// construction before any refinement of the source isolators.
fn represented_biaffine_ratio(
    x: &AlgebraicRootRepresentation,
    y: &AlgebraicRootRepresentation,
    numerator: &[Real; 3],
    denominator: &[Real; 3],
) -> Classification<AlgebraicRootRepresentation> {
    decided!(crate::policy::decided_after_work(()));
    if !x.is_valid() || !y.is_valid() {
        return Classification::Uncertain(UncertaintyReason::Unsupported);
    }
    let x_degree = x.polynomial_coefficients.len().saturating_sub(1);
    let y_degree = y.polynomial_coefficients.len().saturating_sub(1);
    if x_degree == 0 || y_degree == 0 {
        return Classification::Uncertain(UncertaintyReason::Unsupported);
    }

    // For output `u`, the inverse relation is
    //
    //   (u*d-a)x + (u*e-b)y + (u*f-c) = 0.
    //
    // Eliminating x analytically gives
    // `A(u)^m P(-(B(u)y+C(u))/A(u))`; its resultant with Q(y)
    // is the exact output eliminant, including degree-drop specializations.
    let a = BivariatePolynomial::new(vec![vec![-numerator[0].clone(), denominator[0].clone()]]);
    let negative_tail = BivariatePolynomial::new(vec![
        vec![numerator[2].clone(), -denominator[2].clone()],
        vec![numerator[1].clone(), -denominator[1].clone()],
    ]);
    let powers = |base: &BivariatePolynomial| {
        let mut values = Vec::with_capacity(x_degree + 1);
        values.push(BivariatePolynomial::new(vec![vec![Real::one()]]));
        for exponent in 1..=x_degree {
            values.push(bivariate_multiply(&values[exponent - 1], base));
        }
        values
    };
    let negative_tail_powers = powers(&negative_tail);
    let a_powers = powers(&a);
    let mut eliminated_x = BivariatePolynomial::new(vec![vec![Real::zero()]]);
    for (x_power, coefficient) in x.polynomial_coefficients.iter().enumerate() {
        let term = bivariate_multiply(
            &negative_tail_powers[x_power],
            &a_powers[x_degree - x_power],
        );
        eliminated_x = bivariate_add(&eliminated_x, &bivariate_scale(term, coefficient));
    }
    let y_constraint = BivariatePolynomial::new(
        y.polynomial_coefficients
            .iter()
            .cloned()
            .map(|coefficient| vec![coefficient])
            .collect(),
    );
    let report = resultant_bivariate_polynomial_system_complete(
        &eliminated_x,
        &y_constraint,
        CurveResultantParameter::Second,
        CurveIntersectionResultantConfig {
            min_precision: hypersolve::PredicatePolicy::MAX_REFINEMENT_PRECISION,
            max_resultant_degree: MAX_PARALLEL_INTERSECTION_RESULTANT_DEGREE,
        },
    );
    if report.status != CurveIntersectionResultantStatus::Constructed {
        return Classification::Uncertain(match report.status {
            CurveIntersectionResultantStatus::StorageUnavailable => {
                UncertaintyReason::StorageUnavailable
            }
            CurveIntersectionResultantStatus::BudgetExhausted => UncertaintyReason::BudgetExhausted,
            CurveIntersectionResultantStatus::UndecidedCoefficient => UncertaintyReason::Predicate,
            _ => UncertaintyReason::Unsupported,
        });
    }
    let Some(coefficients) = decided!(square_free_projection(report.resultant_coefficients)) else {
        return Classification::Uncertain(UncertaintyReason::Unsupported);
    };

    let affine_interval = |first: &AlgebraicRootRepresentation,
                           second: &AlgebraicRootRepresentation,
                           coefficients: &[Real; 3]| {
        let mut value = RealInterval {
            lower: coefficients[2].clone(),
            upper: coefficients[2].clone(),
        };
        for (source, scale) in [(first, &coefficients[0]), (second, &coefficients[1])] {
            let source = RealInterval {
                lower: source.interval.lower.clone(),
                upper: source.interval.upper.clone(),
            };
            let scale = RealInterval {
                lower: scale.clone(),
                upper: scale.clone(),
            };
            value = value.add(&source.multiply(&scale)?);
        }
        Some(value)
    };
    let mut last_reason = UncertaintyReason::Predicate;
    for refinement_steps in [0_usize, 4, 8, 16, 32, 64, 128, 256, 512] {
        decided!(crate::policy::decided_after_work(()));
        let x = decided!(refine_source_bounds(x, refinement_steps));
        let y = decided!(refine_source_bounds(y, refinement_steps));
        let (Some(numerator), Some(denominator)) = (
            affine_interval(&x, &y, numerator),
            affine_interval(&x, &y, denominator),
        ) else {
            continue;
        };
        let Some(interval) = numerator.divide(&denominator) else {
            continue;
        };
        match represented_univariate_coordinate(&coefficients, &interval.lower, &interval.upper, &x)
        {
            Classification::Decided(parameter) => return Classification::Decided(parameter),
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                return Classification::Uncertain(reason);
            }
            Classification::Uncertain(reason) => last_reason = reason,
        }
    }
    Classification::Uncertain(last_reason)
}

impl BezierRepresentedQuadraticConicInverse2 {
    /// Recovers the unique selected-diameter crossing on a common-sign
    /// rational quadratic. Each intermediate construction combines at most
    /// two already isolated algebraic values, avoiding one high-rank tensor
    /// eliminant while retaining exact singleton-root evidence throughout.
    /// An exterior inverse belongs to the supporting conic only. Try the
    /// other end of the diameter unless a resource refusal stopped the solve.
    fn interior_parameter(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierParameter2>> {
        use crate::policy::classify_result_with_work;
        let strict = policy.strict_counterpart();
        let candidate =
            |endpoint_sign: Real| -> CurveResult<Classification<Option<BezierParameter2>>> {
                let radial_scale = &self.signed_radius * &endpoint_sign;
                let coordinate = |axis: usize| {
                    represented_affine_coordinate(
                        &[
                            (&self.center[axis], &Real::one()),
                            (&self.unit_radial[axis], &radial_scale),
                        ],
                        &Real::zero(),
                    )
                };
                let x = decided!(coordinate(0), Ok);
                let y = decided!(coordinate(1), Ok);
                let parameter = decided!(
                    represented_biaffine_ratio(&x, &y, &self.numerator, &self.denominator),
                    Ok
                );
                // The opposite diameter endpoint may invert outside the
                // authored arc. Only a proved interior root may be clipped
                // to the unit interval by the bounded parameter importer.
                let after_zero = decided!(
                    represented_order_to_real(&parameter, &Real::zero(), &strict),
                    Ok
                );
                let before_one = decided!(
                    represented_order_to_real(&parameter, &Real::one(), &strict),
                    Ok
                );
                if !after_zero.is_gt() || !before_one.is_lt() {
                    return Ok(Classification::Decided(None));
                }
                Ok(represented_strict_interior_bezier_parameter(&parameter)?.map(Some))
            };
        let mut last_reason = UncertaintyReason::Predicate;
        for endpoint_sign in [Real::one(), Real::from(-1_i8)] {
            match classify_result_with_work(|| candidate(endpoint_sign))? {
                Classification::Decided(Some(parameter)) => {
                    return Ok(Classification::Decided(parameter));
                }
                Classification::Decided(None) => {}
                Classification::Uncertain(reason) if reason.is_resource_failure() => {
                    return Ok(Classification::Uncertain(reason));
                }
                Classification::Uncertain(reason) => last_reason = reason,
            }
        }
        Ok(Classification::Uncertain(last_reason))
    }
}

/// One exact value `R + A*sqrt(S)` over a rank-independent represented
/// selected-circle frame and one analytic-parallel parameter. `S` is the
/// target source-speed square and its positive square root is procedural:
/// candidate isolation may square this expression, but every admitted root is
/// replayed on the authored positive sheet.
#[derive(Clone, Debug)]
struct BezierRepresentedCircleParallelExpression2 {
    /// Term independent of the positive source speed root.
    rational: DenseTensorPolynomial,
    /// Coefficient multiplied by that root when restoring the selected normal.
    radical: DenseTensorPolynomial,
}

/// Rank-independent selected-circle/analytic-parallel authority.
///
/// The represented center and start unit radial occupy only the algebraic
/// axes they actually require; the last tensor axis is the target Bezier
/// parameter. Multiplication by the positive factor `W^2*sqrt(S)` removes all
/// target divisions without changing a predicate sign. This leaves exactly
/// one procedural target-speed radical, even when the circle center and chord
/// normal came from unrelated endpoint fields.
#[derive(Debug)]
struct BezierRepresentedCircleParallelSystem2 {
    /// Selected roots spanning the represented center and unit direction.
    sources: Vec<AlgebraicRootRepresentation>,
    /// Squared incidence equation for finding candidates on either speed sheet.
    projection: DenseTensorPolynomial,
    /// Original circle residual for rejecting the conjugate normal after projection.
    circle: BezierRepresentedCircleParallelExpression2,
    /// Turn-adjusted cross product with the start radial on the positive speed sheet.
    selected_half_plane: BezierRepresentedCircleParallelExpression2,
    /// Projection onto the start radial at the same scale as the squared radius.
    diameter: BezierRepresentedCircleParallelExpression2,
    /// Squared radius multiplied by W²√S for a target with weight W and squared speed
    /// numerator S.
    radius_squared_denominator: BezierRepresentedCircleParallelExpression2,
    /// Circle tangent crossed with the source tangent before derivative orientation
    /// is applied.
    tangent_cross_source: DenseTensorPolynomial,
    /// Circle tangent dotted with the source tangent at the positive speed scale.
    tangent_dot_source: BezierRepresentedCircleParallelExpression2,
    /// Squared homogeneous tangent length defining the unit normal's positive
    /// radical.
    speed_squared: DenseTensorPolynomial,
    /// Source denominator, required to be nonzero even at a projected root.
    weight: DenseTensorPolynomial,
}

/// Shared represented-center construction for analytic circle incidence.
///
/// Candidate enumeration depends only on the center. Full represented-circle
/// topology appends the selected unit radial to the same affine tensor basis,
/// while recursive frames may use the smaller center-only projection merely
/// as a root schedule and replay every candidate in their retained tower.
struct BezierRepresentedCenterParallelSystem2 {
    /// Independent root selections before the target axis, shared by all frame
    /// coordinates.
    sources: Vec<AlgebraicRootRepresentation>,
    /// Center components followed, when requested, by the unit radial components.
    coordinates: Vec<DenseTensorPolynomial>,
    /// Norm of the residual over the speed radical. Roots alone do not prove
    /// incidence.
    projection: DenseTensorPolynomial,
    /// Residual before eliminating the positive source speed, with the source weight
    /// cleared.
    circle: BezierRepresentedCircleParallelExpression2,
    /// Source abscissa numerator minus the center abscissa times the source weight.
    radial_x: DenseTensorPolynomial,
    /// Source ordinate numerator relative to the same center and weight.
    radial_y: DenseTensorPolynomial,
    /// Negated vertical tangent numerator times the signed left offset.
    normal_x: DenseTensorPolynomial,
    /// Horizontal tangent numerator times the signed left offset.
    normal_y: DenseTensorPolynomial,
    /// Horizontal homogeneous tangent numerator before normalization.
    tangent_x: DenseTensorPolynomial,
    /// Vertical homogeneous tangent numerator in the same parameter direction.
    tangent_y: DenseTensorPolynomial,
    /// Sum of squared tangent numerators used to normalize the signed displacement.
    speed_squared: DenseTensorPolynomial,
    /// Target weight W, equal to one for an unweighted polynomial span.
    weight: DenseTensorPolynomial,
    /// W² clears source denominators without changing signs on a finite chart.
    weight_squared: DenseTensorPolynomial,
}

/// One expression A(t)+B(t)*sqrt(S(t)) over a retained quadratic field.
/// Related expressions share S; enumeration and replay share the exact norm
/// A²-B²S only when requested. Every admitted parameter still replays the
/// authored positive root, independently of that squared equation.
#[derive(Clone, Debug)]
struct BezierRecursiveQuadraticParallelExpression2 {
    /// Power coefficients of the term independent of the positive speed root.
    rational: Vec<RecursiveQuadraticValue>,
    /// Power coefficients multiplying the positive speed root.
    radical: Vec<RecursiveQuadraticValue>,
    /// The radicand belongs to the expression. Related predicates share it,
    /// so a caller cannot replay the expression with another speed sheet.
    speed_squared: triomphe::Arc<[RecursiveQuadraticValue]>,
    /// Successful exact arithmetic only; no policy-dependent sign is cached.
    squared_magnitude: triomphe::Arc<OnceLock<Vec<RecursiveQuadraticValue>>>,
}

/// Arbitrary-depth retained circle/analytic-parallel authority.
///
/// The center and parameter-zero radial retain their shared recursive field.
/// Global enumeration eliminates only the final target parameter. Replay can
/// keep local polynomial roots in that field; native candidates embed as a
/// base axis with a positive speed root. Both routes preserve the authored
/// speed sheet without independently materializing Cartesian coordinates.
#[derive(Debug)]
struct BezierRecursiveCircleTargetSystem2 {
    /// Coefficient field shared by the circle center and radial witness.
    field: RecursiveQuadraticField,
    /// Dense base whose selected source axes interpret the last-axis projection.
    base: triomphe::Arc<RecursiveQuadraticBaseField>,
    /// Specialized projection and replay data when the radial comes from a supported pair.
    direct_pair_fast_path: Option<triomphe::Arc<BezierDirectPairRadialParallelFastPath2>>,
    /// Rational-curve incidence is the zero-distance specialization with an
    /// exact unit procedural speed. It neither adjoins nor divides by the
    /// target derivative norm, preserving singular rational contacts.
    unit_target_speed: bool,
    /// Dense incidence projection for candidate enumeration when constructed.
    projection: Option<DenseTensorPolynomial>,
    /// Lazily specialized last-axis polynomial at the selected base roots.
    incidence_univariate: OnceLock<BezierSelectedDenseLastAxisUnivariate2>,
    /// Cached candidate schedule for the represented-center specialization.
    represented_center_schedule: OnceLock<BezierRepresentedCenterParallelSchedule2>,
    /// Unsquared circle equation evaluated on the selected positive-speed sheet.
    circle: BezierRecursiveQuadraticParallelExpression2,
    /// Sign selecting the retained semicircle, with zero on its diameter.
    selected_half_plane: BezierRecursiveQuadraticParallelExpression2,
    /// Signed radial projection distinguishing the start and end on the diameter.
    diameter: BezierRecursiveQuadraticParallelExpression2,
    /// Homogeneous scale paired with the diameter projection in radial parameter comparisons.
    radius_squared_denominator: BezierRecursiveQuadraticParallelExpression2,
    /// Polynomial for the oriented tangent cross relation before target-speed scaling.
    tangent_cross_source: Vec<RecursiveQuadraticValue>,
    /// Tangent dot relation carrying a positive target-speed factor.
    tangent_dot_source: BezierRecursiveQuadraticParallelExpression2,
    /// Homogeneous target denominator checked before evaluating a candidate.
    weight: Vec<RecursiveQuadraticValue>,
}

/// Embedding of one isolated analytic-curve parameter into the selected
/// circle's recursive coefficient tower.  Existing positive quadratic
/// generators are replayed over the enlarged dense base in their original
/// order; the target parameter therefore stays independent until the exact
/// authored-sheet incidence accepts it.
struct BezierRecursiveQuadraticTargetEmbedding2 {
    /// Rebased coefficient tower with the selected target axis available.
    field: RecursiveQuadraticField,
    /// Target-axis indeterminate lifted into that tower at the selected root.
    parameter: RecursiveQuadraticValue,
    /// Checked axis and radical correspondences for coefficient transport.
    rebase: RecursiveQuadraticRebase,
    /// Axis of the target selection, which can coincide with an existing source axis.
    target_axis: usize,
}

/// One retained chord support and rational target over the endpoints' least
/// shared recursive quadratic field. Linear and quadratic incidence roots
/// stay in that local projective field; only higher-degree targets use dense
/// projection for enumeration. Every candidate is replayed on the authored
/// endpoint sheet before finite containment or tangent orientation becomes
/// topology evidence.
#[derive(Debug)]
struct BezierRecursiveProjectiveChordRationalSystem2 {
    /// Shared field interpreting the homogeneous coefficients and line incidence.
    field: RecursiveQuadraticField,
    /// Finite endpoints are retained only when incidence already uses their
    /// field. A chord with an older authoritative support clips candidates
    /// through its point classifier instead of importing unrelated boundary
    /// fields eagerly.
    start: Option<BezierRecursiveQuadraticProjectivePoint2>,
    /// Traversal end in the same field as start when finite endpoint coordinates were imported.
    end: Option<BezierRecursiveQuadraticProjectivePoint2>,
    /// Power coefficients of the rational span’s homogeneous x numerator.
    source_x: Vec<RecursiveQuadraticValue>,
    /// Power coefficients of the rational span’s homogeneous y numerator.
    source_y: Vec<RecursiveQuadraticValue>,
    /// Shared denominator polynomial in the rational source parameter.
    source_weight: Vec<RecursiveQuadraticValue>,
    /// Sign available from a denominator proof over the unit chart, used for oriented replay.
    source_weight_sign: Option<RealSign>,
    /// Line equation pulled back along the rational span. Its roots still require finite-domain clipping.
    incidence: Vec<RecursiveQuadraticValue>,
    /// Polynomial comparing the chord direction with the rational tangent numerator.
    tangent_cross: Vec<RecursiveQuadraticValue>,
    /// Sign converting a perpendicular coordinate difference to line incidence at an axis preimage.
    affine_preimage_incidence_factor_sign: Option<RealSign>,
    /// Orientation correction for converting an incidence derivative sign to a tangent cross sign.
    tangent_from_incidence_derivative_sign: Option<RealSign>,
}

/// One retained chord support and analytic parallel target over the
/// endpoints' least shared recursive quadratic field. The target source-speed
/// root remains procedural and positive; projection only enumerates target
/// parameters, while exact replay owns incidence, finite containment, and
/// tangent orientation.
#[derive(Debug)]
struct BezierRecursiveProjectiveChordParallelSystem2 {
    /// Shared endpoint field for the chord direction and target coefficients.
    field: RecursiveQuadraticField,
    /// Selected base axes for projection and interval refinement.
    base: triomphe::Arc<RecursiveQuadraticBaseField>,
    /// Global elimination is a demand-driven fallback. Local roots retain
    /// their selected coefficient field and leave this cache empty.
    projection: OnceLock<DenseTensorPolynomial>,
    /// Unsquared support-line equation on the target’s authored normal sheet.
    incidence: BezierRecursiveQuadraticParallelExpression2,
    /// Target source weight polynomial for excluding poles during replay.
    source_weight: Vec<RecursiveQuadraticValue>,
    /// Oriented cross product numerator for the chord and source tangent.
    tangent_cross: Vec<RecursiveQuadraticValue>,
    /// Dot product numerator for the chord and source tangent.
    tangent_dot: Vec<RecursiveQuadraticValue>,
    /// Selected-axis differences from the two finite chord endpoints.  The
    /// monotone root authority first clips through exact geometric envelopes
    /// and constructs these substantially larger expressions only when that
    /// certificate overlaps an endpoint.
    coordinate_differences: Option<[BezierRecursiveQuadraticParallelExpression2; 2]>,
}

/// Evidence available when deciding whether a candidate satisfies the authored parallel equation.
#[derive(Clone, Copy)]
enum BezierRecursiveParallelCandidateEvidence2<'a> {
    /// Local isolation, including certified deflation, proves the selected
    /// norm vanishes. The caller has certified positive speed on the domain;
    /// the unsquared component signs must still select the authored sheet.
    SelectedNorm,
    /// The discrete global projection supplied this parameter for subsequent sheet replay.
    Projected(
        /// Original projection used to verify candidate relations on the selected base.
        &'a DenseTensorPolynomial,
    ),
    /// Check the unsquared relation directly, including candidates from a residual projection.
    Replay,
}

/// Coefficient enclosures for repeated sign tests on one chord/parallel incidence.
#[derive(Debug)]
struct BezierRecursiveProjectiveChordParallelIntervalSystem2 {
    /// Intervals for the speed-independent coefficients in ascending power order.
    incidence_rational: Vec<RealInterval>,
    /// Intervals for the coefficients multiplying the positive speed.
    incidence_radical: Vec<RealInterval>,
    /// Polynomial enclosures whose nonnegative square root bounds the speed.
    speed_squared: Vec<RealInterval>,
    /// Dyadic precision exponent for coefficient bounds, parameter enclosures and square roots.
    precision: i32,
}

/// Fixed-distance incidence from one recursively retained analytic-parallel
/// point. The center parameter and its positive speed remain in `field`; only
/// the independent candidate parameter is projected and every norm root is
/// replayed against the authored candidate-speed sheet.
#[derive(Debug)]
struct BezierRecursiveFixedDistanceSystem2 {
    /// Coefficient tower retaining the selected center parameter and its dependencies.
    field: RecursiveQuadraticField,
    /// Selected dense axes shared with the projected distance equation.
    base: triomphe::Arc<RecursiveQuadraticBaseField>,
    /// Eliminated distance relation used to enumerate candidate parameters.
    projection: DenseTensorPolynomial,
    /// Original distance equation with its selected speed branch for rejecting conjugate roots.
    incidence: BezierRecursiveQuadraticParallelExpression2,
    /// Homogeneous weight guarding evaluation at the candidate parameter.
    source_weight: Vec<RecursiveQuadraticValue>,
    /// Use an exact factor of one for a rational target that needs no derivative normalization.
    unit_target_speed: bool,
}

/// Field and positive speed witness shared when replaying several predicates at one target root.
struct BezierRecursiveQuadraticParallelEvaluation2 {
    /// Embeds source coefficients and the isolated target parameter together.
    embedding: BezierRecursiveQuadraticTargetEmbedding2,
    /// Target field, extended by a positive speed generator only when needed.
    speed_field: RecursiveQuadraticField,
    /// Selected speed root, or one for unit-speed algebraic replay.
    speed: RecursiveQuadraticValue,
}

/// Rank-independent chord-normal projective authority.
/// Every selected endpoint field occupies one tensor axis and the final axis
/// is the affine target parameter. The two positive support-speed radicals
/// remain procedural and are never flattened into Cartesian coordinates.
#[derive(Clone, Debug)]
struct BezierChordNormalDenseMapSystem2 {
    /// Selected roots for the tensor axes before the target parameter.
    source_representations: Vec<AlgebraicRootRepresentation>,
    /// Radicand for the first positive support speed.
    first_speed_squared: DenseTensorPolynomial,
    /// Radicand for the second speed, possibly a unit placeholder.
    second_speed_squared: DenseTensorPolynomial,
    /// Scaled projection of the contact radial onto the initial radial.
    diameter: TwoSquareRootExpression<DenseTensorPolynomial>,
    /// Radius squared at the same scale as the diameter projection.
    radius_squared_denominator: TwoSquareRootExpression<DenseTensorPolynomial>,
}

/// Predicates for cutting a selected circle by a parametric target in
/// a common tensor chart with up to two positive speed radicals.
#[derive(Debug)]
struct BezierChordNormalDenseIntersectionSystem2 {
    /// Shared source selections and diameter chart for the surviving roots.
    map: Arc<BezierChordNormalDenseMapSystem2>,
    /// Cleared circle equation used to isolate possible contact parameters.
    incidence: TwoSquareRootExpression<DenseTensorPolynomial>,
    /// Positive on the chosen open half, zero on its diameter.
    selected_half_plane: TwoSquareRootExpression<DenseTensorPolynomial>,
    /// Directed circle tangent crossed with target tangent, up to positive scale.
    tangent_cross: TwoSquareRootExpression<DenseTensorPolynomial>,
    /// Radial crossed with target tangent where available. Apply the circle
    /// turn to recover the directed tangent dot.
    angular_tangent: Option<TwoSquareRootExpression<DenseTensorPolynomial>>,
    /// Homogeneous coordinates kept when a chord map must reconstruct points.
    geometry: Option<BezierChordNormalDenseTargetGeometry2>,
}

/// Two offset supports defining the center of a chord-normal circle.
/// The anchor must share one of their speeds for this two-radical chart.
#[derive(Clone, Debug)]
struct BezierChordNormalProjectiveFrameSource2 {
    /// Source and displacement for the first line through the center.
    first_support: BezierChordParallelSupportSource2,
    /// Second displaced support whose intersection selects the center.
    second_support: BezierChordParallelSupportSource2,
    /// Zero chooses the first speed for the anchor and one chooses the second.
    anchor_speed: usize,
    /// Start and end coordinate pairs for the first source, second source
    /// and the selected source in anchor order. Reuse its full direction
    /// so the radial numerator and its normalizing speed agree.
    coordinates: [AlgebraicRootRepresentation; 12],
}

/// Dense chord map retained after screening incidence and half-plane roots.
#[derive(Debug)]
struct BezierChordNormalDenseChordParameterMapSystem2 {
    /// Source roots, speed radicands and angular comparison data.
    projective: Arc<BezierChordNormalDenseMapSystem2>,
    /// Point and center numerators at the selected affine chord parameter.
    geometry: BezierChordNormalDenseTargetGeometry2,
    /// Cross of the oriented circle and chord tangents in that order.
    tangent_cross: TwoSquareRootExpression<DenseTensorPolynomial>,
    /// Radial cross chord direction before applying the circle turn.
    angular_tangent: TwoSquareRootExpression<DenseTensorPolynomial>,
    /// Lazy fields for the negative, double and positive contact branches,
    /// each including its own affine target selection.
    recursive_contact_fields: [std::sync::OnceLock<RecursiveQuadraticField>; 3],
}

/// Exact root of one strictly monotone authored chord/parallel incidence.
///
/// The source endpoints initially have opposite strict incidence signs.
/// Refinement may collapse both onto a proved zero. The two linear
/// polynomials map the selected source parameter to the exposed scalar
/// through an exact Möbius transformation.
#[derive(Clone, Debug)]
struct BezierRecursiveMonotoneParameter2 {
    /// Unsquared incidence equation and its selected coefficient field.
    system: triomphe::Arc<BezierRecursiveProjectiveChordParallelSystem2>,
    /// Chord supplying the supporting line of the contact.
    side_chord: BezierAlgebraicChord2,
    /// Parallel whose source parameter indexes the contact.
    side_parallel: BezierParallel2,
    /// Certified lower endpoint in the source chart.
    source_lower: Real,
    /// Certified upper endpoint in the source chart.
    source_upper: Real,
    /// Incidence sign at the lower endpoint of this bracket.
    source_lower_sign: RealSign,
    /// Incidence sign at the upper endpoint of this bracket.
    source_upper_sign: RealSign,
    /// Refinement depth satisfied by the stored source bracket.
    source_refinement_steps: usize,
    /// Shared only by refinements and mapped views of this selected root.
    refinement_cache: triomphe::Arc<Mutex<BezierRecursiveMonotoneRefinementCache2>>,
    /// Constant and linear coefficients of the chart numerator.
    map_numerator: [Real; 2],
    /// Constant and linear coefficients of the chart denominator.
    map_denominator: [Real; 2],
}

/// Shared source bracket and optional coefficient enclosures used when bisecting a contact.
#[derive(Clone, Debug)]
struct BezierRecursiveMonotoneRefinementCache2 {
    /// Lower endpoint of the deepest shared bracket.
    source_lower: Real,
    /// Upper endpoint of the same bracket.
    source_upper: Real,
    /// Unsquared incidence sign at the cached lower endpoint.
    source_lower_sign: RealSign,
    /// Unsquared incidence sign at the cached upper endpoint.
    source_upper_sign: RealSign,
    /// Source refinement depth available for reuse.
    steps: usize,
    /// Prepared coefficient bounds used by the midpoint sign filter when available.
    interval_system: Option<triomphe::Arc<BezierRecursiveProjectiveChordParallelIntervalSystem2>>,
    /// Reserve preparation for one caller. Other views can use exact signs
    /// meanwhile. An observed work refusal clears the flag for a later retry.
    interval_system_attempted: bool,
}

/// Defining construction retained independently of a parameter's current bounds.
#[derive(Clone, Debug)]
enum BezierRecursiveProjectiveParameterAuthority2 {
    /// A quotient whose positive denominator preserves the sign of homogeneous evaluation.
    Projective(
        /// Numerator and denominator in the recursive quadratic field.
        RecursiveQuadraticProjectiveScalar,
    ),
    /// A selected crossing with a chart from its original parameter.
    Monotone(
        /// Incidence, source bracket and chart of the crossing.
        BezierRecursiveMonotoneParameter2,
    ),
    /// A polynomial over the retained field with one selected root in this parameter's bracket.
    Polynomial {
        /// Coefficient field and defining relation shared across refinements.
        authority: triomphe::Arc<BezierRecursivePolynomialParameterAuthority2>,
        /// Signs at this bracket's lower and upper endpoints, cached independently.
        endpoint_signs: [OnceLock<RealSign>; 2],
    },
}

/// Shared exact authority for roots selected directly over one recursive
/// quadratic coefficient field.  Simple roots remain local Bernstein fibers;
/// a global norm is constructed only by cold scalar promotion or by the
/// complete repeated-root fallback.
#[derive(Debug)]
struct BezierRecursivePolynomialParameterAuthority2 {
    /// Selected base roots and radical extensions in which the coefficients are evaluated.
    field: RecursiveQuadraticField,
    /// Ascending powers of the parameter, normalized by a positive rational scale when possible.
    coefficients: Vec<RecursiveQuadraticValue>,
}

/// One exact scalar retained directly in its recursive quadratic field.
///
/// It can carry a quotient, a monotone contact or an isolated polynomial
/// root. Bounds certify separation and help select a root. Overlapping
/// bounds may require exact comparisons in the retained field or promotion
/// to an ordinary [`BezierParameter2`].
#[derive(Clone, Debug)]
pub(crate) struct BezierRecursiveProjectiveParameter2 {
    /// Shares the selected construction, its chart and its replay evidence.
    data: triomphe::Arc<BezierRecursiveProjectiveParameterData2>,
}

/// One parameter view with immutable bounds and the policy needed to replay it.
#[derive(Clone, Debug)]
struct BezierRecursiveProjectiveParameterData2 {
    /// Construction that gives meaning to the selected scalar.
    authority: BezierRecursiveProjectiveParameterAuthority2,
    /// Successful strict projection belongs to this selected root, including
    /// its refinements and exact field embeddings. Distinct roots and changed
    /// parameter charts own separate cells; uncertainty is never retained.
    projection: triomphe::Arc<BezierRecursiveParameterProjection2>,
    /// Lower bound in the exposed chart.
    lower: Real,
    /// Upper bound in the exposed chart.
    upper: Real,
    /// Refinement depth represented by this view.
    refinement_steps: usize,
    /// Optional geometric construction relation reused by later contact and comparison queries.
    identity: Option<triomphe::Arc<BezierRecursiveProjectiveParameterIdentity2>>,
    /// Selected quadratic branch when the retained identity comes from a line–circle contact.
    line_branch: i8,
    /// Retained policy checked before consuming the parameter.
    policy: CurveContext,
}

/// Optional exact scalar projection and equality proofs shared by views of one selected root.
#[derive(Debug, Default)]
struct BezierRecursiveParameterProjection2 {
    /// Successfully materialized native parameter for this selected value.
    parameter: OnceLock<BezierParameter2>,
    /// Native algebraic roots already proved equal to this root by an exact
    /// comparison, at most `RECURSIVE_EQUAL_NATIVE_LIMIT` of them. Refinements
    /// and clones share the entries. Only equality is retained; an undecided
    /// or unequal comparison leaves no entry.
    equal_natives: Mutex<Vec<BezierAlgebraicParameter2>>,
    /// One composed chart back to an unmapped selected root. Refinements
    /// share this identity; a later projection replays the map rather than
    /// eliminating an independently reconstructed image polynomial.
    chart: Option<triomphe::Arc<BezierRecursiveParameterChart2>>,
}

/// Native roots one recursive root retains as proved equal to it.
const RECURSIVE_EQUAL_NATIVE_LIMIT: usize = 4;

impl BezierRecursiveParameterProjection2 {
    /// Check retained native root identities. A miss leaves mathematical equality open.
    fn proved_equal_to(&self, native: &BezierAlgebraicParameter2) -> bool {
        self.equal_natives.lock().is_ok_and(|natives| {
            natives
                .iter()
                .any(|known| known.shares_root_identity(native))
        })
    }

    /// Remember a proved native equality while there is space. Duplicates,
    /// a full cache and a poisoned lock skip insertion. A refused growth
    /// request stops the comparison before returning the new proof.
    fn retain_equal(&self, native: &BezierAlgebraicParameter2) -> Classification<()> {
        if let Ok(mut natives) = self.equal_natives.lock()
            && natives.len() < RECURSIVE_EQUAL_NATIVE_LIMIT
            && !natives
                .iter()
                .any(|known| known.shares_root_identity(native))
        {
            decided!(crate::storage::reserve_for_append(&mut natives, 1));
            decided!(crate::policy::decided_after_work(()));
            natives.push(native.clone());
        }
        crate::policy::decided_after_work(())
    }
}

/// A composed Möbius transform evaluated on the original selection during native replay.
#[derive(Debug)]
struct BezierRecursiveParameterChart2 {
    /// Unmapped parameter whose root selection supplies the input.
    source: BezierRecursiveProjectiveParameter2,
    /// Numerator in ascending powers of the source parameter.
    numerator: [Real; 2],
    /// Denominator in ascending powers of the source parameter.
    denominator: [Real; 2],
}

/// Evidence that two line visits use the same oriented chart on a selected
/// circle. The consumer must also match the quadratic branch. A missing
/// match leaves numerical equality open.
#[derive(Clone, Debug)]
struct BezierRecursiveLineParameterIdentity2 {
    /// Original selected center and support, shared across known similarities.
    source_frame: triomphe::Arc<BezierSelectedRadialFrameData2>,
    /// Signed distance along the original frame normal to the start of the arc.
    source_radial_distance: Real,
    /// Traversal of the source half before any orientation reversal.
    source_clockwise: bool,
    /// Directed segment whose endpoints fix zero and one in the current chart.
    line: LineSeg2,
    /// Certified map from the canonical source carrier to `line`.
    transform: Option<Similarity2>,
}

/// Incidence evidence saved when a rational span meets an algebraic chord.
/// Replay adjusts the sign for a proved traversal change. Unrelated
/// supports require an independent tangent predicate.
#[derive(Clone, Debug)]
struct BezierRecursiveChordRationalTangentIdentity2 {
    /// Oriented chord that supplied the first tangent and the endpoint labels.
    chord: BezierAlgebraicChord2,
    /// Rational support in the increasing parameter direction used by the proof.
    source: RationalBezier2,
    /// `chord` traversal crossed with increasing target traversal.
    tangent_cross_sign: RealSign,
    /// Finite-chord location certified while the recursive contact was
    /// filtered. This byte occupies existing alignment padding and lets a
    /// later Boolean endpoint recover contact-to-endpoint orientation without
    /// comparing independently selected Cartesian coordinates.
    chord_location: BezierRecursiveChordContactLocation2,
}

/// Position of the selected contact along the original finite chord.
/// These labels belong to the chord even when the rational visit is interior.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum BezierRecursiveChordContactLocation2 {
    /// The contact is the chord's initial point.
    Start,
    /// The contact lies strictly between the two chord endpoints.
    Interior,
    /// The contact is the chord's terminal point.
    End,
}

/// Optional construction evidence for a selected scalar. The parameter's
/// authority and isolator still determine its value when a shortcut fails.
#[derive(Clone, Debug)]
enum BezierRecursiveProjectiveParameterIdentity2 {
    /// Reuse the canonical affine expression when recovering a point coordinate.
    AffineForm(
        /// Point and affine coefficients in the canonical expression.
        crate::CurvePointAffineForm2,
    ),
    /// Recognize a line parameter across compatible circle and line transports.
    Line(
        /// Original radial frame and the oriented line in the current chart.
        BezierRecursiveLineParameterIdentity2,
    ),
    /// Recover the certified tangent orientation at a rational visit.
    ChordRationalTangent(
        /// Original supports, oriented cross sign and finite chord location.
        BezierRecursiveChordRationalTangentIdentity2,
    ),
}

impl PartialEq for BezierRecursiveProjectiveParameter2 {
    /// Test shared parameter storage. Separate selections, including refinements
    /// of one root, can still be equal under an exact comparison.
    fn eq(&self, other: &Self) -> bool {
        triomphe::Arc::ptr_eq(&self.data, &other.data)
    }
}

/// Homogeneous point in a tower of selected quadratic extensions. All
/// three values share a field. Raw imports can preserve a negative weight.
/// Orient the triple before using a positive-denominator predicate.
#[derive(Clone, Debug)]
struct BezierRecursiveQuadraticProjectivePoint2 {
    /// Abscissa numerator, scaled by the common weight.
    x: RecursiveQuadraticValue,
    /// Ordinate numerator at the same root and on the same radical sheets.
    y: RecursiveQuadraticValue,
    /// Nonzero weight shared by both coordinates. Negating the entire
    /// triple preserves the affine point.
    denominator: RecursiveQuadraticValue,
}

/// Circle frame embedded in one recursive coefficient field. The unit
/// direction `(center - support_center) / normal_denominator` selects
/// parameter zero; the support may be a parent circle center or a synthetic
/// anchor retaining the authored normal.
#[derive(Clone, Debug)]
struct BezierRecursiveCircleFrame2 {
    /// Common field of the two centers, including their selected radicals.
    field: RecursiveQuadraticField,
    /// Center of the circle whose radial direction is being reconstructed.
    center: BezierRecursiveQuadraticProjectivePoint2,
    /// Second point fixing the normal through its displacement from the center.
    support_center: BezierRecursiveQuadraticProjectivePoint2,
    /// Signed divisor turning the center difference into a unit direction.
    normal_denominator: Real,
}

/// One chord contact and its supporting circle center represented in the
/// recursive quadratic authority. The points share a field. Their
/// positive weights may differ when the center is lifted from a parent.
#[derive(Clone)]
struct BezierRecursiveQuadraticChordContactFrame2 {
    /// Joint field in which the contact radius can be formed by subtraction.
    field: RecursiveQuadraticField,
    /// Intersection selected by the retained chord branch.
    point: BezierRecursiveQuadraticProjectivePoint2,
    /// Origin of the contact radius, lifted into the intersection field.
    center: BezierRecursiveQuadraticProjectivePoint2,
}

/// One circle-pair contact and both support centers in their least shared
/// recursive quadratic tower.
#[derive(Clone, Debug)]
struct BezierRecursiveQuadraticPairContactFrame2 {
    /// Quadratic field shared by the three projective points.
    field: RecursiveQuadraticField,
    /// Selected contact, common to both supports.
    point: BezierRecursiveQuadraticProjectivePoint2,
    /// Support centers in the operand order of the pair map.
    centers: [BezierRecursiveQuadraticProjectivePoint2; 2],
}

/// Input forms admitted to the common projective field for point predicates.
enum BezierRecursiveProjectivePointSource2 {
    /// Coordinates already available as a pair of exact scalars.
    Exact(
        /// Affine coordinates lifted as field constants with weight one.
        Point2,
    ),
    /// Two coordinates expressed over one retained rational-curve parameter.
    Algebraic(
        /// Coordinate polynomials and signed weight on the same selected root.
        RationalBezierAlgebraicPointImage2,
    ),
    /// Homogeneous coordinates retained together in a recursive quadratic field.
    Recursive(
        /// Joint point to lift or embed without selecting fresh coordinates.
        BezierRecursiveQuadraticProjectivePoint2,
    ),
}

/// A retained line visit after testing circle membership and the requested
/// clipping domain. Its angular and tangent expressions can be signed on
/// this branch without solving the incidence equation again.
#[derive(Debug)]
struct BezierRecursiveQuadraticLineContactSystem2 {
    /// Quadratic root tag. Zero identifies tangency, −1 and +1 distinguish
    /// the two crossings along the directed line.
    branch: i8,
    /// Exact affine parameter on the authored line, retained in the same
    /// recursive tower as `point` and every contact predicate.
    parameter: BezierRecursiveProjectiveParameter2,
    /// Circle-tangent/chord-tangent dot sign reduced before adjoining this
    /// contact discriminant. Both branches receive the same parent-field
    /// certificate; storing its byte beside `branch` consumes existing
    /// alignment padding instead of enlarging the owning map allocation.
    tangent_dot_sign: Option<RealSign>,
    /// Selected intersection with a positive homogeneous denominator.
    point: BezierRecursiveQuadraticProjectivePoint2,
    /// Dot of the authored parameter-zero radial with this contact radial,
    /// multiplied by the same strictly positive projective scale as
    /// `radius_squared_denominator`.
    diameter: RecursiveQuadraticValue,
    /// Squared radius under the same positive scale as the diameter projection.
    /// Their ratio gives the cosine relative to the start radial.
    radius_squared_denominator: RecursiveQuadraticValue,
    /// Oriented circle tangent crossed with the directed line, up to positive
    /// scale. A zero sign identifies a tangency.
    tangent_cross: RecursiveQuadraticValue,
    /// Contact radius crossed with the line direction. Multiplication by the
    /// turn sign supplies the tangent dot term at the cross term's scale.
    angular_tangent: RecursiveQuadraticValue,
}

/// Arbitrary-depth retained line/circle map.  It is the recursive continuation
/// of the dense chord-normal map, not a second intersection engine: the same
/// exact circle predicates are stored in a quadratic tower instead of being
/// flattened to a degree-multiplied univariate resultant.
#[derive(Debug)]
struct BezierRecursiveQuadraticLineParameterMapSystem2 {
    /// Every constructor normalizes this point and `center` to strictly
    /// positive projective denominators before publishing the map. Contact
    /// replay may therefore lift either value without re-signing it.
    center: BezierRecursiveQuadraticProjectivePoint2,
    /// Retained visits looked up by branch. A missing requested branch is a topology error.
    contacts: Vec<BezierRecursiveQuadraticLineContactSystem2>,
}

/// Homogeneous rational or affine target lifted into the circle's tensor
/// chart, with the target parameter on the last axis.
#[derive(Debug)]
struct BezierChordNormalDenseTarget2 {
    /// Abscissa numerator before introducing the circle denominator.
    x: DenseTensorPolynomial,
    /// Ordinate numerator over the same target weight.
    y: DenseTensorPolynomial,
    /// Homogeneous target denominator used to clear incidence.
    weight: DenseTensorPolynomial,
    /// Horizontal component of the directed target tangent numerator.
    tangent_x: DenseTensorPolynomial,
    /// Vertical component at the same derivative scale.
    tangent_y: DenseTensorPolynomial,
}

/// Point and center in a common homogeneous chart for a dense chord cut.
/// Subtract corresponding numerators to recover the scaled contact radial.
#[derive(Clone, Debug)]
struct BezierChordNormalDenseTargetGeometry2 {
    /// Affine parameter used to construct the target polynomials.
    chart: BezierChordTargetChart2,
    /// Horizontal target numerator evaluated on the selected speed sheets.
    point_x: TwoSquareRootExpression<DenseTensorPolynomial>,
    /// Vertical target numerator on the same sheets.
    point_y: TwoSquareRootExpression<DenseTensorPolynomial>,
    /// Horizontal circle center numerator lifted to the target chart.
    center_x: TwoSquareRootExpression<DenseTensorPolynomial>,
    /// Vertical circle center numerator lifted to the target chart.
    center_y: TwoSquareRootExpression<DenseTensorPolynomial>,
    /// Shared denominator of both points in the selected field.
    common_denominator: DenseTensorPolynomial,
}

impl BezierChordNormalDenseIntersectionSystem2 {
    /// Project the full circle equation over the requested target domain.
    /// The caller still has to reject the complementary half.
    fn contact_parameters(
        &self,
        domain: SelectedThirdAxisDomain2<'_>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierAlgebraicFiberProjection2>> {
        chord_normal_dense_expression_parameters(&self.map, &self.incidence, domain, policy)
    }

    /// Evaluate the selected half-plane at a target root on the original
    /// speed sheets. Zero requires a separate diameter test.
    fn selected_half_plane_sign(
        &self,
        target: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        self.map
            .expression_sign(&self.selected_half_plane, target, policy)
    }

    /// Find diameter-line events over a finite target range, including
    /// a possible identically zero relation.
    fn selected_half_plane_parameters(
        &self,
        range: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierAlgebraicFiberProjection2>> {
        chord_normal_dense_expression_parameters(
            &self.map,
            &self.selected_half_plane,
            SelectedThirdAxisDomain2::Finite(range),
            policy,
        )
    }

    /// Sign the diameter projection to distinguish the two circle ends.
    fn diameter_sign(
        &self,
        target: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        self.map.expression_sign(&self.map.diameter, target, policy)
    }

    /// Decide the directed tangent cross at the selected target root.
    fn tangent_cross_sign(
        &self,
        target: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        self.map
            .expression_sign(&self.tangent_cross, target, policy)
    }

    /// Project the angular derivative numerator over the given range.
    /// A missing angular expression leaves this query unsupported.
    fn angular_tangent_parameters(
        &self,
        range: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierAlgebraicFiberProjection2>> {
        let Some(angular_tangent) = self.angular_tangent.as_ref() else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
        chord_normal_dense_expression_parameters(
            &self.map,
            angular_tangent,
            SelectedThirdAxisDomain2::Finite(range),
            policy,
        )
    }

    /// Sign radial cross target tangent on the selected sheets, declining
    /// when the solve lacks angular derivative data.
    fn angular_tangent_sign(
        &self,
        target: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        let Some(angular_tangent) = self.angular_tangent.as_ref() else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
        self.map.expression_sign(angular_tangent, target, policy)
    }

    /// Share the diameter chart and selected sources with a rational cut.
    fn rational_parameter_map_system(&self) -> Arc<BezierChordNormalDenseMapSystem2> {
        self.map.clone()
    }

    /// Move a chord solve into a reusable map with empty branch caches.
    /// A chord target must have supplied both geometry and angular tangent.
    fn into_parameter_map_system(self) -> BezierChordNormalDenseChordParameterMapSystem2 {
        BezierChordNormalDenseChordParameterMapSystem2 {
            projective: self.map,
            geometry: self
                .geometry
                .expect("a chord target retains its dense point map"),
            tangent_cross: self.tangent_cross,
            angular_tangent: self
                .angular_tangent
                .expect("a chord target retains its dense angular tangent"),
            recursive_contact_fields: std::array::from_fn(|_| std::sync::OnceLock::new()),
        }
    }
}

impl BezierChordNormalDenseMapSystem2 {
    /// Clear a diameter comparison as denominator times projection minus
    /// radial coefficient times scaled radius squared. Return no expression
    /// if checked tensor arithmetic fails.
    fn diameter_parameter_expression(
        &self,
        denominator: &Real,
        radial_coefficient: &Real,
    ) -> Result<TwoSquareRootExpression<DenseTensorPolynomial>, UncertaintyReason> {
        self.diameter.scale(denominator).and_then(|diameter| {
            self.radius_squared_denominator
                .scale(radial_coefficient)
                .and_then(|radius| diameter.subtract(&radius))
        })
    }

    /// Sign the cleared diameter comparison at a target parameter.
    /// Its orientation includes the caller's denominator sign.
    fn diameter_parameter_sign(
        &self,
        target: &BezierParameter2,
        denominator: &Real,
        radial_coefficient: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        let predicate = decided!(
            Classification::from(
                self.diameter_parameter_expression(denominator, radial_coefficient)
            ),
            Ok
        );
        self.expression_sign(&predicate, target, policy)
    }
}

/// For an already aligned, nonempty dense operation only, distinguish
/// a recorded work denial from a failed dimension or buffer request.
/// Check rank and domains before using this on a missing tensor.
fn dense_operation_failure() -> UncertaintyReason {
    if hypersolve::work_budget::exhaustion().is_some() {
        UncertaintyReason::BudgetExhausted
    } else {
        UncertaintyReason::StorageUnavailable
    }
}

/// Build a coefficient tensor on validated source axes and one free
/// output. All operands must already share this rank. Distinguish a
/// failed buffer or work check from a failed division on a source axis.
fn reduce_aligned_output(
    sources: &[AlgebraicRootRepresentation],
    build: impl FnOnce() -> Option<DenseTensorPolynomial>,
) -> Result<DenseTensorPolynomial, UncertaintyReason> {
    if hypersolve::work_budget::exhaustion().is_some() {
        return Err(UncertaintyReason::BudgetExhausted);
    }
    dense_reduce_selected_root_relations(build().ok_or_else(dense_operation_failure)?, sources)
}

/// A chord contact `X + branch*Y*sqrt(S)`. Both coefficients and the
/// nonnegative discriminant S live in the same inner radical extension.
/// A retained offset chord uses its positive speed over three axes.
/// A selected radial circle uses the pair radical over four axes.
/// The outer sign chooses the line contact. Arithmetic keeps both sheets
/// available and propagates the first failed coefficient operation.
#[derive(Clone, Debug)]
struct NestedChordExpression<P> {
    /// Branch-independent coefficient in the inner extension.
    retained: SquareRootExpression<P>,
    /// Coefficient of the signed square root of the chord discriminant.
    candidate: SquareRootExpression<P>,
}

impl<P: hypersolve::radical_expression::ExactPolynomialRing> NestedChordExpression<P> {
    /// Embed an expression in the first radical with zero coefficient
    /// for the signed chord root. Propagate any refused zero coefficient.
    fn from_retained(retained: SquareRootExpression<P>) -> Result<Self, UncertaintyReason> {
        let zero = retained.rational.zero_like()?;
        Ok(Self {
            retained,
            candidate: SquareRootExpression::from_rational(zero)?,
        })
    }

    /// Lift a polynomial independent of both radical choices.
    fn from_rational(rational: P) -> Result<Self, UncertaintyReason> {
        Self::from_retained(SquareRootExpression::from_rational(rational)?)
    }

    /// Add corresponding coefficients of the same two nested radicals.
    fn add(&self, other: &Self) -> Result<Self, UncertaintyReason> {
        Ok(Self {
            retained: self.retained.add(&other.retained)?,
            candidate: self.candidate.add(&other.candidate)?,
        })
    }

    /// Subtract in the common radical basis, preserving the selected branches.
    fn subtract(&self, other: &Self) -> Result<Self, UncertaintyReason> {
        Ok(Self {
            retained: self.retained.subtract(&other.retained)?,
            candidate: self.candidate.subtract(&other.candidate)?,
        })
    }

    /// Scale both coefficients without changing the defining radicands.
    fn scale(&self, scale: &Real) -> Result<Self, UncertaintyReason> {
        Ok(Self {
            retained: self.retained.scale(scale)?,
            candidate: self.candidate.scale(scale)?,
        })
    }

    /// Multiply both coefficients by one polynomial on the existing three axes.
    fn multiply_rational(&self, polynomial: &P) -> Result<Self, UncertaintyReason> {
        Ok(Self {
            retained: self.retained.multiply_rational(polynomial)?,
            candidate: self.candidate.multiply_rational(polynomial)?,
        })
    }

    /// Combine both parts with identical scalar weights. Failure in either
    /// part leaves no complete expression.
    fn linear_combination(terms: &[(&Self, &Real)]) -> Result<Self, UncertaintyReason> {
        let mut retained = Vec::new();
        let mut candidate = Vec::new();
        retained
            .try_reserve_exact(terms.len())
            .map_err(|_| UncertaintyReason::StorageUnavailable)?;
        candidate
            .try_reserve_exact(terms.len())
            .map_err(|_| UncertaintyReason::StorageUnavailable)?;
        for (expression, scale) in terms {
            retained.push((&expression.retained, *scale));
            candidate.push((&expression.candidate, *scale));
        }
        Ok(Self {
            retained: SquareRootExpression::linear_combination(&retained)?,
            candidate: SquareRootExpression::linear_combination(&candidate)?,
        })
    }
}

/// Four-root exact line-circle system for a pair-radial selected circle and a
/// genuinely algebraic chord support.
#[derive(Debug)]
struct BezierSelectedRadialCircleChordSystem2 {
    /// Support equations needed again for accepted contacts.
    retained: BezierSelectedRadialCircleChordParameterMapSystem2,
    /// Negative excludes the complementary half. Zero requires a diameter endpoint test.
    selected_half_plane: NestedChordExpression<DenseTensorPolynomial>,
    /// Negative places the branch before the finite chord start.
    point_minus_start: NestedChordExpression<DenseTensorPolynomial>,
    /// Positive places the branch beyond the finite chord end.
    point_minus_end: NestedChordExpression<DenseTensorPolynomial>,
}

/// Circle centered at a selected pair contact and cut by a chord in two further fields.
#[derive(Debug)]
struct BezierSelectedRadialCircleChordParameterMapSystem2 {
    /// Original two-circle solve supplying the center and source selections.
    pair_map: BezierAlgebraicCuspSemicirclePairParameterMap2,
    /// Signed choice of the center in that solve, independent of the chord cut.
    pair_branch: i8,
    /// Radicand of the selected center over the four source axes.
    pair_discriminant: DenseTensorPolynomial,
    /// Line incidence radicand evaluated after selecting the pair root.
    chord_discriminant: SquareRootExpression<DenseTensorPolynomial>,
    /// Projection onto the initial radial, with both branch choices retained.
    diameter: NestedChordExpression<DenseTensorPolynomial>,
    /// Radius-squared term scaled for the unit-chart diameter comparison.
    radius_squared_denominator: DenseTensorPolynomial,
    /// Shared homogeneous denominator for the point and center numerators.
    common_denominator: DenseTensorPolynomial,
    /// Horizontal center numerator used to recover a radial vector.
    center_x: SquareRootExpression<DenseTensorPolynomial>,
    /// Vertical center numerator in the same field as the abscissa.
    center_y: SquareRootExpression<DenseTensorPolynomial>,
    /// Horizontal contact numerator including the selected radical term.
    point_x: NestedChordExpression<DenseTensorPolynomial>,
    /// Vertical contact numerator using the same branch as the abscissa.
    point_y: NestedChordExpression<DenseTensorPolynomial>,
    /// Selected parameter of the source chord start.
    first_parameter: BezierParameter2,
    /// Selected parameter of the source chord end.
    second_parameter: BezierParameter2,
}

/// Exact analytic intersection system for one selected algebraic circle and
/// an oblique chord whose endpoint images remain in two independent fields.
/// The endpoint roots and circle-center root occupy the three tensor axes; the
/// line parameter is eliminated analytically, leaving only one selected square
/// root and at most two finite contacts.
#[derive(Debug)]
struct BezierAlgebraicCuspSemicircleObliqueChordSystem2 {
    /// Support equations needed again for accepted contacts.
    retained: BezierAlgebraicCuspSemicircleObliqueChordParameterMapSystem2,
    /// Negative excludes the complementary half. Zero requires a diameter endpoint test.
    selected_half_plane: SquareRootExpression<TrivariatePolynomial>,
    /// Negative places the branch before the finite chord start.
    point_minus_start: SquareRootExpression<TrivariatePolynomial>,
    /// Positive places the branch beyond the finite chord end.
    point_minus_end: SquareRootExpression<TrivariatePolynomial>,
}

/// A single discriminant over the two endpoint selections and the cusp parameter.
#[derive(Debug)]
struct BezierAlgebraicCuspSemicircleObliqueChordParameterMapSystem2 {
    /// Scaled line incidence discriminant. Zero selects a single tangent contact.
    discriminant: TrivariatePolynomial,
    /// Signed diameter projection distinguishing the two angular endpoints.
    diameter_side: SquareRootExpression<TrivariatePolynomial>,
    /// Radius-squared term scaled for the unit-chart diameter comparison.
    radius_squared_denominator: TrivariatePolynomial,
    /// Shared homogeneous denominator for the point and center numerators.
    common_denominator: TrivariatePolynomial,
    /// Horizontal center numerator used to recover a radial vector.
    center_x: TrivariatePolynomial,
    /// Vertical center numerator in the same field as the abscissa.
    center_y: TrivariatePolynomial,
    /// Horizontal contact numerator including the selected radical term.
    point_x: SquareRootExpression<TrivariatePolynomial>,
    /// Vertical contact numerator using the same branch as the abscissa.
    point_y: SquareRootExpression<TrivariatePolynomial>,
    /// Selected parameter of the source chord start.
    first_parameter: BezierParameter2,
    /// Selected parameter of the source chord end.
    second_parameter: BezierParameter2,
    /// Selected root locating the center of the half-circle.
    cusp_parameter: BezierParameter2,
}

/// Clipping expressions for the procedural offset chord before branch selection.
#[derive(Debug)]
struct BezierAlgebraicCuspSemicircleRetainedOffsetChordSystem2 {
    /// Support equations needed again for accepted contacts.
    retained: BezierAlgebraicCuspSemicircleRetainedOffsetChordParameterMapSystem2,
    /// Negative excludes the complementary half. Zero requires a diameter endpoint test.
    selected_half_plane: NestedChordExpression<TrivariatePolynomial>,
    /// Negative places the branch before the finite chord start.
    point_minus_start: NestedChordExpression<TrivariatePolynomial>,
    /// Positive places the branch beyond the finite chord end.
    point_minus_end: NestedChordExpression<TrivariatePolynomial>,
}

/// Offset line and selected half-circle with speed and contact radicals kept separate.
#[derive(Debug)]
struct BezierAlgebraicCuspSemicircleRetainedOffsetChordParameterMapSystem2 {
    /// Squared source direction length whose positive root normalizes the offset.
    speed_squared: TrivariatePolynomial,
    /// Radicand for the chord cut over the positive speed extension.
    contact_discriminant: SquareRootExpression<TrivariatePolynomial>,
    /// Signed diameter projection distinguishing the two angular endpoints.
    diameter_side: NestedChordExpression<TrivariatePolynomial>,
    /// Oriented tangent inner product in the speed field, common to both cuts.
    tangent_dot: SquareRootExpression<TrivariatePolynomial>,
    /// Radius-squared term scaled for the unit-chart diameter comparison.
    radius_squared_denominator: TrivariatePolynomial,
    /// Shared homogeneous denominator for the point and center numerators.
    common_denominator: TrivariatePolynomial,
    /// Horizontal center numerator used to recover a radial vector.
    center_x: TrivariatePolynomial,
    /// Vertical center numerator in the same field as the abscissa.
    center_y: TrivariatePolynomial,
    /// Horizontal contact numerator including the selected radical term.
    point_x: NestedChordExpression<TrivariatePolynomial>,
    /// Vertical contact numerator using the same branch as the abscissa.
    point_y: NestedChordExpression<TrivariatePolynomial>,
    /// Selected parameter of the source chord start.
    first_parameter: BezierParameter2,
    /// Selected parameter of the source chord end.
    second_parameter: BezierParameter2,
    /// Selected root locating the center of the half-circle.
    cusp_parameter: BezierParameter2,
}

/// One selected visit on a semicircle and an algebraic chord support.
/// The owning map records whether the line was clipped to the finite chord.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct BezierAlgebraicCuspSemicircleChordContact2 {
    /// `-1` and `+1` select the two transverse support contacts; zero is the
    /// unique tangent contact.  Branch order follows the chord traversal.
    branch: i8,
    /// Exact affine parameter on a retained algebraic chord handled by the
    /// common chord-normal projective kernel.
    projective_parameter: Option<BezierParameter2>,
    /// Start, end or interior of the selected half in its oriented chart.
    pub(crate) cusp_location: BezierAlgebraicCuspSemicircleContactLocation2,
    /// Finite segment location. An unclipped support can use Interior outside the segment.
    pub(crate) chord_location: BezierAlgebraicCuspSemicircleContactLocation2,
    /// Sign of the directed circle tangent crossed with the directed chord tangent.
    pub(crate) tangent_cross_sign: RealSign,
}

/// Completed branch selection for the requested semicircle and chord domain.
#[derive(Clone, Debug)]
pub(crate) enum BezierAlgebraicCuspSemicircleChordIntersections2 {
    /// No support root survived both domain restrictions.
    NoContacts,
    /// Accepted branches and their common recovery data.
    Contacts {
        /// Selected visits, including one visit for an admitted tangent.
        contacts: Vec<BezierAlgebraicCuspSemicircleChordContact2>,
        /// Support, domain and policy evidence shared by the visits.
        parameter_map: BezierAlgebraicCuspSemicircleChordParameterMap2,
    },
}

/// One fully retained finite contact produced by the authoritative selected
/// semicircle/chord kernel.  Fast paths may use different local elimination
/// systems, but callers receive the same exact carrier parameters and point
/// evidence.
#[derive(Clone, Debug)]
pub(crate) struct BezierAlgebraicCuspSemicircleRetainedChordContact2 {
    /// Cut in the oriented half-circle chart, possibly a canonical endpoint.
    pub(crate) cusp_parameter: BezierAlgebraicCuspSemicircleParameter2,
    /// Cut in the directed chord chart for the same point.
    pub(crate) chord_parameter: BezierAlgebraicChordParameter2,
    /// Shared Cartesian evidence for further exact operations.
    pub(crate) point: CurvePoint2,
    /// Sign of the circle tangent crossed with the chord tangent at this visit.
    pub(crate) tangent_cross_sign: RealSign,
}

/// Affine point selected by a semicircle and a chord. Interior cuts share
/// their map and branch with the angular parameter. An endpoint parameter
/// can reduce to a scalar while the point keeps the original selection.
#[derive(Clone, Debug)]
pub(crate) struct BezierAlgebraicCuspChordPoint2 {
    /// Chord variant with the retained map and selected contact.
    data: Arc<BezierAlgebraicCuspSemicircleMappedParameterData2>,
}

/// One-word exact point derived from a correlated selected-circle contact
/// without flattening its selected fields.
///
/// Chord contacts reuse their original radical system. Other mapped contacts
/// retain their exact source point and selected-circle parameter proof, then
/// refine those two existing fields independently for nonstructural queries.
/// No primitive element or approximate construction coordinate is introduced.
#[derive(Clone, Debug)]
pub(crate) struct BezierAlgebraicCuspChordDerivedPoint2 {
    /// Shared source, radial coefficients and final translation.
    data: Arc<BezierAlgebraicCuspChordDerivedPointData2>,
}

/// Image `C + a(P-C) + b J(P-C) + T` with J a counterclockwise quarter turn.
#[derive(Debug)]
struct BezierAlgebraicCuspChordDerivedPointData2 {
    /// Selected point P and the support supplying C.
    source: BezierAlgebraicCuspDerivedPointSource2,
    /// Coefficient a of the original directed radius.
    radial_scale: Real,
    /// Coefficient of the counterclockwise perpendicular source radius.
    /// Existing concentric offsets keep this zero; retained cusp chamfers use
    /// it to rotate a mapped endpoint without constructing a compositum.
    perpendicular_scale: Real,
    /// Horizontal component of T applied after the radial transform.
    translation_x: Real,
    /// Vertical component of T applied after the radial transform.
    translation_y: Real,
}

/// Evidence retained for both the source point and its supporting center.
#[derive(Clone, Debug)]
enum BezierAlgebraicCuspDerivedPointSource2 {
    /// Direct contact retaining the shared line and circle solve.
    Chord(
        /// Selected contact from which the center and radius are recovered.
        BezierAlgebraicCuspChordPoint2,
    ),
    /// Angular selection with optional independent point evidence.
    Mapped {
        /// Mapped cut identifying the original visit and its supporting circle.
        parameter: Arc<BezierAlgebraicCuspSemicircleMappedParameterData2>,
        /// A one-field point image when the mapped carrier can publish one.
        /// General analytic parallels retain `None` and evaluate their exact
        /// point bounds lazily from the native parameter and unit normal.
        point: Option<CurvePoint2>,
    },
}

impl PartialEq for BezierAlgebraicCuspDerivedPointSource2 {
    /// Compare chord records or shared mapped selections and their optional point evidence.
    fn eq(&self, other: &Self) -> bool {
        match (self, other) {
            (Self::Chord(first), Self::Chord(second)) => first == second,
            (
                Self::Mapped {
                    parameter: first_parameter,
                    point: first_point,
                },
                Self::Mapped {
                    parameter: second_parameter,
                    point: second_point,
                },
            ) => Arc::ptr_eq(first_parameter, second_parameter) && first_point == second_point,
            (Self::Chord(_), Self::Mapped { .. }) | (Self::Mapped { .. }, Self::Chord(_)) => false,
        }
    }
}

/// Identify a boundary by the half that supplies its exact endpoint. In a partial
/// overlap the same cut lies inside the other chart.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum BezierAlgebraicCuspSemicirclePairEndpoint2 {
    /// The first semicircle at chart parameter zero.
    FirstStart,
    /// The first semicircle at chart parameter one.
    FirstEnd,
    /// The second semicircle at chart parameter zero.
    SecondStart,
    /// The second semicircle at chart parameter one.
    SecondEnd,
}

/// One-word exact positive-length overlap between two selected algebraic
/// semicircles on the same supporting circle.
#[derive(Clone, Debug)]
pub(crate) struct BezierAlgebraicCuspSemicirclePairOverlap2 {
    /// Shared correspondence and boundary labels for this overlap.
    data: triomphe::Arc<BezierAlgebraicCuspSemicirclePairOverlapData2>,
}

/// Exact local parameter on one retained algebraic-cusp semicircle.
///
/// Interior values retain the pair/contact predicate that orders the value
/// against any represented rational parameter. This deliberately avoids a
/// primitive element for the independent selected roots. Exact values remain
/// inline, while mapped values share their larger proof through one pointer.
#[derive(Clone, Debug)]
pub(crate) enum BezierAlgebraicCuspSemicircleParameter2 {
    /// A represented scalar in the compact unit chart.
    Exact(
        /// Local parameter, with zero and one at opposite ends of the diameter.
        Real,
    ),
    /// Recover order from a retained contact or transport.
    Mapped(
        /// Shared defining relations, including any dependent selections.
        Arc<BezierAlgebraicCuspSemicircleMappedParameterData2>,
    ),
}

/// Tangent defining the start normal of a round join that ends on a chord normal.
/// Retain the generating contact when its tangent has no independent vector
/// representation.
#[derive(Debug)]
pub(crate) enum BezierSelectedChordNormalAnchor2 {
    /// Use the tangent components directly.
    Represented(
        /// Cartesian direction before taking the signed normal.
        (Real, Real),
    ),
    /// Use the directed line between selected endpoints.
    RetainedChord(
        /// Chord supplying the anchor direction.
        BezierAlgebraicChord2,
    ),
    /// Recover a circle tangent at its selected intersection with a chord.
    RetainedCircleChord {
        /// Angular predicates relating the anchor circle and chord.
        map: BezierAlgebraicCuspSemicircleChordParameterMap2,
        /// Selected visit that fixes the tangent on that circle.
        contact: BezierAlgebraicCuspSemicircleChordContact2,
    },
    /// Recover the anchor tangent from a circle and rational span.
    RetainedCircleRationalChord {
        /// Incidence and ordering equations in the rational source chart.
        map: BezierAlgebraicCuspSemicircleRationalParameterMap2,
        /// Retained source visit identifying the anchor.
        contact: BezierAlgebraicCuspSemicircleRationalMapContact2,
    },
}

/// Evidence for locating a cut on a selected half without requiring a standalone
/// scalar. Each variant keeps the relation used to compare or transport that cut.
/// A comparison can remain undecided when its selected fields cannot be ordered
/// within the active policy.
#[derive(Debug)]
pub(crate) enum BezierAlgebraicCuspSemicircleMappedParameterData2 {
    /// An interior circle point whose shared algebraic coordinates supply
    /// angular predicates directly. The selected point and circle retain
    /// their defining relations; no independent angular scalar is required.
    IncidentPoint {
        /// Selected center, initial radius and traversal defining the chart.
        semicircle: BezierAlgebraicCuspSemicircle2,
        /// Point with certified incidence on this half.
        point: CurvePoint2,
        /// Components of the displacement from the center, preserving shared
        /// coordinate dependencies.
        radial: triomphe::Arc<[PointFormSource2; 2]>,
        /// Context required to reuse the incidence proof.
        policy: CurveContext,
    },
    /// Obtain angular order from a rational source visit.
    Rational {
        /// Equations linking the selected circle to the rational chart.
        map: BezierAlgebraicCuspSemicircleRationalParameterMap2,
        /// Source root and incidence evidence for this visit.
        contact: BezierAlgebraicCuspSemicircleRationalMapContact2,
    },
    /// Keep a rational contact over its selected base root.
    SelectedFiberRational {
        /// Circle and rational chart sharing the base selection.
        map: BezierAlgebraicCuspSemicircleSelectedFiberRationalParameterMap2,
        /// Local source root in the selected fiber.
        other_parameter: BezierAlgebraicSelectedFiberParameter2,
        /// Position relative to the ends of the circle half.
        location: BezierAlgebraicCuspSemicircleContactLocation2,
        /// Sign of the circle tangent crossed with the source tangent, including
        /// zero for parallel directions.
        tangent_cross_sign: RealSign,
    },
    /// Order a parallel contact while retaining its dependent source root.
    SelectedFiberParallel {
        /// Angular equations for the circle and analytic parallel.
        map: BezierAlgebraicCuspSemicircleSelectedFiberParallelParameterMap2,
        /// Parallel source cut over the selected base.
        other_parameter: BezierAlgebraicSelectedFiberParameter2,
        /// Endpoint or interior position on the circle half.
        location: BezierAlgebraicCuspSemicircleContactLocation2,
        /// Oriented tangent cross sign used for a pure cross predicate.
        tangent_cross_sign: RealSign,
    },
    /// Use a parallel contact with an ordinary source parameter.
    Parallel {
        /// Source differential and circle equations used for angular order.
        map: BezierAlgebraicCuspSemicircleParallelParameterMap2,
        /// Retained analytic visit and its position on the half.
        contact: BezierAlgebraicCuspSemicircleParallelContact2,
    },
    /// A fillet contact retained directly in the two selected source-tangent
    /// fields that define its angular position.
    ///
    /// The circle start radius is a signed left normal of its selected frame;
    /// the contact radius is a signed left normal of `parallel`.  Their sign
    /// product plus the two unnormalized source tangents orders the contact
    /// against every represented circle parameter without a square root,
    /// resultant, or primitive element.
    SelectedParallelContact {
        /// Selected half whose origin and turn define angular order.
        semicircle: BezierAlgebraicCuspSemicircle2,
        /// Companion support on which the contact was certified.
        parallel: BezierParallel2,
        /// Source cut on the companion, retaining any selected local root.
        parameter: CurveParameter2,
        /// Distinguish an interior contact from either end of this half.
        location: BezierAlgebraicCuspSemicircleContactLocation2,
        /// Sign of the product of signed distances along the two source normals.
        radial_product_sign: RealSign,
        /// Sign of the anchor tangent crossed with the companion tangent
        /// in increasing source parameters.
        tangent_cross_sign: RealSign,
        /// Optional source dot sign. Absence requires the full comparison
        /// predicate when the dot term contributes to angular order.
        tangent_dot_sign: Option<RealSign>,
        /// Predicate context under which the retained contact was certified.
        policy: CurveContext,
    },
    /// One round-join endpoint whose contact radial is the signed left normal
    /// of a retained selected-circle traversal tangent.
    ///
    /// The companion endpoint already owns the two-normal circle/parallel
    /// contact map. Reusing that map to order this angular parameter avoids a
    /// four-field circle-circle or oblique-chord reconstruction.
    SelectedCircularTangentContact {
        /// Half carrying the new join.
        semicircle: BezierAlgebraicCuspSemicircle2,
        /// Incident circle fragment supplying its traversal tangent.
        companion: BezierAlgebraicCuspSemicircleFragment2,
        /// Select the fragment start when true and its end otherwise.
        companion_at_start: bool,
        /// Analytic parallel defining the reference tangent.
        parallel: BezierParallel2,
        /// Source cut where that tangent is taken.
        parameter: CurveParameter2,
        /// Orient the parallel source tangent for the comparison.
        source_direction: RealSign,
        /// Relative sign of the normal multipliers defining the two radii.
        radial_product_sign: RealSign,
        /// Shared endpoint for incidence and geometric replay.
        point: CurvePoint2,
        /// Context required by the retained tangent construction.
        policy: CurveContext,
    },
    /// One fillet endpoint retained directly from the independent selected
    /// circle-pair contact that solved the fillet center.
    ///
    /// `anchor_first` records which pair carrier supplies this circle's start
    /// radial. The pair map then signs every angular comparison from its
    /// shared dot/discriminant representation, without constructing a
    /// primitive element for the two selected fields.
    SelectedPairContact {
        /// Fillet half on which the endpoint is ordered.
        semicircle: BezierAlgebraicCuspSemicircle2,
        /// Shared equations for the two selected circle carriers.
        map: BezierAlgebraicCuspSemicirclePairParameterMap2,
        /// Branch of the center solve determining the endpoint.
        contact: BezierAlgebraicCuspSemicirclePairContact2,
        /// True when the first carrier defines the reference radial.
        anchor_first: bool,
        /// Relative orientation of the signed radii used in angular order.
        radial_product_sign: RealSign,
        /// Selected endpoint on the fillet.
        point: CurvePoint2,
        /// Context of the original pair construction.
        policy: CurveContext,
    },
    /// One exact round-join endpoint whose radial direction is the signed
    /// left normal of a retained algebraic chord.
    ///
    /// `anchor_tangent` and `chord` are the covariant local angular authority
    /// from the authored join. The anchor is either a represented vector or
    /// the exact retained circle/chord tangent map that produced the center.
    /// `radial_product_sign` also covers a contact on the complementary half
    /// without changing that authority. A similarity preserves their angular
    /// relation; represented anchors transform in place, while retained maps
    /// use the generic exact transport. This avoids adjoining the chord's
    /// endpoint fields and normalization radical to the selected-circle field.
    SelectedChordNormalContact {
        /// Half carrying the chord-normal endpoint.
        semicircle: BezierAlgebraicCuspSemicircle2,
        /// Reference direction before normal rotation.
        anchor_tangent: BezierSelectedChordNormalAnchor2,
        /// Directed chord defining the endpoint normal.
        chord: BezierAlgebraicChord2,
        /// Sign relating the two normal multipliers on this half.
        radial_product_sign: RealSign,
        /// Point shared with the incident geometry.
        point: CurvePoint2,
        /// Context for replaying the retained directions.
        policy: CurveContext,
    },
    /// One exact round-join endpoint whose radial is a retained chord normal
    /// and whose circle chart starts on an analytic-parallel normal.
    ///
    /// The selected center parameter and two independent chord endpoint fields
    /// remain separate. Angular predicates sign only the required
    /// chord/parallel tangent linear combination at the decision boundary.
    SelectedChordParallelNormalContact {
        /// Half whose reference radius follows the parallel normal.
        semicircle: BezierAlgebraicCuspSemicircle2,
        /// Support supplying the reference tangent.
        parallel: BezierParallel2,
        /// Exact source visit where the reference tangent is taken.
        parallel_parameter: CurveParameter2,
        /// Chord supplying the other tangent.
        chord: BezierAlgebraicChord2,
        /// Relative sign of the reference and endpoint normal multipliers.
        radial_product_sign: RealSign,
        /// Selected join endpoint retained for incidence.
        point: CurvePoint2,
        /// Context for reusing the angular construction.
        policy: CurveContext,
    },
    /// Select one chart of an isolated circle-pair intersection.
    Pair {
        /// Joint angular equations for both selected circles.
        map: BezierAlgebraicCuspSemicirclePairParameterMap2,
        /// Common branch identifying the same point in both charts.
        contact: BezierAlgebraicCuspSemicirclePairContact2,
        /// Order on the first circle if true and the second otherwise.
        first: bool,
    },
    /// Locate the circle cut corresponding to a line contact.
    Chord {
        /// Incidence and angle equations for this chord.
        map: BezierAlgebraicCuspSemicircleChordParameterMap2,
        /// Selected intersection on the retained line.
        contact: BezierAlgebraicCuspSemicircleChordContact2,
    },
    /// Locate an overlap boundary supplied by the other half.
    PairOverlap {
        /// Supporting coincidence proof with both chart frames.
        overlap: BezierAlgebraicCuspSemicirclePairOverlap2,
        /// Endpoint label in the chart that owns the boundary.
        endpoint: BezierAlgebraicCuspSemicirclePairEndpoint2,
        /// True when expressing the boundary on the first half.
        first: bool,
    },
    /// Carry a cut through a monotone coincident arc.
    PairOverlapMap {
        /// Shared correspondence, including traversal orientation.
        overlap: BezierAlgebraicCuspSemicirclePairOverlap2,
        /// Cut already known to lie in the common arc.
        source: BezierAlgebraicCuspSemicircleParameter2,
        /// True for transport from the first chart into the second.
        source_first: bool,
    },
    /// A mapped local parameter transported by one certified similarity.
    ///
    /// The selected-circle chart is similarity covariant: its scalar
    /// parameter is unchanged even under reflection because the transformed
    /// frame, signed radius, and traversal turn are reflected together.  The
    /// source parameter therefore remains the exact ordering authority while
    /// `point` retains the transformed Cartesian evidence without constructing
    /// a compositum for either selected field.
    SimilarityTransport {
        /// Transformed half with the transported frame.
        semicircle: BezierAlgebraicCuspSemicircle2,
        /// Original cut whose local scalar order is preserved.
        source: BezierAlgebraicCuspSemicircleParameter2,
        /// Image of the source point in the new coordinates.
        point: CurvePoint2,
        /// Context required to reuse this transport.
        policy: CurveContext,
    },
    /// Exact angular transport on one selected supporting circle chart.
    ///
    /// `half_angle` is the coefficient of the positive-orientation Mobius
    /// transform of `source`. On the source half it is the physical
    /// `tan(theta / 2)`. On the complementary half it is that value's negative
    /// reciprocal; zero names the diameter antipode. `point` retains the
    /// physical center-relative rotation independently of this compact chart
    /// coordinate.
    Chamfer {
        /// Destination half after the angular displacement.
        semicircle: BezierAlgebraicCuspSemicircle2,
        /// Cut before the chord setback.
        source: BezierAlgebraicCuspSemicircleParameter2,
        /// Signed coefficient in the destination chart.
        half_angle: Real,
        /// Rotated endpoint preserved for subsequent incidence queries.
        point: CurvePoint2,
        /// Context under which the setback was constructed.
        policy: CurveContext,
    },
}

/// Borrow the source of a mapped tangent predicate together with its ordinary
/// parameter and retained proof context.
enum BezierAlgebraicCuspSemicircleMappedTangentSource2<'a> {
    /// Differentiate the rational chart in homogeneous coordinates.
    Rational {
        /// Rational support at the contact.
        curve: &'a RationalBezier2,
        /// Source visit for evaluating the tangent numerator.
        parameter: &'a BezierParameter2,
        /// Context of the rational contact.
        policy: CurveContext,
    },
    /// Use the differential of the parallel's underlying span.
    Parallel {
        /// Offset carrying the source differential.
        parallel: &'a BezierParallel2,
        /// Source visit before offsetting.
        parameter: &'a BezierParameter2,
        /// Context of the parallel contact.
        policy: CurveContext,
    },
}

/// Own the source cut of a circle point for later inversion on another carrier.
#[derive(Clone)]
enum BezierAlgebraicCuspSemicircleMappedPointParameter2 {
    /// The source coordinate is self-contained.
    Ordinary(
        /// Represented scalar or isolated univariate root.
        BezierParameter2,
    ),
    /// The coordinate depends on another selected root.
    Selected(
        /// Local parameter and the base selection defining its fiber.
        BezierAlgebraicSelectedFiberParameter2,
    ),
}

/// Companion curve and certified visit used to recover every target parameter for
/// a mapped circle point.
enum BezierAlgebraicCuspSemicircleMappedPointSource2 {
    /// Recover the point through its rational chart.
    Rational {
        /// Source span for intersection with the target.
        curve: RationalBezier2,
        /// Retained source cut used to filter candidate visits.
        parameter: BezierAlgebraicCuspSemicircleMappedPointParameter2,
        /// Context of the rational incidence proof.
        policy: CurveContext,
    },
    /// Recover the point through an analytic offset.
    Parallel {
        /// Support whose regular local chart contains the visit.
        parallel: BezierParallel2,
        /// Parameter of the underlying span at the retained visit.
        parameter: BezierAlgebraicCuspSemicircleMappedPointParameter2,
        /// Context of the analytic incidence proof.
        policy: CurveContext,
    },
}

/// Borrow a mapped cut across inverse queries while preserving its root
/// dependencies.
#[derive(Clone, Copy)]
enum BezierAlgebraicCuspSemicircleMappedPointParameterRef2<'a> {
    /// Evaluate in one source variable.
    Ordinary(
        /// Original represented or isolated source parameter.
        &'a BezierParameter2,
    ),
    /// Evaluate over the selected base root.
    Selected(
        /// Dependent source cut with its fiber selection.
        &'a BezierAlgebraicSelectedFiberParameter2,
    ),
}

impl BezierAlgebraicCuspSemicircleMappedPointParameterRef2<'_> {
    /// Sign an ascending-power polynomial at this cut. For a fiber, lift the
    /// polynomial as constant in the base variable and propagate any undecided
    /// predicate.
    fn polynomial_sign(
        self,
        coefficients: &[Real],
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        match self {
            Self::Ordinary(parameter) => {
                signed_coefficients_at_parameter(coefficients, parameter, policy)
            }
            Self::Selected(parameter) => parameter.predicate_sign(
                &bivariate_outer_product(&[Real::one()], coefficients)?,
                policy,
            ),
        }
    }

    /// Clone the cut into the common region carrier with the original root
    /// selection intact.
    fn to_curve_region_parameter(self) -> CurveParameter2 {
        match self {
            Self::Ordinary(parameter) => CurveParameter2::from(parameter.clone()),
            Self::Selected(parameter) => CurveParameter2::from_selected_fiber(parameter.clone()),
        }
    }

    /// Keep the target of each pair whose source equals this visit. An unresolved
    /// equality prevents publication of the entire list.
    fn matching_target_parameters(
        self,
        pairs: impl IntoIterator<Item = (CurveParameter2, CurveParameter2)>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<CurveParameter2>>> {
        let mut retained = Vec::new();
        for (candidate_source, candidate_target) in pairs {
            let same = self
                .to_curve_region_parameter()
                .same_value(&candidate_source, policy)?;
            match same {
                Classification::Decided(true) => retained.push(candidate_target),
                Classification::Decided(false) => {}
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
        Ok(Classification::Decided(retained))
    }
}

/// Collapses duplicate parameter evidence before it becomes a topology event.
/// Distinct intersection authorities may certify the same image through an
/// isolated contact, a structural overlap, and an extracted component. Only a
/// strict exact equality may remove one candidate; an undecided comparison
/// conservatively retains both.
fn decided_mapped_point_parameters(
    mut parameters: Vec<CurveParameter2>,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<Vec<CurveParameter2>>>> {
    let mut candidate = 1_usize;
    while candidate < parameters.len() {
        let mut duplicate = false;
        let current = &parameters[candidate];
        for retained in &parameters[..candidate] {
            let same = selected_fiber::strict_fiber_comparison(
                retained.as_selected_fiber(),
                current.as_selected_fiber(),
                policy,
                || retained.same_value(current, policy),
            )?;
            if decided!(crate::policy::optional_predicate(same), Ok) == Some(true) {
                duplicate = true;
                break;
            }
        }
        if duplicate {
            parameters.remove(candidate);
        } else {
            candidate += 1;
        }
    }
    Ok(crate::policy::decided_after_work(Some(parameters)))
}

impl BezierAlgebraicCuspSemicircleMappedTangentSource2<'_> {
    /// Recover the context governing reuse of this tangent.
    fn policy(&self) -> CurveContext {
        match self {
            Self::Rational { policy, .. } | Self::Parallel { policy, .. } => *policy,
        }
    }

    /// Borrow the ordinary cut at which the two components must be signed.
    fn parameter(&self) -> &BezierParameter2 {
        match self {
            Self::Rational { parameter, .. } | Self::Parallel { parameter, .. } => parameter,
        }
    }

    /// Return unnormalized x and y tangent polynomials in ascending powers. Use
    /// the rational derivative numerator or the parallel's source differential,
    /// propagating failures in either construction.
    fn tangent_power_basis(&self) -> CurveResult<[Vec<Real>; 2]> {
        match self {
            Self::Rational { curve, .. } => {
                rational_parametric_tangent_numerator(curve.homogeneous_power_basis()?)
            }
            Self::Parallel { parallel, .. } => {
                let differential = parallel.differential()?;
                Ok([
                    differential.tangent_x.clone(),
                    differential.tangent_y.clone(),
                ])
            }
        }
    }
}

/// Isolating bounds schedule a local carrier query; the retained parameter
/// still owns its point. Pointwise nonvanishing guarantees that a regular
/// neighborhood exists, even when the unused native chart has poles or cusps.
fn mapped_point_regular_source_range(
    parallel: &BezierParallel2,
    parameter: BezierAlgebraicCuspSemicircleMappedPointParameterRef2<'_>,
    policy: &CurveContext,
) -> CurveResult<Classification<CurveParameterRange2>> {
    policy.strict_predicate_pass(|| {
        let source = parallel.source_power_basis()?;
        let speed = parallel_speed_squared_polynomial(parallel.differential()?)?;
        for polynomial in source.weight.into_iter().chain(std::iter::once(&speed[..])) {
            match parameter.polynomial_sign(polynomial, policy)? {
                Classification::Decided(RealSign::Positive | RealSign::Negative) => {}
                Classification::Decided(RealSign::Zero) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
        }
        let parameter = parameter.to_curve_region_parameter();
        let mut steps = 0_usize;
        let mut radius = Real::one();
        loop {
            let refined = decided!(parameter.refined_for_finite_envelope(steps, policy)?, Ok);
            let Some((lower, upper)) = refined.finite_envelope_bounds() else {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            };
            let (lower, upper) = match compare_reals(lower, upper, policy) {
                Some(std::cmp::Ordering::Less) => (lower.clone(), upper.clone()),
                Some(std::cmp::Ordering::Equal) => (lower - &radius, upper + &radius),
                Some(std::cmp::Ordering::Greater) => return Err(CurveError::InvalidBezierRange),
                None => return Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
            };
            let range = CurveParameterRange2::new_validated(lower.into(), upper.into());
            let mut regular = true;
            for polynomial in source.weight.into_iter().chain(std::iter::once(&speed[..])) {
                let nonzero = polynomial_is_nonzero_on_parameter_range(polynomial, &range, policy)?;
                if decided!(crate::policy::optional_predicate(nonzero), Ok) != Some(true) {
                    regular = false;
                    break;
                }
            }
            if regular {
                return Ok(Classification::Decided(range));
            }
            radius = (radius / Real::from(2)).expect("two is nonzero");
            steps = steps
                .checked_mul(2)
                .and_then(|steps| steps.checked_add(1))
                .ok_or_else(|| {
                    CurveError::Topology("local point carrier refinement overflow".into())
                })?;
        }
    })
}

/// Append a complete batch, even an empty one. A missing batch returns false.
/// Propagate uncertainty and any refusal of shared work before modifying the
/// list.
fn append_mapped_point_parameters(
    candidates: &mut Vec<CurveParameter2>,
    mapped: Classification<Option<Vec<CurveParameter2>>>,
) -> Classification<bool> {
    match crate::policy::classification_after_work(mapped) {
        Classification::Decided(Some(mut mapped)) => {
            candidates.append(&mut mapped);
            Classification::Decided(true)
        }
        Classification::Decided(None) => Classification::Decided(false),
        Classification::Uncertain(reason) => Classification::Uncertain(reason),
    }
}

/// Combine isolated visits and component images only after a complete solve.
/// Missing evidence for a required component leaves the finite inverse
/// unavailable. A proved empty inverse returns an empty list. Propagate resource
/// failures through duplicate removal and publication.
fn finish_mapped_point_parameter_candidates(
    mut candidates: Vec<CurveParameter2>,
    component_overlaps: &[BezierParameterComponentOverlap2],
    parameter_components: &[BezierParallelPairIntersectionParameterComponent2],
    overlaps: &[RationalBezierIntersectionOverlap2],
    overlap_curves: Option<(&RationalBezier2, &RationalBezier2)>,
    parameter: BezierAlgebraicCuspSemicircleMappedPointParameterRef2<'_>,
    complete: bool,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<Vec<CurveParameter2>>>> {
    decided!(crate::policy::decided_after_work(()), Ok);
    if !complete {
        return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
    }
    let component_overlap_decided = decided!(
        append_mapped_point_parameters(
            &mut candidates,
            mapped_point_parameters_through_component_overlaps(
                component_overlaps,
                CurveResultantParameter::First,
                parameter,
                policy,
            )?,
        ),
        Ok
    );
    let has_parameter_components = !parameter_components.is_empty();
    let parameter_component_decided = decided!(
        append_mapped_point_parameters(
            &mut candidates,
            mapped_point_parameters_through_parameter_components(
                parameter_components
                    .iter()
                    .map(|component| (component.first_parameter(), component.second_parameter())),
                parameter,
                policy,
            )?,
        ),
        Ok
    );
    if has_parameter_components && !parameter_component_decided {
        return Ok(Classification::Decided(None));
    }
    let has_overlap = !overlaps.is_empty();
    let overlap_decided = if has_overlap {
        let Some((source_curve, target_curve)) = overlap_curves else {
            return Ok(Classification::Decided(None));
        };
        decided!(
            append_mapped_point_parameters(
                &mut candidates,
                mapped_point_parameters_through_rational_overlaps(
                    overlaps,
                    source_curve,
                    target_curve,
                    CurveResultantParameter::First,
                    parameter,
                    policy,
                )?,
            ),
            Ok
        )
    } else {
        false
    };
    if has_overlap && !overlap_decided {
        return Ok(Classification::Decided(None));
    }
    if !candidates.is_empty()
        || component_overlap_decided
        || parameter_component_decided
        || overlap_decided
    {
        decided_mapped_point_parameters(candidates, policy)
    } else if complete {
        Ok(Classification::Decided(Some(Vec::new())))
    } else {
        Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
    }
}

/// Map the retained cut through each component under strict predicates. No
/// components yields no batch. A batch may be empty when the cut lies outside
/// every component.
fn mapped_point_parameters_through_component_overlaps(
    overlaps: &[BezierParameterComponentOverlap2],
    retained_parameter: CurveResultantParameter,
    parameter: BezierAlgebraicCuspSemicircleMappedPointParameterRef2<'_>,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<Vec<CurveParameter2>>>> {
    if overlaps.is_empty() {
        return Ok(Classification::Decided(None));
    }
    let parameter = parameter.to_curve_region_parameter();
    let mut mapped = Vec::with_capacity(overlaps.len());
    for overlap in overlaps {
        // Selected maps admit each new fiber before their own strict
        // comparisons. Wrapping projection in a strict pass here would
        // prevent the newly isolated image from replaying its receipt.
        let map = || overlap.map_curve_parameter(retained_parameter, &parameter, policy);
        let image = if parameter.as_selected_fiber().is_some() {
            map()
        } else {
            policy.strict_predicate_pass(map)
        };
        match image? {
            Classification::Decided(Some(parameter)) => mapped.push(parameter),
            Classification::Decided(None) => {}
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
    #[cfg(feature = "dispatch-trace")]
    hyperreal::dispatch_trace::record(
        "hypercurve",
        "mapped-circle-point-inverse",
        "parameter-component-map",
    );
    Ok(Classification::Decided(Some(mapped)))
}

/// Collect fixed target coordinates of components compatible with this cut. An
/// absent source coordinate admits every cut. A matching component free in the
/// target prevents a finite list, as does a component free in both coordinates.
fn mapped_point_parameters_through_parameter_components<'a>(
    components: impl IntoIterator<Item = (Option<&'a BezierParameter2>, Option<&'a BezierParameter2>)>,
    parameter: BezierAlgebraicCuspSemicircleMappedPointParameterRef2<'_>,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<Vec<CurveParameter2>>>> {
    policy.strict_predicate_pass(|| {
        let mut saw_component = false;
        let mut mapped = Vec::new();
        for (source, target) in components {
            saw_component = true;
            match (source, target) {
                (None, Some(target)) => {
                    mapped.push(CurveParameter2::from(target.clone()));
                }
                (Some(source), Some(target)) => {
                    match parameter
                        .to_curve_region_parameter()
                        .same_value(&source.clone().into(), policy)?
                    {
                        Classification::Decided(true) => {
                            mapped.push(CurveParameter2::from(target.clone()));
                        }
                        Classification::Decided(false) => {}
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                }
                (Some(source), None) => {
                    match parameter
                        .to_curve_region_parameter()
                        .same_value(&source.clone().into(), policy)?
                    {
                        Classification::Decided(true) => {
                            return Ok(Classification::Decided(None));
                        }
                        Classification::Decided(false) => {}
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                }
                (None, None) => return Ok(Classification::Decided(None)),
            }
        }
        if !saw_component {
            return Ok(Classification::Decided(None));
        }
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "mapped-circle-point-inverse",
            "point-parameter-component",
        );
        Ok(Classification::Decided(Some(mapped)))
    })
}

/// Orient rational overlaps from the retained carrier and map every containing
/// cell under strict predicates. An unavailable correspondence prevents
/// completion. A certified cell missing its required image is a topology error.
fn mapped_point_parameters_through_rational_overlaps(
    overlaps: &[RationalBezierIntersectionOverlap2],
    source_curve: &RationalBezier2,
    target_curve: &RationalBezier2,
    source_parameter: CurveResultantParameter,
    parameter: BezierAlgebraicCuspSemicircleMappedPointParameterRef2<'_>,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<Vec<CurveParameter2>>>> {
    if overlaps.is_empty() {
        return Ok(Classification::Decided(None));
    }
    let source = parameter.to_curve_region_parameter();
    let mut mapped = Vec::with_capacity(overlaps.len());
    for authored_overlap in overlaps {
        let swapped;
        let overlap = match source_parameter {
            CurveResultantParameter::First => authored_overlap,
            CurveResultantParameter::Second => {
                swapped = swapped_parallel_overlap(authored_overlap);
                &swapped
            }
        };
        let correspondence = decided!(
            RationalBezierOverlapParameterCorrespondence2::for_overlap(
                source_curve,
                target_curve,
                overlap,
                policy,
            ),
            Ok
        );
        if matches!(
            (&correspondence, parameter),
            (
                RationalBezierOverlapParameterCorrespondence2::General { .. },
                BezierAlgebraicCuspSemicircleMappedPointParameterRef2::Selected(_),
            )
        ) {
            return Ok(Classification::Decided(None));
        }
        match policy.strict_predicate_pass(|| {
            overlap_parameter_is_in_range(&source, overlap.first_range(), true, policy)
        })? {
            Classification::Decided(true) => {}
            Classification::Decided(false) => continue,
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
        match policy.strict_predicate_pass(|| {
            correspondence.map_first_to_second_region_parameter(
                &source,
                overlap.first_range(),
                overlap.second_range(),
                policy,
            )
        })? {
            Classification::Decided(Some(parameter)) => mapped.push(parameter),
            Classification::Decided(None) => {
                return Err(CurveError::Topology(
                    "a certified overlap omitted its retained point correspondence".into(),
                ));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
    #[cfg(feature = "dispatch-trace")]
    hyperreal::dispatch_trace::record(
        "hypercurve",
        "mapped-circle-point-inverse",
        "rational-overlap-parameter-map",
    );
    Ok(Classification::Decided(Some(mapped)))
}

/// Encloses one exact analytic-parallel point without adjoining its normalized
/// tangent field to the retained source parameter.
fn analytic_parallel_point_bounds_refined(
    parallel: &BezierParallel2,
    parameter: &BezierParameter2,
    tangent_distance: &Real,
    translation_x: &Real,
    translation_y: &Real,
    refinement_steps: usize,
    policy: &CurveContext,
) -> Classification<Aabb2> {
    decided!(crate::policy::decided_after_work(()));
    let parameter = decided!(
        parameter
            .clone()
            .refined_isolating_interval(refinement_steps, policy)
            .unwrap_or_else(crate::policy::projection_failure)
    );
    let parameter = real_interval_from_parameter(&parameter);
    analytic_parallel_point_bounds_over_interval(
        parallel,
        &parameter,
        tangent_distance,
        translation_x,
        translation_y,
    )
}

/// Enclose a retained visit on the supplied isolator without further
/// refinement. Use its one-sided frame when present and include both
/// tangent displacement and translation.
fn retained_analytic_parallel_point_bounds_at_bezier_parameter(
    point: &BezierAnalyticParallelPoint2,
    parameter: &BezierParameter2,
) -> Classification<Aabb2> {
    analytic_parallel_point_bounds_over_interval_with_tangent(
        &point.data.parallel,
        &real_interval_from_parameter(parameter),
        point
            .data
            .frame_tangent
            .as_ref()
            .map(|tangent| (&tangent.x[..], &tangent.y[..])),
        &point.data.tangent_distance,
        &point.data.translation_x,
        &point.data.translation_y,
    )
}

/// Refine the selected parameter by at most the requested number of
/// steps before bounding the rational point on its remaining interval.
fn rational_bezier_point_bounds_refined(
    curve: &RationalBezier2,
    parameter: &BezierParameter2,
    refinement_steps: usize,
    policy: &CurveContext,
) -> Classification<Aabb2> {
    decided!(crate::policy::decided_after_work(()));
    let parameter = decided!(
        parameter
            .clone()
            .refined_isolating_interval(refinement_steps, policy)
            .unwrap_or_else(crate::policy::projection_failure)
    );
    rational_bezier_point_bounds_over_interval(curve, &real_interval_from_parameter(&parameter))
}

/// Enclose the two affine coordinates by interval division. A weight
/// box containing zero prevents a bound even when the selected point
/// itself is finite. Refusal to expand a homogeneous row blocks the bound.
fn rational_bezier_point_bounds_over_interval(
    curve: &RationalBezier2,
    parameter: &RealInterval,
) -> Classification<Aabb2> {
    decided!(crate::policy::decided_after_work(()));
    let source = match curve.homogeneous_power_basis() {
        Ok(source) => source,
        Err(error) => return crate::policy::projection_failure(error),
    };
    let evaluate = |polynomial: &[Real]| RealInterval::evaluate_power_basis(polynomial, parameter);
    let (Some(x), Some(y), Some(weight)) = (
        evaluate(&source.x_numerator),
        evaluate(&source.y_numerator),
        evaluate(&source.weight),
    ) else {
        return Classification::Uncertain(UncertaintyReason::Ordering);
    };
    let (Some(x), Some(y)) = (x.divide(&weight), y.divide(&weight)) else {
        return Classification::Uncertain(UncertaintyReason::Ordering);
    };
    crate::policy::decided_after_work(Aabb2::new_unchecked(
        Point2::new(x.lower, y.lower),
        Point2::new(x.upper, y.upper),
    ))
}

/// Bound a displaced and translated point using the source differential
/// when either signed displacement requires a unit frame.
fn analytic_parallel_point_bounds_over_interval(
    parallel: &BezierParallel2,
    parameter: &RealInterval,
    tangent_distance: &Real,
    translation_x: &Real,
    translation_y: &Real,
) -> Classification<Aabb2> {
    analytic_parallel_point_bounds_over_interval_with_tangent(
        parallel,
        parameter,
        None,
        tangent_distance,
        translation_x,
        translation_y,
    )
}

/// Enclose the source, add signed normal and tangent offsets, then
/// translate. Use the supplied tangent polynomials in place of the
/// source derivative for a retained one-sided frame. An unresolved
/// weight or speed division leaves the bound undecided. Propagate
/// resource failures while expanding the source or its differential.
fn analytic_parallel_point_bounds_over_interval_with_tangent(
    parallel: &BezierParallel2,
    parameter: &RealInterval,
    frame_tangent: Option<(&[Real], &[Real])>,
    tangent_distance: &Real,
    translation_x: &Real,
    translation_y: &Real,
) -> Classification<Aabb2> {
    decided!(crate::policy::decided_after_work(()));
    let evaluate = |polynomial: &[Real]| RealInterval::evaluate_power_basis(polynomial, parameter);
    let source = match parallel.source_power_basis() {
        Ok(source) => source,
        Err(error) => return crate::policy::projection_failure(error),
    };
    let (Some(mut point_x), Some(mut point_y)) =
        (evaluate(source.x_numerator), evaluate(source.y_numerator))
    else {
        return Classification::Uncertain(UncertaintyReason::Ordering);
    };
    if let Some(weight) = source.weight {
        let Some(weight) = evaluate(weight) else {
            return Classification::Uncertain(UncertaintyReason::Ordering);
        };
        let (Some(x), Some(y)) = (point_x.divide(&weight), point_y.divide(&weight)) else {
            return Classification::Uncertain(UncertaintyReason::Ordering);
        };
        point_x = x;
        point_y = y;
    }
    // A zero displacement is the source point even at a stationary
    // parameter. Only nonzero normal or tangent offsets need a unit frame.
    if parallel.distance().zero_status() != ZeroKnowledge::Zero
        || tangent_distance.zero_status() != ZeroKnowledge::Zero
    {
        let differential;
        let (frame_tangent_x, frame_tangent_y) = match frame_tangent {
            Some(tangent) => tangent,
            None => {
                differential = match parallel.differential() {
                    Ok(differential) => differential,
                    Err(error) => return crate::policy::projection_failure(error),
                };
                (&differential.tangent_x[..], &differential.tangent_y[..])
            }
        };
        let (Some(tangent_x), Some(tangent_y)) =
            (evaluate(frame_tangent_x), evaluate(frame_tangent_y))
        else {
            return Classification::Uncertain(UncertaintyReason::Ordering);
        };
        let Some(speed) = tangent_x
            .square()
            .and_then(|x| tangent_y.square().map(|y| x.add(&y)))
            .and_then(|speed_squared| speed_squared.nonnegative_square_root(None))
        else {
            return Classification::Uncertain(UncertaintyReason::Ordering);
        };
        let Some(normal_x) = (RealInterval {
            lower: -tangent_y.upper.clone(),
            upper: -tangent_y.lower.clone(),
        })
        .divide(&speed) else {
            return Classification::Uncertain(UncertaintyReason::Ordering);
        };
        let Some(normal_y) = tangent_x.divide(&speed) else {
            return Classification::Uncertain(UncertaintyReason::Ordering);
        };
        let distance = RealInterval {
            lower: parallel.distance().clone(),
            upper: parallel.distance().clone(),
        };
        let tangent_distance = RealInterval {
            lower: tangent_distance.clone(),
            upper: tangent_distance.clone(),
        };
        let (
            Some(normal_offset_x),
            Some(normal_offset_y),
            Some(tangent_offset_x),
            Some(tangent_offset_y),
        ) = (
            normal_x.multiply(&distance),
            normal_y.multiply(&distance),
            tangent_x
                .divide(&speed)
                .and_then(|unit| unit.multiply(&tangent_distance)),
            tangent_y
                .divide(&speed)
                .and_then(|unit| unit.multiply(&tangent_distance)),
        )
        else {
            return Classification::Uncertain(UncertaintyReason::Ordering);
        };
        point_x = point_x.add(&normal_offset_x).add(&tangent_offset_x);
        point_y = point_y.add(&normal_offset_y).add(&tangent_offset_y);
    }
    let point_x = point_x.add(&RealInterval {
        lower: translation_x.clone(),
        upper: translation_x.clone(),
    });
    let point_y = point_y.add(&RealInterval {
        lower: translation_y.clone(),
        upper: translation_y.clone(),
    });
    crate::policy::decided_after_work(Aabb2::new_unchecked(
        Point2::new(point_x.lower, point_y.lower),
        Point2::new(point_x.upper, point_y.upper),
    ))
}

/// Recovers every common zero at one parameter already represented in a
/// single selected algebraic field.
///
/// Either equation is a complete candidate projection. The other is replayed
/// in the same correlated fiber, rejecting conjugate and repeated-coordinate
/// roots without constructing a Cartesian primitive element. An optional
/// positive branch predicate selects one sheet of an implicit carrier.
fn one_field_common_zero_parameter_candidates(
    parameter: BezierAlgebraicCuspSemicircleMappedPointParameterRef2<'_>,
    first: &BivariatePolynomial,
    second: &BivariatePolynomial,
    positive_branch: Option<&BivariatePolynomial>,
    range: &CurveParameterRange2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<Vec<CurveParameter2>>>> {
    use crate::policy::{classification_after_work, decided_after_work, optional_predicate};
    decided!(decided_after_work(()), Ok);
    let mut last_reason = UncertaintyReason::Unsupported;
    let mut identically_zero = 0;
    for (incidence, replay) in [(first, second), (second, first)] {
        let projection = match parameter {
            BezierAlgebraicCuspSemicircleMappedPointParameterRef2::Ordinary(
                BezierParameter2::Algebraic(parameter),
            ) => selected_fiber_parameters_in_range(incidence, parameter, range, policy)?,
            BezierAlgebraicCuspSemicircleMappedPointParameterRef2::Selected(parameter) => {
                selected_fiber_polynomial_relation_parameters(parameter, incidence, range, policy)?
            }
            BezierAlgebraicCuspSemicircleMappedPointParameterRef2::Ordinary(
                BezierParameter2::Exact(_),
            ) => unreachable!("represented parameters use scalar point incidence"),
        };
        let candidates = match classification_after_work(projection) {
            Classification::Decided(Some(candidates)) => candidates,
            Classification::Decided(None) => {
                identically_zero += 1;
                continue;
            }
            Classification::Uncertain(reason) => {
                if reason.is_resource_failure() {
                    return Ok(Classification::Uncertain(reason));
                }
                last_reason = reason;
                continue;
            }
        };
        let mut retained = Vec::with_capacity(candidates.len());
        let mut retry_reason = None;
        for candidate in candidates {
            // The desired sheet is strictly positive. Reject an unsigned
            // candidate before asking whether its remaining incidence is zero.
            let sign = |predicate: &BivariatePolynomial| match parameter {
                BezierAlgebraicCuspSemicircleMappedPointParameterRef2::Ordinary(_) => {
                    candidate.predicate_sign(predicate, policy)
                }
                BezierAlgebraicCuspSemicircleMappedPointParameterRef2::Selected(source) => {
                    algebraic_selected_fiber_pair_predicate_sign(
                        source, &candidate, predicate, policy,
                    )
                }
            };
            if let Some(branch) = positive_branch {
                let branch_sign = sign(branch)?;
                match classification_after_work(branch_sign) {
                    Classification::Decided(RealSign::Positive) => {}
                    Classification::Decided(RealSign::Negative | RealSign::Zero) => continue,
                    Classification::Uncertain(reason) => {
                        retry_reason = Some(reason);
                        break;
                    }
                }
            }
            let replay_zero =
                if let BezierAlgebraicCuspSemicircleMappedPointParameterRef2::Selected(source) =
                    parameter
                    && matches!(
                        decided!(
                            optional_predicate(sign(&bivariate_parameter_derivative(
                                incidence,
                                CurveResultantParameter::Second
                            ))?),
                            Ok
                        ),
                        Some(RealSign::Negative | RealSign::Positive)
                    )
                {
                    // Projection already proved this incidence at the selected
                    // pair. Its nonzero derivative makes it a simple local root
                    // authority, avoiding the larger conjugate image norm.
                    algebraic_selected_fiber_pair_projected_root_via_subresultants(
                        source,
                        &candidate,
                        replay,
                        Some(incidence),
                        policy,
                    )?
                } else {
                    sign(replay)?.map(|sign| sign == RealSign::Zero)
                };
            match classification_after_work(replay_zero) {
                Classification::Decided(true) => {}
                Classification::Decided(false) => continue,
                Classification::Uncertain(reason) => {
                    retry_reason = Some(reason);
                    break;
                }
            }
            retained.push(CurveParameter2::from_selected_fiber(candidate));
        }
        if let Some(reason) = retry_reason {
            if reason.is_resource_failure() {
                return Ok(Classification::Uncertain(reason));
            }
            last_reason = reason;
            continue;
        }
        return Ok(decided_after_work(Some(retained)));
    }
    if identically_zero == 2 {
        if let Some(branch) = positive_branch {
            // The caller proved a finite, regular source frame. With both
            // incidence equations identically zero and nonzero displacement,
            // the normal branch cannot vanish anywhere in this interval.
            // Its sign at one interior point therefore owns the whole fiber.
            let sample = decided!(range.strict_interior_scalar(policy)?, Ok);
            match parameter.polynomial_sign(
                &decided!(
                    coefficient_storage(bivariate_specialize_second(branch, &sample)),
                    Ok
                ),
                policy,
            )? {
                Classification::Decided(RealSign::Positive) => {}
                Classification::Decided(RealSign::Negative) => {
                    return Ok(Classification::Decided(Some(Vec::new())));
                }
                Classification::Decided(RealSign::Zero) => {
                    return Err(CurveError::Topology(
                        "implicit carrier branch vanished on a certified regular component".into(),
                    ));
                }
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
        }
        // An empty inverse and an entire parameter fiber are distinct.
        return Ok(Classification::Decided(None));
    }
    Ok(Classification::Uncertain(last_reason))
}

/// Inverts an exact or singly-selected point on a finite target domain.
/// Rational curves use the zero-distance specialization: unsquared coordinate
/// incidence needs no normal, even at stationary or constant source points.
/// Nonzero offsets retain correlated incidence and signed normal-sheet replay.
fn one_field_point_parameter_candidates(
    point: &CurvePoint2,
    target: &BezierParallel2,
    range: &CurveParameterRange2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<Vec<CurveParameter2>>>> {
    decided!(crate::policy::decided_after_work(()), Ok);
    if let CurvePoint2(CurvePointData2::Exact(point)) = point {
        // Keep the scalar GCD path for an already represented point.
        return Ok(target.point_incidence(point, range, policy)?.map(
            |incidence| match incidence {
                BezierParallelIncidence2::Parameters(parameters) => {
                    Some(curve_region_parameters_from_bezier(parameters))
                }
                BezierParallelIncidence2::EntireCurve => None,
            },
        ));
    }
    let point = decided!(algebraic_axis_point_coordinates(point, policy)?, Ok);
    parametric_point_parameter_candidates(
        BezierAlgebraicCuspSemicircleMappedPointParameterRef2::Ordinary(&point.parameter),
        [&point.x, &point.y, &point.denominator],
        target,
        range,
        policy,
    )
}

/// Homogeneous point incidence retains the source scalar's native authority.
/// Only its local denominator sign is required, including negative weights.
fn parametric_point_parameter_candidates(
    parameter: BezierAlgebraicCuspSemicircleMappedPointParameterRef2<'_>,
    [x, y, weight]: [&[Real]; 3],
    target: &BezierParallel2,
    range: &CurveParameterRange2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<Vec<CurveParameter2>>>> {
    decided!(crate::policy::decided_after_work(()), Ok);
    let weight_sign = match parameter.polynomial_sign(weight, policy)? {
        Classification::Decided(RealSign::Zero) => {
            return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
        }
        Classification::Decided(sign) => sign,
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    let represented = match parameter {
        BezierAlgebraicCuspSemicircleMappedPointParameterRef2::Ordinary(
            BezierParameter2::Exact(value),
        ) => Some(value),
        BezierAlgebraicCuspSemicircleMappedPointParameterRef2::Ordinary(
            BezierParameter2::Algebraic(_),
        ) => None,
        BezierAlgebraicCuspSemicircleMappedPointParameterRef2::Selected(value) => {
            value.represented_value()
        }
    };
    if let Some(value) = represented {
        let evaluate = |coefficients: &[Real]| {
            coefficients
                .iter()
                .rev()
                .fold(Real::zero(), |sum, coefficient| sum * value + coefficient)
        };
        let denominator = evaluate(weight);
        let point = Point2::new(
            (evaluate(x) / &denominator).expect("the selected denominator is nonzero"),
            (evaluate(y) / &denominator).expect("the selected denominator is nonzero"),
        );
        return one_field_point_parameter_candidates(&point.into(), target, range, policy);
    }
    let recover = |first: &BivariatePolynomial,
                   second: &BivariatePolynomial,
                   positive_branch: Option<&BivariatePolynomial>| {
        one_field_common_zero_parameter_candidates(
            parameter,
            first,
            second,
            positive_branch,
            range,
            policy,
        )
    };
    let distance_sign = match real_sign(target.distance(), policy) {
        Some(sign) => sign,
        None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
    };
    let source = target.source_power_basis()?;
    if let Classification::Uncertain(reason) = target.certify_source_frame_in_domain(
        SelectedThirdAxisDomain2::Finite(range),
        None,
        policy,
    )? {
        return Ok(Classification::Uncertain(reason));
    }

    let unit_weight = [Real::one()];
    let source_weight = source.weight.unwrap_or(&unit_weight);
    let delta_x = bivariate_subtract(
        &bivariate_outer_product(x, source_weight)?,
        &bivariate_outer_product(weight, source.x_numerator)?,
    );
    let delta_y = bivariate_subtract(
        &bivariate_outer_product(y, source_weight)?,
        &bivariate_outer_product(weight, source.y_numerator)?,
    );
    if distance_sign == RealSign::Zero {
        return recover(&delta_x, &delta_y, None);
    }
    let differential = target.differential()?;
    let tangent_x = bivariate_outer_product(&[Real::one()], &differential.tangent_x)?;
    let tangent_y = bivariate_outer_product(&[Real::one()], &differential.tangent_y)?;
    let orthogonality = bivariate_add(
        &bivariate_multiply(&delta_x, &tangent_x),
        &bivariate_multiply(&delta_y, &tangent_y),
    );
    let common_weight = bivariate_outer_product(weight, source_weight)?;
    let distance_squared = target.distance() * target.distance();
    let distance_relation = bivariate_subtract(
        &bivariate_add(
            &bivariate_multiply(&delta_x, &delta_x),
            &bivariate_multiply(&delta_y, &delta_y),
        ),
        &bivariate_scale(
            bivariate_multiply(&common_weight, &common_weight),
            &distance_squared,
        ),
    );
    let orientation = bivariate_subtract(
        &bivariate_multiply(&delta_y, &tangent_x),
        &bivariate_multiply(&delta_x, &tangent_y),
    );
    let orientation = if source.weight.is_some() {
        bivariate_multiply(
            &orientation,
            &bivariate_outer_product(&[Real::one()], source_weight)?,
        )
    } else {
        orientation
    };
    let signed_distance = if weight_sign == RealSign::Negative {
        -target.distance()
    } else {
        target.distance().clone()
    };
    let branch = bivariate_scale(orientation, &signed_distance);
    recover(&orthogonality, &distance_relation, Some(&branch))
}

/// One-word exact subfragment of an algebraic-cusp semicircle.
///
/// The retained local range is ascending; `reversed` records traversal. The
/// range may use exact represented endpoints or mapped contact cuts without
/// materializing the selected cusp fields into a high-degree scalar tower.
#[derive(Clone, Debug)]
pub(crate) struct BezierAlgebraicCuspSemicircleFragment2 {
    /// Shared selected circle, ascending local range and traversal flag.
    data: Arc<BezierAlgebraicCuspSemicircleFragmentData2>,
}

carrier_traits!(BezierAlgebraicCuspSemicircleFragment2 { data });

/// Exact location of a caller-certified incident point on one retained
/// selected-circle fragment. Endpoint names follow fragment traversal rather
/// than the ascending local parameter range.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum BezierAlgebraicCuspSemicircleIncidentLocation2 {
    /// Outside the retained parameter interval, possibly on the same support.
    Exterior,
    /// First visit in fragment traversal order.
    Start,
    /// Strictly between the two retained cuts.
    Interior,
    /// Last visit in fragment traversal order.
    End,
}

/// One-word exact straight chord whose endpoints may remain algebraic.
///
/// The endpoint images are retained independently. In particular, this does
/// not construct a primitive element when a chamfer joins cuts from two
/// unrelated curve fields. Exact predicates combine those fields only at the
/// decision boundary, and `policy` remains part of the carrier so replay
/// cannot silently weaken a STRICT construction.
#[derive(Clone, Debug)]
pub(crate) struct BezierAlgebraicChord2 {
    /// Shared endpoints, traversal chart and retained construction evidence.
    data: triomphe::Arc<BezierAlgebraicChordData2>,
}

/// Deny a specified chord record in a consumer without exposing its
/// private layout. The skipped records must still be completely built.
#[cfg(test)]
pub(crate) fn refuse_chord<T>(skip: usize, query: impl FnOnce() -> T) -> T {
    crate::storage::interrupt_owner::<BezierAlgebraicChordData2, _>(skip, None, query)
}

/// Refuse the first projective chord endpoint source row and then the
/// corresponding embedded point row in independent calls. Match their
/// private types so unrelated two-slot tables cannot intercept the fault.
#[cfg(test)]
pub(crate) fn refuse_projective_chord_rows<T>(query: impl Fn() -> T) -> [T; 2] {
    use crate::storage::refuse_workspace_for;
    [
        refuse_workspace_for::<BezierRecursiveProjectivePointSource2, _>(2, &query),
        refuse_workspace_for::<BezierRecursiveQuadraticProjectivePoint2, _>(2, query),
    ]
}

/// An endpoint or contact displaced along an exact unit direction of a retained chord.
///
/// The shared carrier keeps the two independently selected source endpoints
/// separate and lazily evaluates either the left-normal image
/// `P + d*(-dy, dx)/sqrt(dx^2 + dy^2)` or the tangent image
/// `P + d*(dx, dy)/sqrt(dx^2 + dy^2)`. This is the general counterpart of the
/// represented-unit-tangent fast path: no primitive element, rounded
/// coordinate, or approximate construction fact is introduced.
#[derive(Clone, Debug)]
pub(crate) struct BezierAlgebraicChordParallelPoint2 {
    /// Both ends share the frame, signed distance and derived caches.
    data: triomphe::Arc<BezierAlgebraicChordParallelData2>,
    /// Select the second chord endpoint. An explicit origin uses slot zero.
    at_end: bool,
}

/// One exact point on an analytic Bezier parallel at a retained parameter.
///
/// For the oriented tangent `H` and left quarter turn `J`, the point is
/// `P(t) + (a H + d JH)/|H| + translation`. A retained one-sided frame
/// may replace the raw source tangent. With both distances zero the
/// source needs no tangent. The parameter and normal sheet stay shared
/// across coordinate, incidence and equality queries.
#[derive(Clone, Debug)]
pub(crate) struct BezierAnalyticParallelPoint2 {
    /// Shared source, frame and lazy exact evidence for this point.
    data: Arc<BezierAnalyticParallelPointData2>,
}

/// One selected parallel evaluation with its optional frame and world shift.
#[derive(Debug)]
struct BezierAnalyticParallelPointData2 {
    /// Base curve and signed distance along its left unit normal.
    parallel: BezierParallel2,
    /// Scalar selection in the source chart, before applying either displacement.
    parameter: BezierAnalyticParallelPointParameter2,
    /// Optional source-oriented tangent field after cancelling a common
    /// hodograph factor on one regular branch.  Ordinary parallel points use
    /// the carrier differential directly; source-cusp limit points retain
    /// this field so their unit normal and tangent remain defined at the
    /// singular parameter without changing the open-branch curve carrier.
    frame_tangent: Option<Arc<BezierAnalyticParallelTangentField2>>,
    /// Signed displacement along the source's unit tangent. The parallel
    /// distance already stores the orthogonal unit-normal displacement.
    tangent_distance: Real,
    /// World x shift after both frame displacements.
    translation_x: Real,
    /// World y shift after both frame displacements.
    translation_y: Real,
    /// Construction receipt for this layer. Selected scalar evidence is checked separately.
    policy: CurveContext,
    /// Last reusable box with its query policy and parameter refinement depth.
    bounds_cache: Mutex<Option<(CurveContext, usize, Aabb2)>>,
    /// First successful homogeneous witness with a strictly positive denominator.
    recursive_projective_point: OnceLock<BezierRecursiveQuadraticProjectivePoint2>,
}

/// Oriented tangent polynomials for one regular branch, including its finite limit.
#[derive(Debug, PartialEq)]
struct BezierAnalyticParallelTangentField2 {
    /// Horizontal component in increasing powers of the source parameter.
    x: Vec<Real>,
    /// Vertical component with the same scale and orientation as the horizontal one.
    y: Vec<Real>,
}

/// Retained scalar charts supported by analytic point predicates.
#[derive(Clone, Debug, PartialEq)]
enum BezierAnalyticParallelPointParameter2 {
    /// Represented scalar or an isolated univariate root.
    Bezier(
        /// Original selection and its defining evidence.
        BezierParameter2,
    ),
    /// Root selected over an existing algebraic base.
    SelectedFiber(
        /// Original selection and its defining evidence.
        BezierAlgebraicSelectedFiberParameter2,
    ),
    /// Scalar or root authority in a recursive field.
    RecursiveProjective(
        /// Original selection and its defining evidence.
        BezierRecursiveProjectiveParameter2,
    ),
}

impl BezierAnalyticParallelPointParameter2 {
    /// Enclose the selected parameter in its own chart for a tangent test.
    /// A geometric decline leaves the enclosing box unavailable at this
    /// depth. Propagate invalid input and resource failures before fallback.
    fn tangent_parameter_interval(
        &self,
        steps: usize,
        policy: &CurveContext,
    ) -> CurveResult<Option<RealInterval>> {
        crate::policy::check_curve_work()?;
        let interval = match self {
            Self::Bezier(parameter) => parameter
                .clone()
                .refined_isolating_interval(steps, policy)?
                .map(|refined| real_interval_from_parameter(&refined)),
            Self::SelectedFiber(parameter) => {
                parameter
                    .refined(steps, policy)?
                    .map(|refined| RealInterval {
                        lower: refined.root().lower.clone(),
                        upper: refined.root().upper.clone(),
                    })
            }
            Self::RecursiveProjective(parameter) => {
                parameter.refined(steps, policy)?.map(|refined| {
                    let (lower, upper) = refined.isolating_bounds();
                    RealInterval {
                        lower: lower.clone(),
                        upper: upper.clone(),
                    }
                })
            }
        };
        crate::storage::require_slots(crate::policy::optional_predicate(interval))
    }

    /// Wrap the retained chart for region operations without projecting its root.
    fn curve_parameter(&self) -> CurveParameter2 {
        match self {
            Self::Bezier(parameter) => parameter.clone().into(),
            Self::SelectedFiber(parameter) => {
                CurveParameter2::from_selected_fiber(parameter.clone())
            }
            Self::RecursiveProjective(parameter) => {
                CurveParameter2::from_recursive_projective(parameter.clone())
            }
        }
    }

    /// Test structural agreement in the same chart. A mismatch leaves scalar equality open.
    fn matches_region_parameter(&self, parameter: &CurveParameter2) -> bool {
        match self {
            Self::Bezier(retained) => parameter
                .as_bezier_parameter()
                .is_some_and(|parameter| parameter == retained),
            Self::SelectedFiber(retained) => parameter
                .as_selected_fiber()
                .is_some_and(|parameter| parameter == retained),
            Self::RecursiveProjective(retained) => parameter
                .as_recursive_projective()
                .is_some_and(|parameter| parameter == retained),
        }
    }
}

/// Immutable definition of a translated unit displacement. Both ends
/// use the same positive speed when a recursive field is needed.
#[derive(Debug)]
struct BezierAlgebraicChordParallelData2 {
    /// Nondegenerate directed support supplying the unit tangent.
    source: BezierAlgebraicChord2,
    /// Optional arbitrary origin for a displaced interior/contact point.
    /// Endpoint pairs leave this empty and share one allocation selected by
    /// `at_end`, preserving their compact two-word handles.
    source_point: Option<triomphe::Arc<CurvePoint2>>,
    /// Signed length along the chosen unit vector.
    distance: Real,
    /// Horizontal translation applied after the metric displacement.
    translation_x: Real,
    /// Vertical translation applied after the metric displacement.
    translation_y: Real,
    /// Reuses one lazy normalized-expression carrier for offset normals and
    /// corner-setback tangents.
    direction: BezierAlgebraicChordUnitDisplacement2,
    /// Construction policy to replay alongside the support's policy.
    policy: CurveContext,
    /// Displaced origins in a shared projective field, in traversal order.
    recursive_points: OnceLock<[BezierRecursiveQuadraticProjectivePoint2; 2]>,
    /// Cartesian pairs in the selected field, indexed by endpoint.
    /// Only successful strict imports populate this cache.
    selected_points: OnceLock<[[crate::selected_field::Value; 2]; 2]>,
    /// Retained conservative endpoint-box outcomes, keyed by endpoint,
    /// refinement, locality and policy.
    bounds: Mutex<Vec<((bool, usize, bool, CurveContext), Classification<Aabb2>)>>,
    /// Whether the origin or source chord retains a joint point field. The
    /// answer is structural, so nested displacements decide it once per layer.
    joint_field: OnceLock<bool>,
}

/// Joint projective coordinates for the images and their direction.
/// A collinear support can simplify the direction without moving a trim.
struct BezierAlgebraicChordParallelRecursiveFrame2 {
    /// Offset endpoints, or two copies of one displaced contact.
    displaced: [BezierRecursiveQuadraticProjectivePoint2; 2],
    /// Points whose difference supplies the direction before normalization.
    direction_endpoints: [BezierRecursiveQuadraticProjectivePoint2; 2],
}

/// Choose the unit vector multiplied by the signed length.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum BezierAlgebraicChordUnitDisplacement2 {
    /// Rotate the traversal tangent counterclockwise by a quarter turn.
    LeftNormal,
    /// Follow the chord traversal for a signed setback.
    Tangent,
}

/// Certified traversal direction of an axis-aligned retained algebraic chord.
///
/// Cardinal directions contain no normalized algebraic scalar, so an exact
/// signed parallel can translate each retained endpoint in its existing
/// selected field. Certified similarities may retain the corresponding exact
/// unit tangent for an oblique image; an uncertified general direction remains
/// on the algebraic parallel-carrier boundary.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum BezierAlgebraicChordAxisDirection2 {
    /// Increasing abscissa at fixed height.
    PositiveX,
    /// Decreasing abscissa at fixed height.
    NegativeX,
    /// Increasing ordinate at fixed abscissa.
    PositiveY,
    /// Decreasing ordinate at fixed abscissa.
    NegativeY,
}

impl BezierAlgebraicChordAxisDirection2 {
    /// Return the signed integer components of the exact unit tangent.
    const fn cardinal_components(self) -> (i8, i8) {
        match self {
            Self::PositiveX => (1, 0),
            Self::NegativeX => (-1, 0),
            Self::PositiveY => (0, 1),
            Self::NegativeY => (0, -1),
        }
    }

    /// Select the coordinate varying along the chord, ignoring traversal.
    pub(crate) const fn axis(self) -> Axis2 {
        match self {
            Self::PositiveX | Self::NegativeX => Axis2::X,
            Self::PositiveY | Self::NegativeY => Axis2::Y,
        }
    }

    /// Converts the coordinate order of a point against this oriented axis
    /// support into the corresponding exact line side.
    ///
    /// `order` compares the point coordinate with the support coordinate on
    /// the axis perpendicular to this direction.
    const fn line_side_from_perpendicular_order(
        self,
        order: std::cmp::Ordering,
    ) -> crate::classify::LineSide {
        use crate::classify::LineSide;
        use std::cmp::Ordering;

        match order {
            Ordering::Equal => LineSide::On,
            Ordering::Greater => match self {
                Self::PositiveX | Self::NegativeY => LineSide::Left,
                Self::NegativeX | Self::PositiveY => LineSide::Right,
            },
            Ordering::Less => match self {
                Self::PositiveX | Self::NegativeY => LineSide::Right,
                Self::NegativeX | Self::PositiveY => LineSide::Left,
            },
        }
    }

    /// Lift the cardinal tangent to exact scalars without taking a square root.
    pub(crate) fn unit_tangent(self) -> (Real, Real) {
        match self {
            Self::PositiveX => (Real::one(), Real::zero()),
            Self::NegativeX => (-Real::one(), Real::zero()),
            Self::PositiveY => (Real::zero(), Real::one()),
            Self::NegativeY => (Real::zero(), -Real::one()),
        }
    }

    /// Pair the varying coordinate with its order along the directed segment.
    const fn parameter_axis(self) -> BezierAlgebraicChordParameterAxis2 {
        BezierAlgebraicChordParameterAxis2 {
            axis: self.axis(),
            coordinate_increases: matches!(self, Self::PositiveX | Self::PositiveY),
        }
    }
}

/// Compact exact local parameter on one retained algebraic chord.
///
/// The parameter retains the affine point itself and orders it on a certified
/// monotone coordinate of the chord.  This avoids constructing an unrelated
/// primitive element merely to materialize the normalized scalar in `[0, 1]`.
#[derive(Clone, Debug)]
pub(crate) struct BezierAlgebraicChordParameter2 {
    /// Inline traversal endpoint or shared point and order certificate.
    data: BezierAlgebraicChordParameterStorage2,
}

/// Distinguish a known endpoint from a position on the supporting
/// line. The latter may be outside the finite chord.
#[derive(Clone, Debug)]
enum BezierAlgebraicChordParameterStorage2 {
    /// Name a traversal endpoint without projecting its coordinates.
    Endpoint {
        /// Finite segment defining the local domain.
        chord: BezierAlgebraicChord2,
        /// Select the end when true and the start otherwise.
        at_end: bool,
    },
    /// Store an incident point with its monotone coordinate.
    Interior(
        /// Shared point, chart and any strict containment proof.
        triomphe::Arc<BezierAlgebraicChordParameterData2>,
    ),
}

/// An isolated meeting of a chord and a rational curve. The two
/// parameters keep their native representations for subsequent cuts.
#[derive(Clone, Debug)]
pub(crate) struct BezierAlgebraicChordRationalContact2 {
    /// Selected location in the finite chord traversal.
    chord_parameter: BezierAlgebraicChordParameter2,
    /// Exact source parameter, including local selected-fiber and recursive
    /// carriers that must not be materialized merely to publish the contact.
    other_parameter: CurveParameter2,
    /// Shared point retained for topology and subsequent restriction.
    point: CurvePoint2,
    /// Sign for chord tangent crossed with rational tangent, including zero at tangency.
    tangent_cross_sign: RealSign,
}

/// Exact positive-length overlap between one retained algebraic chord and one
/// monotone branch of a rational line image.
///
/// The chord range follows the chord's local parameter order.  The source
/// range is oriented to the same image traversal and can therefore be
/// descending when the source runs in the opposite direction.  Retaining the
/// source and chord once also supplies exact endpoint transport when a
/// CurveRegion carrier clips the overlap to an authored subrange.
#[derive(Clone, Debug)]
pub(crate) struct BezierAlgebraicChordRationalOverlap2 {
    /// Finite chord owning the injective coordinate.
    chord: BezierAlgebraicChord2,
    /// Rational map restricted to one monotone piece.
    source: RationalBezier2,
    /// Earlier and later overlap cuts in chord traversal.
    chord_range: [BezierAlgebraicChordParameter2; 2],
    /// Corresponding source parameters, possibly descending.
    source_range: CurveParameterRange2,
    /// Whether the increasing source direction agrees with the chord.
    orientation: CurveOverlapOrientation2,
}

/// Outcome of a rational intersection kernel. A degenerate projection
/// or failed source relation can require a different exact solver.
#[derive(Clone, Debug)]
pub(crate) enum BezierAlgebraicChordRationalIntersections2 {
    /// Isolated contacts, possibly empty.
    Contacts(
        /// One parameter pair per retained isolated visit.
        Vec<BezierAlgebraicChordRationalContact2>,
    ),
    /// Positive-length common intervals without separate isolated contacts.
    Overlaps(
        /// Exact correspondences on the retained monotone branches.
        Vec<BezierAlgebraicChordRationalOverlap2>,
    ),
    /// Disjoint types of contact on different parts of the parameter domain.
    ContactsAndOverlaps {
        /// Isolated visits outside the common intervals.
        contacts: Vec<BezierAlgebraicChordRationalContact2>,
        /// Paired monotone pieces of the common image.
        overlaps: Vec<BezierAlgebraicChordRationalOverlap2>,
    },
    /// The projection does not isolate a finite set of candidates.
    DegenerateProjection,
    /// The specialized solve could not use the assumed source incidence.
    NotSourceRelated,
}

/// An isolated chord intersection with the selected sheet of an
/// analytic parallel. Tangent signs refer to the offset traversal.
#[derive(Clone, Debug)]
pub(crate) struct BezierAlgebraicChordParallelContact2 {
    /// Retained position along the supporting chord.
    chord_parameter: BezierAlgebraicChordParameter2,
    /// Parameter on the parallel's source chart.
    parallel_parameter: CurveParameter2,
    /// Point shared by both constructions.
    point: CurvePoint2,
    /// Chord tangent crossed with the parallel tangent, by sign.
    tangent_cross_sign: RealSign,
    /// Sign of the tangent dot product, zero at orthogonality.
    tangent_dot_sign: RealSign,
}

/// A unique chord/parallel contact selected by a strict monotonicity
/// certificate without projecting its recursive coefficient tower.
#[derive(Clone, Debug)]
pub(crate) struct BezierAlgebraicChordRetainedParallelContact2 {
    /// Location of the unique crossing in chord traversal.
    chord_parameter: BezierAlgebraicChordParameter2,
    /// Selected source parameter in the monotonicity interval.
    parallel_parameter: CurveParameter2,
    /// Correlated image retained for downstream incidence.
    point: CurvePoint2,
    /// Oriented crossing sign with the chord tangent first.
    tangent_cross_sign: RealSign,
}

/// Separate isolated hits from a coincident sheet and an unresolved
/// projection. Only an empty contact list certifies no isolated hits
/// without requiring further treatment of a common component.
#[derive(Clone, Debug)]
pub(crate) enum BezierAlgebraicChordParallelIntersections2 {
    /// Isolated chord and parallel contacts, possibly empty.
    Contacts(
        /// Selected visits with chord and offset tangent signs.
        Vec<BezierAlgebraicChordParallelContact2>,
    ),
    /// The analytic carrier follows the chord's complete supporting line on
    /// the selected regular parameter cell. Retain the exact sheet-selection
    /// sample so consumers can recover its affine support without rebuilding
    /// the chord's independent endpoint fields.
    CoincidentSupportComponent {
        /// Parameter witnessing the chosen sheet on the regular cell.
        sample: Real,
    },
    /// The projection alone cannot decide contact ownership.
    DegenerateProjection,
}

/// An isolated common point of two finite chords and its traversal parameters.
#[derive(Clone, Debug)]
pub(crate) struct BezierAlgebraicChordPairContact2 {
    /// Parameter of the contact on the first finite chord.
    first_parameter: BezierAlgebraicChordParameter2,
    /// Parameter of the same point on the second finite chord.
    second_parameter: BezierAlgebraicChordParameter2,
    /// Either the retained endpoint or the correlated intersection of the supports.
    point: CurvePoint2,
    /// Sign of the first traversal tangent crossed with the second, zero for collinear contact.
    tangent_cross_sign: RealSign,
}

/// Exact affine point defined by the unique nonparallel intersection of two
/// retained algebraic chord supports.
///
/// The point retains all four endpoint definitions. Exact predicates reuse
/// certified sides, coordinate bounds and available joint selected fields.
/// No primitive-element projection or rounded coordinate is required.
#[derive(Clone, Debug)]
pub(crate) struct BezierAlgebraicChordPairPoint2 {
    /// Share the defining supports, location evidence and lazily populated coordinates.
    data: triomphe::Arc<BezierAlgebraicChordPairPointData2>,
}

/// Immutable construction evidence for one intersection of two nonparallel supports.
#[derive(Debug)]
struct BezierAlgebraicChordPairPointData2 {
    /// First chord defining the ordered tangent cross.
    first: BezierAlgebraicChord2,
    /// Second chord whose support contains the same intersection.
    second: BezierAlgebraicChord2,
    /// Incidence or traversal order supplied at construction.
    location: BezierAlgebraicChordPairPointLocation2,
    /// Retained predicate context checked when replaying the construction.
    policy: CurveContext,
    /// Lazily retained compact homogeneous lines for the two defining
    /// supports. The `Arc` keeps the always-present pair allocation to one
    /// additional word; the six recursive values are allocated only if a
    /// cold three-support predicate actually needs them.
    recursive_support_lines: OnceLock<triomphe::Arc<[BezierRecursiveQuadraticProjectivePoint2; 2]>>,
    /// Homogeneous coordinates retained after successful recursive-field construction.
    recursive_point: OnceLock<BezierRecursiveQuadraticProjectivePoint2>,
    /// Whether any defining endpoint already carries a joint selected field.
    selected_field_hint: OnceLock<bool>,
    /// Cartesian coordinates retained after successful strict selected-field construction.
    selected_point: OnceLock<Box<[crate::selected_field::Value; 2]>>,
}

/// Proven relations between the support intersection and the defining chords.
#[derive(Clone, Copy, Debug)]
enum BezierAlgebraicChordPairPointLocation2 {
    /// Retained oriented-area signs used to locate the support crossing.
    EndpointSides {
        /// Start and end of the first chord relative to the second support.
        first: [crate::classify::LineSide; 2],
        /// Start and end of the second chord relative to the first support.
        second: [crate::classify::LineSide; 2],
        /// Sign of the oriented cross product of the defining directions.
        tangent_cross_sign: RealSign,
    },
    /// Exact offset construction already knows the intersection order from
    /// each adjacent endpoint: for nonparallel unit directions `u,v`, equal
    /// signed left offsets meet at parameters whose signs are respectively
    /// `-sign(d * cross(u,v))` and `sign(d * cross(u,v))`.
    AnchorOrders {
        /// Whether the first anchor is its traversal end.
        first_at_end: bool,
        /// Order of the intersection relative to the first anchor along its chord.
        first: std::cmp::Ordering,
        /// Whether the second anchor is its traversal end.
        second_at_end: bool,
        /// Order of the intersection relative to the second anchor along its chord.
        second: std::cmp::Ordering,
        /// Sign of the oriented cross product of the defining directions.
        tangent_cross_sign: RealSign,
    },
}

impl PartialEq for BezierAlgebraicChordPairPoint2 {
    /// Match the two defining chords in either order under the same policy. Clones can
    /// bypass structural comparison. This does not compare independently derived
    /// Cartesian images.
    fn eq(&self, other: &Self) -> bool {
        triomphe::Arc::ptr_eq(&self.data, &other.data)
            || (self.data.policy == other.data.policy
                && ((self.data.first == other.data.first && self.data.second == other.data.second)
                    || (self.data.first == other.data.second
                        && self.data.second == other.data.first)))
    }
}

/// Paired overlap boundaries in the first chord's traversal order. The
/// second range descends when the chords have opposite orientations.
#[derive(Clone, Debug)]
pub(crate) struct BezierAlgebraicChordPairOverlap2 {
    /// The earlier and later overlap boundaries along the first chord.
    first_range: [BezierAlgebraicChordParameter2; 2],
    /// The same two geometric boundaries in the second chord's parameter domain.
    second_range: [BezierAlgebraicChordParameter2; 2],
    /// Whether both traversals run through the interval in the same direction.
    orientation: CurveOverlapOrientation2,
}

/// Intersection of two nondegenerate finite straight chords. Distinct
/// supports meet at most once. On a shared support each chord is a closed
/// interval, so their intersection is empty, a point or one interval.
/// Keep that distinction directly, including for algebraic endpoints.
/// An undecided predicate or resource refusal travels separately.
#[derive(Clone, Debug)]
pub(crate) enum BezierAlgebraicChordPairIntersection2 {
    /// The two finite segments have no point in common.
    Disjoint,
    /// One common point, including a collinear endpoint touch.
    Contact(
        /// Point, both local parameters and the oriented tangent cross sign.
        BezierAlgebraicChordPairContact2,
    ),
    /// A collinear intersection of positive length.
    Overlap(
        /// Both finite charts in the first chord's traversal order.
        BezierAlgebraicChordPairOverlap2,
    ),
}

/// Endpoint relations produced in one pass. The active predicate policy owns
/// the certainty of the result, including any observed on-support terminal.
enum BezierAlgebraicChordPairSides2 {
    /// Strict side separation or disjoint enclosing boxes exclude finite contact.
    Disjoint,
    /// Sides of both endpoints in start-to-end order on each chord.
    Complete(
        /// Endpoints of the first chord relative to the oriented second support.
        [crate::classify::LineSide; 2],
        /// Endpoints of the second chord relative to the oriented first support.
        [crate::classify::LineSide; 2],
    ),
}

/// One boundary of a collinear image, located in both charts.
#[derive(Debug)]
struct BezierAlgebraicChordRationalBoundary2 {
    /// Position in the chord's injective coordinate.
    chord_parameter: BezierAlgebraicChordParameter2,
    /// Corresponding input to the rational map.
    source_parameter: CurveParameter2,
    /// Common point retained for comparisons and restriction.
    point: CurvePoint2,
}

/// One source-domain boundary in a collinear noninjective partition.
///
/// A source parameter projected from a selected chord endpoint retains which
/// endpoint supplied it.  Reusing that selected-root evidence avoids asking a
/// later independent point comparison to rediscover an equality that the
/// fiber projection has already proved.
#[derive(Debug)]
struct BezierAlgebraicChordRationalPartitionBoundary2 {
    /// A source cut where monotonicity or finite membership may change.
    source_parameter: CurveParameter2,
    /// Known chord endpoint, with true for the end, or no endpoint proof.
    chord_endpoint_at_end: Option<bool>,
}

/// A coordinate proved strictly monotone along a finite chord.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
struct BezierAlgebraicChordParameterAxis2 {
    /// Cartesian component used to compare positions.
    axis: Axis2,
    /// Whether greater coordinate values occur later in traversal.
    coordinate_increases: bool,
}

/// Shared evidence for a point on the affine support, including
/// positions not yet clipped to the finite traversal.
#[derive(Debug)]
struct BezierAlgebraicChordParameterData2 {
    /// Chord whose chart owns the parameter.
    chord: BezierAlgebraicChord2,
    /// Incident image, which can retain several algebraic dependencies.
    point: CurvePoint2,
    /// Injective coordinate and traversal sense copied from the chord.
    axis: BezierAlgebraicChordParameterAxis2,
    /// The constructing kernel proved both strict finite-domain inequalities.
    /// Support-only parameters deliberately leave this false: the represented
    /// point can then lie on either exterior ray even though it uses the same
    /// monotone affine coordinate. This bit occupies existing alignment
    /// padding and lets topology consumers retain a proof without rebuilding
    /// an unrelated Cartesian comparison.
    certified_strict_interior: bool,
}

/// Equation for intersecting a chord with the rational source that
/// supplied a selected endpoint. Both ends share the first parameter.
/// The second parameter ranges over the source before diagonal deflation.
#[derive(Debug)]
struct BezierAlgebraicChordSourceIncidence2 {
    /// Cleared cross product of the chord direction and source minus start.
    incidence: BivariatePolynomial,
    /// Horizontal displacement numerator in the shared endpoint field.
    line_x: Vec<Real>,
    /// Vertical displacement numerator in that same field.
    line_y: Vec<Real>,
    /// Sign of the product of the two endpoint weights for oriented tests.
    chord_denominator_sign: RealSign,
}

/// Target-independent two-field tangent support for one retained chord.
///
/// The first and second tensor axes retain the independently selected chord
/// endpoints. Consumers add only the vector or analytic-parameter axis needed
/// to sign an oriented tangent relation.
#[derive(Debug)]
struct BezierAlgebraicChordIndependentSupport2 {
    /// Horizontal displacement numerator with independent endpoint axes.
    line_x: BivariatePolynomial,
    /// Vertical displacement numerator with the same two weights.
    line_y: BivariatePolynomial,
    /// Selected start parameter on the first tensor axis.
    first_parameter: BezierParameter2,
    /// Selected end parameter on the second tensor axis.
    second_parameter: BezierParameter2,
    /// Product of the nonzero endpoint weight signs restoring orientation.
    chord_denominator_sign: RealSign,
}

/// Endpoint images for one directed chord, possibly over different roots.
/// A prepared evaluator can outlive the observation that constructed it.
/// Every geometric query therefore replays the chord's retained policy.
#[derive(Debug)]
pub(crate) struct BezierAlgebraicChordAlgebraicRay2 {
    /// Certainty required to use these endpoint images as a finite traversal.
    policy: CurveContext,
    /// Selected image at the start of the supporting chord.
    start: RationalBezierAlgebraicPointImage2,
    /// Selected image at the end, possibly over a different root.
    end: RationalBezierAlgebraicPointImage2,
}

/// Exact algebraic-query ray evaluator for one retained analytic parallel.
///
/// The source parameter range remains in its native selected/Bezier domain.
/// Line incidence uses a squared projection only to enumerate candidates; all
/// topology decisions replay the authored `A*sqrt(S)+B` normal branch.
#[derive(Debug)]
pub(crate) struct BezierParallelAlgebraicRay2 {
    /// Signed left offset evaluated on its original source.
    parallel: BezierParallel2,
    /// Finite source domain in increasing parameter order.
    range: CurveParameterRange2,
    /// Negate crossings when traversal runs against increasing parameters.
    reversed: bool,
    /// Caller-supplied images in traversal order for rejecting vertex rays.
    endpoints: [CurvePoint2; 2],
}

/// A projected parallel equation paired with the branch test needed
/// to discard opposite-normal roots introduced by squaring.
struct BezierParallelAlgebraicIncidenceSystem2 {
    /// Candidate polynomial on the query and source axes, possibly squared.
    incidence: BivariatePolynomial,
    /// Unsquared numerator selecting the intended side of the source.
    expression: BezierAlgebraicCuspTwoTermExpression2,
    /// Squared tangent norm, or one for an undisplaced source.
    speed_squared: BivariatePolynomial,
}

/// Prepared supporting-line predicate for one retained chord.
///
/// Native endpoints stay on the two-coordinate `LineSeg2` path. Mixed and
/// algebraic pairs normalize only the queried point into the selected field
/// already retained by the algebraic support, avoiding an artificial field
/// (and an unsupported exact/exact normalization) for represented chords.
#[derive(Debug)]
enum BezierAlgebraicChordSupportPredicate2 {
    /// Use the represented endpoints of the original supporting segment.
    Exact {
        /// Finite chord whose orientation and inherited policy govern the query.
        chord: BezierAlgebraicChord2,
        /// Represented line in the retained support direction.
        line: LineSeg2,
    },
    /// Compare selected point images using the endpoint evaluators.
    Algebraic {
        /// Finite chord whose orientation and inherited policy govern the query.
        chord: BezierAlgebraicChord2,
        /// Original support endpoints in their selected algebraic fields.
        ray: BezierAlgebraicChordAlgebraicRay2,
    },
    /// A construction-certified direction determines the supporting line.
    CertifiedTangent {
        /// Finite chord whose orientation and inherited policy govern the query.
        chord: BezierAlgebraicChord2,
    },
    /// General exact fallback for endpoint carriers that deliberately do not
    /// flatten into one algebraic field. Refinement can separate a nonzero
    /// determinant within the active limit. Equality needs a separate proof or
    /// a permitted policy terminal.
    RefinedEndpoint {
        /// Finite chord whose orientation and inherited policy govern the query.
        chord: BezierAlgebraicChord2,
    },
}

impl PartialEq for BezierAlgebraicChord2 {
    /// Compare the stored endpoint pair and reversal flag. Require policy equality
    /// unless both endpoints already have exact Cartesian coordinates. Ignore derived
    /// line and tangent caches.
    fn eq(&self, other: &Self) -> bool {
        triomphe::Arc::ptr_eq(&self.data, &other.data)
            || (self.data.start == other.data.start
                && self.data.end == other.data.end
                && self.data.reversed == other.data.reversed
                && (self.data.policy == other.data.policy
                    || matches!(
                        (&self.data.start, &self.data.end),
                        (
                            CurvePoint2(CurvePointData2::Exact(_)),
                            CurvePoint2(CurvePointData2::Exact(_))
                        )
                    )))
    }
}

impl PartialEq for BezierAlgebraicChordParallelPoint2 {
    /// Match the endpoint selector and displacement construction, including the source,
    /// optional point, distance, translation, direction and predicate policy.
    fn eq(&self, other: &Self) -> bool {
        self.at_end == other.at_end
            && (triomphe::Arc::ptr_eq(&self.data, &other.data)
                || (self.data.source == other.data.source
                    && self.data.source_point == other.data.source_point
                    && self.data.distance == other.data.distance
                    && self.data.translation_x == other.data.translation_x
                    && self.data.translation_y == other.data.translation_y
                    && self.data.direction == other.data.direction
                    && self.data.policy == other.data.policy))
    }
}

impl PartialEq for BezierAnalyticParallelPoint2 {
    /// Match shared storage or identical source, frame, shifts and construction
    /// policy. Cache contents and geometric coincidences do not enter this test.
    fn eq(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.data, &other.data)
            || (self.data.parallel == other.data.parallel
                && self.data.parameter == other.data.parameter
                && self.data.frame_tangent == other.data.frame_tangent
                && self.data.tangent_distance == other.data.tangent_distance
                && self.data.translation_x == other.data.translation_x
                && self.data.translation_y == other.data.translation_y
                && self.data.policy == other.data.policy)
    }
}

/// Find proportional STRICT line certificates on independently
/// selected endpoints. Either endpoint can lack the required chart.
/// Stop at a failed coefficient proof before trying another field.
fn strict_common_retained_line_coefficients(
    start: &CurvePoint2,
    end: &CurvePoint2,
) -> CurveResult<Option<[Real; 3]>> {
    let Some(first) = start.as_algebraic() else {
        return Ok(None);
    };
    let Some(first) = first.strict_retained_affine_line_coefficients()? else {
        return Ok(None);
    };
    let Some(second) = end.as_algebraic() else {
        return Ok(None);
    };
    let Some(second) = second.strict_retained_affine_line_coefficients()? else {
        return Ok(None);
    };
    let strict = &CurveContext::STRICT;
    for residual in [
        Real::diff_of_products(&first[0], &second[1], &first[1], &second[0]),
        Real::diff_of_products(&first[0], &second[2], &first[2], &second[0]),
        Real::diff_of_products(&first[1], &second[2], &first[2], &second[1]),
    ] {
        if real_sign(&residual, strict) != Some(RealSign::Zero) {
            return Ok(None);
        }
    }
    Ok(Some(first))
}

/// Exact traversal evidence. Only metric consumers require unit length.
/// A trim or translation preserves direction even if both endpoints change.
#[derive(Debug)]
enum ChordTangent2 {
    /// The construction or replay already established length one.
    Unit(
        /// Horizontal and vertical components in traversal order.
        [Real; 2],
    ),
    /// An oblique rational direction. Both coordinates differ strictly.
    Rational {
        /// Original points in traversal order. They need not be on the
        /// translated support, so only their difference is authoritative.
        points: [Point2; 2],
        /// Optional successful metric evaluation. A failed evaluation or
        /// refused cache allocation leaves the direction available for retry.
        unit: std::sync::OnceLock<triomphe::Arc<[Real; 2]>>,
    },
}

impl ChordTangent2 {
    /// Retain a pair with two proved nonzero rational differences.
    fn rational(start: &Point2, end: &Point2) -> Self {
        Self::Rational {
            points: [start.clone(), end.clone()],
            unit: std::sync::OnceLock::new(),
        }
    }

    /// Recover the unit vector for metric operations or replay. Exact
    /// normalization can allocate private scalar owners. Cache only success
    /// and keep the computed answer even if its optional owner is refused.
    fn unit(&self) -> Option<(Real, Real)> {
        match self {
            Self::Unit([x, y]) => Some((x.clone(), y.clone())),
            Self::Rational {
                points: [start, end],
                unit,
            } => {
                if let Some(value) = unit.get() {
                    return Some((value[0].clone(), value[1].clone()));
                }
                let (x, y) = end.delta_from(start);
                let (x, y) = Real::normalize2(&x, &y).ok()?;
                if let Ok(value) = crate::storage::share([x.clone(), y.clone()]) {
                    let _ = unit.set(value);
                }
                Some((x, y))
            }
        }
    }

    /// Reverse the defining points or the transported unit components.
    /// A unit cached for the previous traversal has the wrong sign.
    fn reversed(&self) -> Self {
        match self {
            Self::Unit([x, y]) => Self::Unit([-x.clone(), -y.clone()]),
            Self::Rational {
                points: [start, end],
                ..
            } => Self::rational(end, start),
        }
    }

    /// Prepare a direction for checked sign predicates. An unrelated
    /// translation changes only the unused line constant. Ineligible
    /// coordinates or overflow leave the metric predicate available.
    fn direction_filter(&self) -> Option<hyperreal::AffineDet2ExactWordFilter> {
        let zero = Real::zero();
        let (a, b) = match self {
            Self::Rational { points: [a, b], .. } => ([a.x(), a.y()], [b.x(), b.y()]),
            Self::Unit([x, y]) => ([&zero, &zero], [x, y]),
        };
        hyperreal::AffineDet2ExactWordFilter::from_reals(a, b)
    }
}

/// Recover an oriented tangent from shared displacements, an axis certificate,
/// exact endpoints or proportional retained line coefficients. Use the selected
/// parameter axis to orient support evidence. Keep rational displacements
/// unscaled until a metric query. A failed symbolic normalization declines
/// the certificate. Denied work or coordinate storage stops construction. Scalar operations have no aggregate storage bound.
fn strict_common_retained_line_tangent(
    start: &CurvePoint2,
    end: &CurvePoint2,
    parameter_axis: BezierAlgebraicChordParameterAxis2,
    policy: &CurveContext,
) -> CurveResult<Option<ChordTangent2>> {
    crate::policy::curve_result_with_work(|| {
        if let (
            CurvePoint2(CurvePointData2::AlgebraicChordParallel(start)),
            CurvePoint2(CurvePointData2::AlgebraicChordParallel(end)),
        ) = (start, end)
            && start.data.source_point.is_none()
            && end.data.source_point.is_none()
            && start.at_end == end.at_end
            && start.data.direction == end.data.direction
            && start.data.source == end.data.source
            && compare_reals(
                &start.data.translation_x,
                &end.data.translation_x,
                &CurveContext::STRICT,
            ) == Some(std::cmp::Ordering::Equal)
            && compare_reals(
                &start.data.translation_y,
                &end.data.translation_y,
                &CurveContext::STRICT,
            ) == Some(std::cmp::Ordering::Equal)
        {
            let Some(distance_order) = compare_reals(
                &start.data.distance,
                &end.data.distance,
                &CurveContext::STRICT,
            ) else {
                return Ok(None);
            };
            if distance_order != std::cmp::Ordering::Equal {
                let Some((tangent_x, tangent_y)) = start.data.source.certified_unit_tangent()
                else {
                    return Ok(None);
                };
                let (mut direction_x, mut direction_y) = match start.data.direction {
                    BezierAlgebraicChordUnitDisplacement2::LeftNormal => (-tangent_y, tangent_x),
                    BezierAlgebraicChordUnitDisplacement2::Tangent => (tangent_x, tangent_y),
                };
                if distance_order == std::cmp::Ordering::Greater {
                    direction_x = -direction_x;
                    direction_y = -direction_y;
                }
                let selected = match parameter_axis.axis {
                    Axis2::X => &direction_x,
                    Axis2::Y => &direction_y,
                };
                let selected_increases = match real_sign(selected, &CurveContext::STRICT) {
                    Some(RealSign::Positive) => true,
                    Some(RealSign::Negative) => false,
                    Some(RealSign::Zero) | None => return Ok(None),
                };
                if selected_increases == parameter_axis.coordinate_increases {
                    return Ok(Some(ChordTangent2::Unit([direction_x, direction_y])));
                }
            }
        }
        let exact_coordinate = |point: &CurvePoint2, axis: Axis2| -> CurveResult<_> {
            Ok(match point {
                CurvePoint2(CurvePointData2::Exact(point)) => Some(match axis {
                    Axis2::X => point.x().clone(),
                    Axis2::Y => point.y().clone(),
                }),
                CurvePoint2(CurvePointData2::Algebraic(point)) => {
                    point.exact_coordinate(axis == Axis2::X, policy)?
                }
                CurvePoint2(CurvePointData2::AlgebraicChordPair(_))
                | CurvePoint2(CurvePointData2::AlgebraicCuspChord(_))
                | CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(_))
                | CurvePoint2(CurvePointData2::AlgebraicChordParallel(_))
                | CurvePoint2(CurvePointData2::AnalyticParallel(_))
                | CurvePoint2(
                    CurvePointData2::Similarity(_)
                    | CurvePointData2::Endpoint(_)
                    | CurvePointData2::Polynomial(_)
                    | CurvePointData2::RationalImage(_),
                ) => None,
            })
        };
        let constant_axis = match parameter_axis.axis {
            Axis2::X => Axis2::Y,
            Axis2::Y => Axis2::X,
        };
        if let (Some(first), Some(second)) = (
            exact_coordinate(start, constant_axis)?,
            exact_coordinate(end, constant_axis)?,
        ) && compare_reals(&first, &second, &CurveContext::STRICT)
            == Some(std::cmp::Ordering::Equal)
        {
            let direction = Real::from(if parameter_axis.coordinate_increases {
                1_i8
            } else {
                -1_i8
            });
            return Ok(Some(ChordTangent2::Unit(match parameter_axis.axis {
                Axis2::X => [direction, Real::zero()],
                Axis2::Y => [Real::zero(), direction],
            })));
        }

        if let (
            CurvePoint2(CurvePointData2::Exact(start)),
            CurvePoint2(CurvePointData2::Exact(end)),
        ) = (start, end)
        {
            // Keep active cancellation signals on the original evaluation path.
            if [start.x(), start.y(), end.x(), end.y()]
                .iter()
                .all(|x| x.abort_signal().is_none())
                && start.x().immediate_equality(end.x()) == Some(false)
                && start.y().immediate_equality(end.y()) == Some(false)
            {
                return Ok(Some(ChordTangent2::rational(start, end)));
            }
            let (direction_x, direction_y) = end.delta_from(start);
            return Ok(Real::normalize2(&direction_x, &direction_y)
                .ok()
                .map(|(x, y)| ChordTangent2::Unit([x, y])));
        }

        let Some(first) = strict_common_retained_line_coefficients(start, end)? else {
            return Ok(None);
        };
        let strict = &CurveContext::STRICT;

        // `(b, -a)` is tangent to `a*x + b*y + c = 0`.
        let mut direction_x = first[1].clone();
        let mut direction_y = -first[0].clone();
        let selected_component = match parameter_axis.axis {
            Axis2::X => &direction_x,
            Axis2::Y => &direction_y,
        };
        let selected_increases = match real_sign(selected_component, strict) {
            Some(RealSign::Positive) => true,
            Some(RealSign::Negative) => false,
            Some(RealSign::Zero) | None => return Ok(None),
        };
        if selected_increases != parameter_axis.coordinate_increases {
            direction_x = -direction_x;
            direction_y = -direction_y;
        }
        Ok(Real::normalize2(&direction_x, &direction_y)
            .ok()
            .map(|(x, y)| ChordTangent2::Unit([x, y])))
    })
}

/// Shared endpoints, traversal chart and construction evidence of one
/// nondegenerate straight segment. Its support can extend past either end.
#[derive(Clone, Debug)]
struct BezierAlgebraicChordData2 {
    /// First stored endpoint, visited last when reversed.
    start: CurvePoint2,
    /// Second stored endpoint, visited first when reversed.
    end: CurvePoint2,
    /// Strictly monotone coordinate in traversal order. An attached
    /// segment uses the same component as its retained support.
    parameter_axis: BezierAlgebraicChordParameterAxis2,
    /// Proof that the other coordinate is constant, so `parameter_axis`
    /// determines the complete cardinal traversal direction.
    certified_axis_aligned: bool,
    /// Shared traversal direction. Cardinal chords can derive their unit
    /// components from the axis proof without this allocation.
    certified_tangent: Option<triomphe::Arc<ChordTangent2>>,
    /// Bit 0/1 proves that the traversal start/end direction is transverse to
    /// the retained circle tangent carried by that endpoint. The two bits fit
    /// existing alignment padding and avoid replaying a multi-field predicate
    /// when a later parallel uses the fact only to make Cauchy strict.
    certified_circle_transverse_endpoints: u8,
    /// Authored exact endpoint tangencies to analytic parallels. Straight
    /// offset joins use these to deflate known double roots while retaining
    /// the complete residual supporting-line solve.
    parallel_tangent_contacts:
        Option<triomphe::Arc<[crate::bezier::BezierParallelLineTangentContact2]>>,
    /// Immediate line witness for replaying incidence and direction.
    /// Its finite extent need not contain this segment.
    source: Option<BezierAlgebraicChord2>,
    /// Swap stored endpoints on access. The chart and tangent already
    /// describe the resulting traversal.
    reversed: bool,
    /// Predicate context retained at construction for subsequent replay.
    policy: CurveContext,
}

impl PartialEq for BezierAlgebraicChordParameter2 {
    /// Compare endpoint selectors on a shared chord or reuse identical interior
    /// evidence. Otherwise compare the parameter axis and the stored point
    /// representation.
    fn eq(&self, other: &Self) -> bool {
        match (&self.data, &other.data) {
            (
                BezierAlgebraicChordParameterStorage2::Endpoint {
                    chord: first,
                    at_end: first_at_end,
                },
                BezierAlgebraicChordParameterStorage2::Endpoint {
                    chord: second,
                    at_end: second_at_end,
                },
            ) if triomphe::Arc::ptr_eq(&first.data, &second.data) => first_at_end == second_at_end,
            (
                BezierAlgebraicChordParameterStorage2::Interior(first),
                BezierAlgebraicChordParameterStorage2::Interior(second),
            ) if triomphe::Arc::ptr_eq(first, second) => true,
            _ => self.axis() == other.axis() && self.point() == other.point(),
        }
    }
}

impl PartialEq for BezierAlgebraicCuspSemicircleFragment2 {
    /// Compare the supporting semicircle, endpoint evidence, reversal and policy. Lazy
    /// point images and tangent annotations do not participate in this structural
    /// comparison.
    fn eq(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.data, &other.data)
            || (self.data.semicircle == other.data.semicircle
                && self.data.start.shares_exact_evidence(&other.data.start)
                && self.data.end.shares_exact_evidence(&other.data.end)
                && self.data.reversed == other.data.reversed
                && self.data.policy == other.data.policy)
    }
}

/// Share the selected semicircle and its increasing cut interval across clones. Keep
/// traversal, tangent ownership and predicate policy alongside optional endpoint images.
#[derive(Clone, Debug)]
struct BezierAlgebraicCuspSemicircleFragmentData2 {
    /// Supporting selected semicircle before trimming.
    semicircle: BezierAlgebraicCuspSemicircle2,
    /// Lower cut in the source chart, including its native parameter evidence.
    start: BezierAlgebraicCuspSemicircleParameter2,
    /// Upper cut in the source chart.
    end: BezierAlgebraicCuspSemicircleParameter2,
    /// First compatible single-field image of the lower source cut. A failed or
    /// unavailable projection leaves the slot open for later evidence.
    start_point_image: OnceLock<RationalBezierAlgebraicPointImage2>,
    /// First compatible single-field image of the upper source cut.
    end_point_image: OnceLock<RationalBezierAlgebraicPointImage2>,
    /// Source-parameter endpoint bits whose authored boundary neighbor is
    /// certified tangent. Bit zero names `start`; bit one names `end`.
    certified_tangent_endpoints: u8,
    /// Traverse the retained interval from end to start when set.
    reversed: bool,
    /// Policy retained for predicates on this fragment.
    policy: CurveContext,
}

/// One selected-circle endpoint tangent reduced to the pair branch and
/// participating support that authored its direction. `orientation` is the
/// fragment traversal tangent relative to that support's intrinsic tangent.
struct BezierRetainedPairTangentProvenance2<'a> {
    /// Circle pair whose contact supplies the tangent proof.
    map: &'a BezierAlgebraicCuspSemicirclePairParameterMap2,
    /// Selected tangent or transverse intersection branch on that pair.
    contact: &'a BezierAlgebraicCuspSemicirclePairContact2,
    /// Select the first support when true and the second otherwise.
    first: bool,
    /// Sign transporting the selected support tangent into fragment traversal.
    orientation: RealSign,
}

/// Copy an initialized cache value into a separate lock or leave the new lock empty.
fn cloned_once_lock<T: Clone>(source: &OnceLock<T>) -> OnceLock<T> {
    let cloned = OnceLock::new();
    if let Some(value) = source.get() {
        let _ = cloned.set(value.clone());
    }
    cloned
}

/// Retained geometry for containment and signed ray crossings of one directed minor arc.
/// Endpoints and center carry the point evidence needed by the native or common-field predicates.
#[derive(Debug)]
pub(crate) struct BezierAlgebraicCuspSemicircleAlgebraicRay2 {
    /// The selected range and its preparation can require approximate
    /// permission even when every stored coordinate is exact.
    policy: CurveContext,
    /// First endpoint in fragment traversal order.
    start: CurvePoint2,
    /// Last endpoint in fragment traversal order.
    end: CurvePoint2,
    /// Selected center used in the circle residual and radial-direction tests.
    center: CurvePoint2,
    /// Squared radius of the supporting circle, including any concentric offset.
    radius_squared: Real,
    /// Clockwise traversal selects the left side of the directed endpoint chord.
    clockwise: bool,
}

/// Positive-length common arc, with its cuts ordered separately in both charts.
#[derive(Debug)]
struct BezierAlgebraicCuspSemicirclePairOverlapData2 {
    /// Correspondence used to transport cuts from either operand.
    parameter_map: BezierAlgebraicCuspSemicirclePairOverlapParameterMapData2,
    /// Endpoint labels in increasing first-operand parameter order.
    first_boundaries: [BezierAlgebraicCuspSemicirclePairEndpoint2; 2],
    /// Endpoint labels in increasing second-operand parameter order.
    second_boundaries: [BezierAlgebraicCuspSemicirclePairEndpoint2; 2],
    /// Whether both semicircles traverse the common arc in the same direction.
    orientation: CurveOverlapOrientation2,
    /// Policy retained with the overlap and its source evidence.
    policy: CurveContext,
}

/// Evidence for transporting a boundary or interior cut between two coincident supports.
#[derive(Debug)]
enum BezierAlgebraicCuspSemicirclePairOverlapParameterMapData2 {
    /// Aligned diameter endpoints give an identity or unit-complement map.
    ExactEndpoints {
        /// Carrier whose parameter is first in the correspondence.
        first_semicircle: BezierAlgebraicCuspSemicircle2,
        /// Carrier whose parameter is second in the correspondence.
        second_semicircle: BezierAlgebraicCuspSemicircle2,
    },
    /// Rank-independent coincident support. Dot and cross are exact selected
    /// images of the two parameter-zero radials; the exact squared radii
    /// complete every angular correspondence predicate without coordinates.
    Represented {
        /// Carrier whose parameter is first in the correspondence.
        first_semicircle: BezierAlgebraicCuspSemicircle2,
        /// Carrier whose parameter is second in the correspondence.
        second_semicircle: BezierAlgebraicCuspSemicircle2,
        /// Dot product of the physical start radials, including the signed radii.
        radial_dot: AlgebraicRootRepresentation,
        /// Oriented cross product of the first and second physical start radials.
        radial_cross: AlgebraicRootRepresentation,
        /// Squared radius in the first chart.
        first_radius_squared: Real,
        /// Squared radius in the second chart.
        second_radius_squared: Real,
        /// Traversal sense used to orient the first radial chart.
        first_clockwise: bool,
    },
    /// Similarity-transformed carriers sharing the source overlap's invariant
    /// parameter correspondence. Uniform similarities leave both local
    /// parameters unchanged; retaining the source proof avoids cloning its
    /// correlated polynomial system for every transformed boundary cut.
    SimilarityTransport {
        /// Carrier whose parameter is first in the correspondence.
        first_semicircle: BezierAlgebraicCuspSemicircle2,
        /// Carrier whose parameter is second in the correspondence.
        second_semicircle: BezierAlgebraicCuspSemicircle2,
        /// Overlap whose parameter correspondence survives the shared similarity.
        source: BezierAlgebraicCuspSemicirclePairOverlap2,
    },
}

/// Operation-local sharing for similarity-transformed selected circles and
/// their mapped cuts. Arrangement partitions commonly clone one carrier and
/// one cut across adjacent fragments; retaining that identity avoids repeating
/// exact polynomial-frame transforms and proof-wrapper allocations.
/// Each entry is committed only after its image and list slot are available
/// and work is still permitted. A failed outer image may leave complete
/// dependencies available for retry with the same immutable map.
#[derive(Default)]
pub(crate) struct BezierAlgebraicCuspSemicircleSimilarityCache2<'a> {
    /// Borrow the current immutable map so an address cannot be reused
    /// for different coefficients while any of its images remain cached.
    transform: Option<&'a Similarity2>,
    /// Source frames and their images for the current similarity.
    frames: Vec<(BezierSelectedCircleFrame2, BezierSelectedCircleFrame2)>,
    /// Source carriers and transformed carriers shared across cuts.
    semicircles: Vec<(
        BezierAlgebraicCuspSemicircle2,
        BezierAlgebraicCuspSemicircle2,
    )>,
    /// Source and transported overlap records which reuse one parameter correspondence.
    overlaps: Vec<(
        BezierAlgebraicCuspSemicirclePairOverlap2,
        BezierAlgebraicCuspSemicirclePairOverlap2,
    )>,
    /// Mapped source cut, its carrier, and its transported parameter.
    parameters: Vec<(
        Arc<BezierAlgebraicCuspSemicircleMappedParameterData2>,
        BezierAlgebraicCuspSemicircle2,
        BezierAlgebraicCuspSemicircleParameter2,
    )>,
    /// Source chords and their transformed counterparts for this operation.
    chords: Vec<(BezierAlgebraicChord2, BezierAlgebraicChord2)>,
}

/// Intersection of the two selected halves after clipping the supporting-circle solutions.
#[derive(Clone, Debug)]
pub(crate) enum BezierAlgebraicCuspSemicirclePairIntersections2 {
    /// No point is shared by the two selected halves.
    NoContacts,
    /// Isolated circle intersections carrying a chart map for later restrictions.
    Contacts {
        /// Branches retained on both halves, including directed tangent signs.
        contacts: Vec<BezierAlgebraicCuspSemicirclePairContact2>,
        /// Shared evidence for evaluating each branch in either parameter chart.
        parameter_map: BezierAlgebraicCuspSemicirclePairParameterMap2,
    },
    /// Complementary halves meet at their common diameter endpoints.
    EndpointContacts(
        /// Endpoint labels and tangent signs on both operands.
        Vec<BezierAlgebraicCuspSemicirclePairContact2>,
    ),
    /// A common arc of positive length with exact parameter correspondence.
    Overlap(
        /// Oriented common arc and its two chart restrictions.
        BezierAlgebraicCuspSemicirclePairOverlap2,
    ),
}

/// Support-level result of comparing centers and radii in a recursive quadratic field.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum BezierRecursiveCirclePairSupportRelation2 {
    /// The center displacement vanishes. The radii still determine whether the supports coincide.
    Concentric,
    /// Sign of the circle-pair discriminant for distinct centers, before clipping to the halves.
    Discriminant(
        /// Negative excludes intersections, zero denotes tangency and positive admits two supporting intersections.
        RealSign,
    ),
}

impl BezierSelectedCircleFrame2 {
    /// Return the retained policy for a selected normal or radial. A rational frame has no frame-level policy receipt.
    fn evidence_policy(&self) -> Option<CurveContext> {
        match self {
            Self::Rational(_) => None,
            Self::ParallelNormal(frame) => Some(frame.policy),
            Self::ChordNormal(frame) => Some(frame.policy),
            Self::SelectedRadial(frame) => Some(frame.policy),
        }
    }

    /// Check allocation identity within the same frame representation as a fast path for shared constructions.
    fn shares_storage(&self, other: &Self) -> bool {
        match (self, other) {
            (Self::Rational(first), Self::Rational(second)) => {
                triomphe::Arc::ptr_eq(&first.data, &second.data)
            }
            (Self::ParallelNormal(first), Self::ParallelNormal(second)) => {
                triomphe::Arc::ptr_eq(first, second)
            }
            (Self::ChordNormal(first), Self::ChordNormal(second)) => {
                triomphe::Arc::ptr_eq(first, second)
            }
            (Self::SelectedRadial(first), Self::SelectedRadial(second)) => {
                triomphe::Arc::ptr_eq(first, second)
            }
            (
                Self::Rational(_),
                Self::ParallelNormal(_) | Self::ChordNormal(_) | Self::SelectedRadial(_),
            )
            | (
                Self::ParallelNormal(_),
                Self::Rational(_) | Self::ChordNormal(_) | Self::SelectedRadial(_),
            )
            | (
                Self::ChordNormal(_),
                Self::Rational(_) | Self::ParallelNormal(_) | Self::SelectedRadial(_),
            )
            | (
                Self::SelectedRadial(_),
                Self::Rational(_) | Self::ParallelNormal(_) | Self::ChordNormal(_),
            ) => false,
        }
    }

    /// Borrow the one-root rational frame when the center and normal have that representation.
    fn rational(&self) -> Option<&BezierParallelAlgebraicCuspFrame2> {
        match self {
            Self::Rational(frame) => Some(frame),
            Self::ParallelNormal(_) | Self::ChordNormal(_) | Self::SelectedRadial(_) => None,
        }
    }

    /// Borrow the retained parallel and center parameter when they determine the unit normal.
    fn parallel_normal(&self) -> Option<&BezierSelectedParallelNormalFrameData2> {
        match self {
            Self::Rational(_) | Self::ChordNormal(_) | Self::SelectedRadial(_) => None,
            Self::ParallelNormal(frame) => Some(frame),
        }
    }

    /// Borrow the selected center and chord whose left normal supplies the radial.
    fn chord_normal(&self) -> Option<&BezierSelectedChordNormalFrameData2> {
        match self {
            Self::ChordNormal(frame) => Some(frame),
            Self::Rational(_) | Self::ParallelNormal(_) | Self::SelectedRadial(_) => None,
        }
    }

    /// Borrow the contact parameter and normalization data for a frame authored on a circle pair.
    fn selected_radial(&self) -> Option<&BezierSelectedRadialFrameData2> {
        match self {
            Self::SelectedRadial(frame) => Some(frame),
            Self::Rational(_) | Self::ParallelNormal(_) | Self::ChordNormal(_) => None,
        }
    }

    /// Require the one-root representation for rational-image construction. Other frame families return a topology error.
    fn rational_required(&self) -> CurveResult<&BezierParallelAlgebraicCuspFrame2> {
        self.rational().ok_or_else(|| {
            CurveError::Topology(
                "a general selected-circle frame entered a rational-frame-only operation".into(),
            )
        })
    }

    /// Read the center support’s signed parallel distance. Chord-normal and selected-radial frames use zero in this convention.
    fn center_parallel_distance(&self) -> Real {
        match self {
            Self::Rational(frame) => frame.center_parallel_distance(),
            Self::ParallelNormal(frame) => frame.center_support.distance().clone(),
            Self::ChordNormal(_) | Self::SelectedRadial(_) => Real::zero(),
        }
    }

    /// Borrow the underlying parallel when the frame retained one, including an optional rational-frame source.
    fn source_parallel(&self) -> Option<&BezierParallel2> {
        match self {
            Self::Rational(frame) => frame.data.parallel.as_ref(),
            Self::ParallelNormal(frame) => Some(&frame.center_support),
            Self::ChordNormal(_) | Self::SelectedRadial(_) => None,
        }
    }

    /// Transport rational and parallel-normal frames and retain the center parameter. Chord and radial frames require correlated transport through the shared cache.
    fn transform_similarity(&self, transform: &Similarity2) -> CurveResult<Self> {
        match self {
            Self::Rational(frame) => Ok(Self::Rational(frame.transform_similarity(transform)?)),
            Self::ParallelNormal(frame) => Ok(Self::ParallelNormal(crate::storage::share(
                BezierSelectedParallelNormalFrameData2 {
                    center_support: frame.center_support.transform_similarity(transform)?,
                    center_parameter: frame.center_parameter.clone(),
                    policy: frame.policy,
                },
            )?)),
            Self::ChordNormal(_) | Self::SelectedRadial(_) => Err(CurveError::Topology(
                "a correlated selected circle requires cached similarity transport".into(),
            )),
        }
    }

    /// For a rational frame, add the signed distance times the normal numerators to the source numerators over the common denominator.
    fn point_numerators_at_parallel_distance(
        &self,
        distance: &Real,
    ) -> CurveResult<(Vec<Real>, Vec<Real>)> {
        self.rational_required()?
            .point_numerators_at_parallel_distance(distance)
    }

    /// Construct the one-root rational image at the given signed normal distance, propagating frame or image construction errors.
    fn point_image_at_parallel_distance(
        &self,
        distance: &Real,
        policy: &CurveContext,
    ) -> CurveResult<RationalBezierAlgebraicPointImage2> {
        self.rational_required()?
            .point_image_at_parallel_distance(distance, policy)
    }

    /// Attempt to certify one of the four axial unit normals on the rational frame. Other frame families decline this shortcut.
    fn certified_cardinal_normal(&self) -> CurveResult<Option<(i8, i8)>> {
        match self.rational() {
            Some(frame) => frame.certified_cardinal_normal(),
            None => Ok(None),
        }
    }

    /// Recognize a constant unit normal from rational-frame coefficient proportionality and its squared norm.
    fn represented_unit_normal(&self) -> CurveResult<Option<(Real, Real)>> {
        match self.rational() {
            Some(frame) => frame.represented_unit_normal(),
            None => Ok(None),
        }
    }
}

/// Endpoints map to zero and one. An interior contact needs its retained chart evidence.
fn algebraic_cusp_semicircle_endpoint_parameter(
    location: BezierAlgebraicCuspSemicircleContactLocation2,
) -> Option<BezierAlgebraicCuspSemicircleParameter2> {
    match location {
        BezierAlgebraicCuspSemicircleContactLocation2::Start => {
            Some(BezierAlgebraicCuspSemicircleParameter2::Exact(Real::zero()))
        }
        BezierAlgebraicCuspSemicircleContactLocation2::End => {
            Some(BezierAlgebraicCuspSemicircleParameter2::Exact(Real::one()))
        }
        BezierAlgebraicCuspSemicircleContactLocation2::Interior => None,
    }
}

/// Order a known diameter endpoint against a scalar or an interior
/// visit against either endpoint. Other interior comparisons need the
/// native map. A failed endpoint comparison remains uncertain.
fn algebraic_cusp_semicircle_endpoint_contact_order(
    location: BezierAlgebraicCuspSemicircleContactLocation2,
    parameter: &Real,
    policy: &CurveContext,
) -> Option<Classification<std::cmp::Ordering>> {
    let endpoint = match location {
        BezierAlgebraicCuspSemicircleContactLocation2::Start => Real::zero(),
        BezierAlgebraicCuspSemicircleContactLocation2::End => Real::one(),
        BezierAlgebraicCuspSemicircleContactLocation2::Interior => {
            if parameter == &Real::zero() {
                return Some(Classification::Decided(std::cmp::Ordering::Greater));
            }
            if parameter == &Real::one() {
                return Some(Classification::Decided(std::cmp::Ordering::Less));
            }
            return None;
        }
    };
    Some(
        compare_reals(&endpoint, parameter, policy)
            .map(Classification::Decided)
            .unwrap_or(Classification::Uncertain(UncertaintyReason::Ordering)),
    )
}

/// Bisect the previous bracket, initially `[0,1]`, at most the requested number of
/// additional times. Keep exact equality at the first matching midpoint and propagate
/// undecided comparisons.
fn refine_algebraic_cusp_semicircle_parameter_bracket(
    bracket: Option<&BezierAlgebraicCuspSemicircleParameterBracket2>,
    refinement_steps: usize,
    mut contact_order_to_real: impl FnMut(&Real) -> CurveResult<Classification<std::cmp::Ordering>>,
) -> CurveResult<Classification<BezierAlgebraicCuspSemicircleParameterBracket2>> {
    let (mut start, mut end) = match bracket {
        Some(exact @ BezierAlgebraicCuspSemicircleParameterBracket2::Exact(_)) => {
            return Ok(Classification::Decided(exact.clone()));
        }
        Some(BezierAlgebraicCuspSemicircleParameterBracket2::Interval(bounds)) => {
            (bounds.start().clone(), bounds.end().clone())
        }
        None => (Real::zero(), Real::one()),
    };
    for _ in 0..refinement_steps {
        let midpoint = ((&start + &end) / Real::from(2_i8))?;
        match contact_order_to_real(&midpoint)? {
            Classification::Decided(std::cmp::Ordering::Less) => end = midpoint,
            Classification::Decided(std::cmp::Ordering::Greater) => start = midpoint,
            Classification::Decided(std::cmp::Ordering::Equal) => {
                return Ok(Classification::Decided(
                    BezierAlgebraicCuspSemicircleParameterBracket2::Exact(midpoint),
                ));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
    Ok(
        match BezierParameterInterval::try_new_with_policy(start, end, &CurveContext::STRICT)? {
            Classification::Decided(interval) => Classification::Decided(
                BezierAlgebraicCuspSemicircleParameterBracket2::Interval(interval),
            ),
            Classification::Uncertain(reason) => Classification::Uncertain(reason),
        },
    )
}

impl PartialEq for BezierAlgebraicCuspChordPoint2 {
    /// Recognize shared records or the same contact on one map. Independent solves can coincide.
    fn eq(&self, other: &Self) -> bool {
        if self.shares_storage(other) {
            return true;
        }
        let (first_map, first_contact) = self.map_contact();
        let (second_map, second_contact) = other.map_contact();
        triomphe::Arc::ptr_eq(&first_map.data, &second_map.data) && first_contact == second_contact
    }
}

impl PartialEq for BezierAlgebraicCuspChordDerivedPoint2 {
    /// Compare source identity and coefficients. Different transforms can agree at the selected point.
    fn eq(&self, other: &Self) -> bool {
        self.shares_storage(other)
            || (self.data.source == other.data.source
                && self.data.radial_scale == other.data.radial_scale
                && self.data.perpendicular_scale == other.data.perpendicular_scale
                && self.data.translation_x == other.data.translation_x
                && self.data.translation_y == other.data.translation_y)
    }
}

/// Embed a Cartesian point as constant numerators over weight one in the selected cusp
/// parameter’s field, retaining the root authority for subsequent joint predicates.
/// A refused source equation stops embedding before constructing the numerators.
fn algebraic_constant_point_image(
    point: &Point2,
    parameter: &BezierAlgebraicParameter2,
    policy: &CurveContext,
) -> CurveResult<RationalBezierAlgebraicPointImage2> {
    RationalBezierAlgebraicPointImage2::from_retained_expression(
        parameter.clone(),
        parameter_representation(parameter, policy)?,
        vec![point.x().clone()],
        vec![point.y().clone()],
        vec![Real::one()],
        "embedded an exact cusp endpoint in a retained local field",
    )
}

/// Borrow ordered scalar bounds. An exact parameter supplies both ends of a singleton
/// bracket.
fn cusp_semicircle_parameter_bracket_bounds(
    bracket: &BezierAlgebraicCuspSemicircleParameterBracket2,
) -> (&Real, &Real) {
    match bracket {
        BezierAlgebraicCuspSemicircleParameterBracket2::Exact(parameter) => (parameter, parameter),
        BezierAlgebraicCuspSemicircleParameterBracket2::Interval(interval) => {
            (interval.start(), interval.end())
        }
    }
}

/// Compute the affine denominator `1 + q(1 − 2v)` of the chamfer transport from chart
/// coordinate `v` and signed half-angle tangent `q`.
fn cusp_chamfer_parameter_denominator(source: &Real, half_angle: &Real) -> Real {
    Real::one() + half_angle * (Real::one() - Real::from(2_i8) * source)
}

/// Evaluate `(v + q(1 − v))/(1 + q(1 − 2v))` on the chosen half-circle chart. A zero
/// denominator invalidates this chart. Propagate an undecided sign or denied work
/// separately.
fn cusp_chamfer_parameter_value(
    source: &Real,
    half_angle: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<Real>> {
    crate::policy::classify_result_with_work(|| {
        let denominator = cusp_chamfer_parameter_denominator(source, half_angle);
        match real_sign(&denominator, policy) {
            Some(RealSign::Positive | RealSign::Negative) => {}
            Some(RealSign::Zero) => return Err(CurveError::InvalidBezierRange),
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        }
        let numerator = source + half_angle * (Real::one() - source);
        Ok(Classification::Decided((numerator / denominator)?))
    })
}

/// Chooses the finite half-circle chart for one physical angular transport.
///
/// The source and target chart coordinates are related projectively. A pole
/// in the source-half affine coordinate is an ordinary finite point on the
/// complementary chart, so chart selection must sign the retained Mobius
/// denominator before asking the ordinary parameter-order predicate.
fn cusp_chamfer_parameter_uses_complement(
    source: &BezierAlgebraicCuspSemicircleParameter2,
    physical_half_angle: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<bool>> {
    let denominator_coefficient = Real::from(-2_i8) * physical_half_angle;
    let denominator_constant = Real::one() + physical_half_angle;
    let denominator = match cusp_parameter_affine_expression_sign(
        source,
        &denominator_coefficient,
        &denominator_constant,
        policy,
    )? {
        Classification::Decided(RealSign::Zero) => {
            return Ok(Classification::Decided(true));
        }
        Classification::Decided(sign @ (RealSign::Positive | RealSign::Negative)) => sign,
        Classification::Uncertain(reason) => {
            return Ok(Classification::Uncertain(reason));
        }
    };
    let numerator = decided!(
        cusp_parameter_affine_expression_sign(
            source,
            &(Real::one() - physical_half_angle),
            physical_half_angle,
            policy,
        )?,
        Ok
    );
    let denominator_minus_numerator = decided!(
        cusp_parameter_affine_expression_sign(
            source,
            &(-(Real::one() + physical_half_angle)),
            &Real::one(),
            policy,
        )?,
        Ok
    );
    let agrees_with_denominator = |sign| sign == RealSign::Zero || sign == denominator;
    Ok(Classification::Decided(
        !agrees_with_denominator(numerator)
            || !agrees_with_denominator(denominator_minus_numerator),
    ))
}

/// Map a refined source bracket only when its denominator keeps one strict sign.
/// Intersect the increasing image with the certified target chart and preserve exact
/// singletons. A possible pole leaves order undecided.
fn cusp_chamfer_parameter_bracket(
    source: &BezierAlgebraicCuspSemicircleParameter2,
    half_angle: &Real,
    refinement_steps: usize,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierAlgebraicCuspSemicircleParameterBracket2>> {
    crate::policy::classify_result_with_work(|| {
        let source = decided!(source.parameter_bracket(refinement_steps, policy)?, Ok);
        let (start, end) = cusp_semicircle_parameter_bracket_bounds(&source);
        let strict = &CurveContext::STRICT;
        let start_denominator = cusp_chamfer_parameter_denominator(start, half_angle);
        let end_denominator = cusp_chamfer_parameter_denominator(end, half_angle);
        let (Some(start_sign), Some(end_sign)) = (
            real_sign(&start_denominator, strict),
            real_sign(&end_denominator, strict),
        ) else {
            return Ok(Classification::Uncertain(UncertaintyReason::Ordering));
        };
        if start_sign == RealSign::Zero || start_sign != end_sign {
            return Ok(Classification::Uncertain(UncertaintyReason::Ordering));
        }
        let start = decided!(cusp_chamfer_parameter_value(start, half_angle, strict)?, Ok);
        let end = decided!(cusp_chamfer_parameter_value(end, half_angle, strict)?, Ok);
        // A coarse source bracket may extend past the subset on which this
        // authored angular transport remains in the half-circle chart.  The
        // retained target itself was certified strictly inside [0, 1] when the
        // cut was created, so intersecting its monotone image with that chart is
        // an exact enclosure operation.  This matters for nested chamfers: at
        // refinement zero the outer transport commonly maps source endpoint 1
        // past 1 even though the selected source root and its image are interior.
        let zero = Real::zero();
        let one = Real::one();
        let start = match compare_reals(&start, &zero, strict) {
            Some(std::cmp::Ordering::Less) => zero,
            Some(std::cmp::Ordering::Equal | std::cmp::Ordering::Greater) => start,
            None => return Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
        };
        let end = match compare_reals(&end, &one, strict) {
            Some(std::cmp::Ordering::Greater) => one,
            Some(std::cmp::Ordering::Equal | std::cmp::Ordering::Less) => end,
            None => return Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
        };
        if start == end {
            return Ok(Classification::Decided(
                BezierAlgebraicCuspSemicircleParameterBracket2::Exact(start),
            ));
        }
        Ok(
            match BezierParameterInterval::try_new_with_policy(start, end, policy)? {
                Classification::Decided(interval) => Classification::Decided(
                    BezierAlgebraicCuspSemicircleParameterBracket2::Interval(interval),
                ),
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            },
        )
    })
}

/// Sign `a v + b` on the unit semicircle chart. Handle constants directly and otherwise
/// compare the retained parameter with `−b/a`, reversing the sign for a negative
/// coefficient.
fn cusp_parameter_affine_expression_sign(
    parameter: &BezierAlgebraicCuspSemicircleParameter2,
    coefficient: &Real,
    constant: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    crate::policy::classify_result_with_work(|| {
        let coefficient_sign = match real_sign(coefficient, policy) {
            Some(sign) => sign,
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        };
        if coefficient_sign == RealSign::Zero {
            return Ok(real_sign(constant, policy).map_or(
                Classification::Uncertain(UncertaintyReason::RealSign),
                Classification::Decided,
            ));
        }
        let root = ((-constant.clone()) / coefficient.clone())?;
        let parameter_order = if compare_reals(&root, &Real::zero(), policy)
            == Some(std::cmp::Ordering::Less)
        {
            Classification::Decided(std::cmp::Ordering::Greater)
        } else if compare_reals(&root, &Real::one(), policy) == Some(std::cmp::Ordering::Greater) {
            Classification::Decided(std::cmp::Ordering::Less)
        } else {
            parameter.order_to_real(&root, policy)?
        };
        Ok(parameter_order.map(|order| {
            let sign = match order {
                std::cmp::Ordering::Less => RealSign::Negative,
                std::cmp::Ordering::Equal => RealSign::Zero,
                std::cmp::Ordering::Greater => RealSign::Positive,
            };
            if coefficient_sign == RealSign::Negative {
                match sign {
                    RealSign::Negative => RealSign::Positive,
                    RealSign::Zero => RealSign::Zero,
                    RealSign::Positive => RealSign::Negative,
                }
            } else {
                sign
            }
        }))
    })
}

/// Order a mapped cut against a scalar by signing the affine numerator of the difference
/// and the Möbius denominator separately. A pole invalidates this chosen chart.
fn cusp_chamfer_parameter_order_to_real(
    source: &BezierAlgebraicCuspSemicircleParameter2,
    half_angle: &Real,
    target: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<std::cmp::Ordering>> {
    // f(v)-t = (a v+b)/(1+q-2qv), where f is the exact
    // tan-half-angle Mobius transport.
    let numerator_coefficient =
        Real::one() + half_angle * (Real::from(2_i8) * target - Real::one());
    let numerator_constant = half_angle - target * (Real::one() + half_angle);
    let denominator_coefficient = Real::from(-2_i8) * half_angle;
    let denominator_constant = Real::one() + half_angle;
    let numerator = decided!(
        cusp_parameter_affine_expression_sign(
            source,
            &numerator_coefficient,
            &numerator_constant,
            policy,
        )?,
        Ok
    );
    let denominator = match cusp_parameter_affine_expression_sign(
        source,
        &denominator_coefficient,
        &denominator_constant,
        policy,
    )? {
        Classification::Decided(RealSign::Zero) => {
            return Err(CurveError::InvalidBezierRange);
        }
        Classification::Decided(sign) => sign,
        Classification::Uncertain(reason) => {
            return Ok(Classification::Uncertain(reason));
        }
    };
    let sign = if denominator == RealSign::Negative {
        match numerator {
            RealSign::Negative => RealSign::Positive,
            RealSign::Zero => RealSign::Zero,
            RealSign::Positive => RealSign::Negative,
        }
    } else {
        numerator
    };
    Ok(Classification::Decided(match sign {
        RealSign::Negative => std::cmp::Ordering::Less,
        RealSign::Zero => std::cmp::Ordering::Equal,
        RealSign::Positive => std::cmp::Ordering::Greater,
    }))
}

/// Reflect the bracket by `v ↦ 1 − v` and exchange interval ends. Preserve an exact
/// singleton and propagate interval validation failures or work refusal.
fn complement_cusp_parameter_bracket(
    bracket: BezierAlgebraicCuspSemicircleParameterBracket2,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierAlgebraicCuspSemicircleParameterBracket2>> {
    crate::policy::classify_result_with_work(|| match bracket {
        BezierAlgebraicCuspSemicircleParameterBracket2::Exact(parameter) => {
            Ok(Classification::Decided(
                BezierAlgebraicCuspSemicircleParameterBracket2::Exact(Real::one() - parameter),
            ))
        }
        BezierAlgebraicCuspSemicircleParameterBracket2::Interval(interval) => {
            let start = Real::one() - interval.end();
            let end = Real::one() - interval.start();
            Ok(
                match BezierParameterInterval::try_new_with_policy(start, end, policy)? {
                    Classification::Decided(interval) => Classification::Decided(
                        BezierAlgebraicCuspSemicircleParameterBracket2::Interval(interval),
                    ),
                    Classification::Uncertain(reason) => Classification::Uncertain(reason),
                },
            )
        }
    })
}

/// Normalize both coordinate numerators and the weight by the same sign at the selected point.
/// Propagates evaluator uncertainty and rejects a zero weight as invalid topology.
fn positive_algebraic_point_field(
    point: &RationalBezierAlgebraicPointImage2,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierAlgebraicCuspPositivePointField2>> {
    let point = decided!(point.predicate_evaluator(policy)?, Ok);
    let (x, y, denominator) = point.coordinate_polynomials();
    let scale = match point.denominator_sign() {
        RealSign::Positive => Real::one(),
        RealSign::Negative => Real::from(-1_i8),
        RealSign::Zero => {
            return Err(CurveError::Topology(
                "retained algebraic point had a zero affine denominator".into(),
            ));
        }
    };
    Ok(Classification::Decided(
        BezierAlgebraicCuspPositivePointField2 {
            x: polynomial_scale(x, &scale),
            y: polynomial_scale(y, &scale),
            denominator: polynomial_scale(denominator, &scale),
            parameter: point.retained_parameter().clone(),
        },
    ))
}

/// Form the numerator of a linear functional on the point without dividing by its weight.
fn algebraic_point_linear_numerator(
    point: &RationalBezierAlgebraicPointPredicate2<'_>,
    x_factor: &Real,
    y_factor: &Real,
) -> Vec<Real> {
    let (x, y, _) = point.coordinate_polynomials();
    polynomial_add(
        &polynomial_scale(x, x_factor),
        &polynomial_scale(y, y_factor),
    )
}

/// Sign a query on two retained cusp-point selectors. Shared selectors permit diagonal
/// substitution. Independent selectors try strict box separation before algebraic replay.
fn selected_bivariate_parameter_pair_sign(
    polynomial: &BivariatePolynomial,
    first: &RationalBezierAlgebraicPointPredicate2<'_>,
    second: &RationalBezierAlgebraicPointPredicate2<'_>,
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    // Retained cusp points frequently share the identical selected local
    // field. Collapse that certified diagonal before interval boxes, rank-one
    // detection, or multi-field reduction; this is both exact and avoids a
    // zero-resultant proof for supporting-circle incidence.
    if first.retained_parameter() == second.retained_parameter() {
        return signed_coefficients_at_parameter(
            &decided!(
                coefficient_storage(bivariate_substitute_second_equal_first(polynomial)),
                Ok
            ),
            first.retained_parameter(),
            policy,
        );
    }
    if let Some(sign) = decided!(
        bivariate_parameter_pair_strict_sign_by_refinement(
            polynomial,
            first.retained_parameter(),
            second.retained_parameter(),
            policy,
        )?,
        Ok
    ) {
        return Ok(Classification::Decided(sign));
    }
    signed_bivariate_at_parameter_pair(
        polynomial,
        first.retained_parameter(),
        second.retained_parameter(),
        policy,
    )
}

/// Sign the linear functional on first minus second. Cross multiply the
/// two homogeneous images, then restore both denominator signs. Shared
/// parameters use diagonal substitution before independent field replay.
fn signed_algebraic_point_linear_difference(
    first: &RationalBezierAlgebraicPointPredicate2<'_>,
    second: &RationalBezierAlgebraicPointPredicate2<'_>,
    x_factor: &Real,
    y_factor: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    let (_, _, first_denominator) = first.coordinate_polynomials();
    let (_, _, second_denominator) = second.coordinate_polynomials();
    let first_numerator = algebraic_point_linear_numerator(first, x_factor, y_factor);
    let second_numerator = algebraic_point_linear_numerator(second, x_factor, y_factor);
    let difference = bivariate_subtract(
        &bivariate_outer_product(&first_numerator, second_denominator)?,
        &bivariate_outer_product(first_denominator, &second_numerator)?,
    );
    Ok(crate::policy::classification_after_work(
        selected_bivariate_parameter_pair_sign(&difference, first, second, policy)?.map(|sign| {
            product_sign(
                sign,
                product_sign(first.denominator_sign(), second.denominator_sign()),
            )
        }),
    ))
}

/// Order the two points by their projections onto the same vector.
/// A zero difference includes points separated perpendicular to that vector.
fn algebraic_point_linear_order(
    first: &RationalBezierAlgebraicPointPredicate2<'_>,
    second: &RationalBezierAlgebraicPointPredicate2<'_>,
    x_factor: &Real,
    y_factor: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<std::cmp::Ordering>> {
    Ok(
        signed_algebraic_point_linear_difference(first, second, x_factor, y_factor, policy)?
            .map(crate::classify::sign_order),
    )
}

/// The specialized symbolic factor replay remains a bounded fast path. Larger
/// tensors continue through the rank-independent Hypersolve image authority;
/// this threshold is never a construction or correctness limit.
const MAX_TRIVARIATE_BOUNDED_FAST_PATH_CONTROLS: usize = 16_384;

/// Projects the third-axis zeros of one exact `A + branch*B*sqrt(K)`
/// expression at a retained pair of selected source roots, then rejects every
/// conjugate or opposite-branch norm root by exact unsquared replay.
fn selected_pair_square_root_expression_third_axis_parameters(
    expression: &SquareRootExpression<TrivariatePolynomial>,
    radicand: &TrivariatePolynomial,
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
    branch: i8,
    domain: SelectedThirdAxisDomain2<'_>,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierAlgebraicFiberProjection2>> {
    let projection = decided!(Classification::from(expression.projection(radicand)), Ok);
    let projection = decided!(
        trivariate_reduce_parameter_pair_relations(projection, first_parameter, second_parameter),
        Ok
    );
    selected_pair_square_root_expression_third_axis_parameters_from_projection(
        expression,
        radicand,
        &projection,
        first_parameter,
        second_parameter,
        branch,
        domain,
        policy,
    )
}

/// Isolate third-axis candidates from the projection and test the original radical
/// expression at the selected pair and branch. Projection membership alone also admits
/// conjugate roots.
#[allow(clippy::too_many_arguments)]
fn selected_pair_square_root_expression_third_axis_parameters_from_projection(
    expression: &SquareRootExpression<TrivariatePolynomial>,
    radicand: &TrivariatePolynomial,
    projection: &TrivariatePolynomial,
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
    branch: i8,
    domain: SelectedThirdAxisDomain2<'_>,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierAlgebraicFiberProjection2>> {
    selected_projected_trivariate_third_axis_parameters(
        projection,
        first_parameter,
        second_parameter,
        domain,
        policy,
        |candidate, projected_root_certified| {
            algebraic_cusp_projected_trivariate_square_root_sum_sign(
                expression,
                radicand,
                projection,
                first_parameter,
                second_parameter,
                candidate,
                branch,
                projected_root_certified,
                policy,
            )
        },
    )
}

/// Certifies that one projected third-axis candidate belongs to the two
/// selected source roots, rather than to a conjugate pair introduced by the
/// sequential resultants.
///
/// The two defining polynomials and `incidence` form a square system in the
/// three parameter axes.  On a sufficiently refined product isolator, strict
/// opposite signs on each pair of coordinate faces give a Poincare--Miranda
/// existence proof.  Each source box contains exactly its selected root and
/// the third box contains exactly one root of the authored projection, so the
/// certified zero is necessarily the represented parameter triple.  This is
/// a division-free fast authority for transverse roots; multiple roots fall
/// through to the general exact signer.
/// A refused axis grid returns a storage error without a box verdict.
fn projected_selected_trivariate_candidate_has_box_root(
    incidence: &TrivariatePolynomial,
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
    third_parameter: &BezierParameter2,
    maximum_steps: usize,
) -> CurveResult<bool> {
    let strict = &CurveContext::STRICT;
    match (first_parameter, second_parameter, third_parameter) {
        (
            BezierParameter2::Exact(first),
            second @ BezierParameter2::Algebraic(second_algebraic),
            third @ BezierParameter2::Algebraic(_),
        ) => {
            let Some((incidence, [1, 2])) =
                trivariate_specialize_axis_bivariate(incidence, 0, first)?
            else {
                return Ok(false);
            };
            let defining = BivariatePolynomial::new(
                second_algebraic
                    .polynomial()
                    .coefficients()
                    .iter()
                    .map(|coefficient| vec![coefficient.clone()])
                    .collect(),
            );
            return projected_bivariate_parameter_pair_has_box_root(
                &defining, &incidence, second, third, strict,
            );
        }
        (
            first @ BezierParameter2::Algebraic(first_algebraic),
            BezierParameter2::Exact(second),
            third @ BezierParameter2::Algebraic(_),
        ) => {
            let Some((incidence, [0, 2])) =
                trivariate_specialize_axis_bivariate(incidence, 1, second)?
            else {
                return Ok(false);
            };
            let defining = BivariatePolynomial::new(
                first_algebraic
                    .polynomial()
                    .coefficients()
                    .iter()
                    .map(|coefficient| vec![coefficient.clone()])
                    .collect(),
            );
            return projected_bivariate_parameter_pair_has_box_root(
                &defining, &incidence, first, third, strict,
            );
        }
        (
            first @ BezierParameter2::Algebraic(_),
            second @ BezierParameter2::Algebraic(_),
            BezierParameter2::Exact(third),
        ) => {
            let Some((incidence, [0, 1])) =
                trivariate_specialize_axis_bivariate(incidence, 2, third)?
            else {
                return Ok(false);
            };
            return Ok(matches!(
                signed_bivariate_at_parameter_pair_exact_first(&incidence, first, second,)?,
                Classification::Decided(RealSign::Zero)
            ));
        }
        (BezierParameter2::Exact(first), BezierParameter2::Exact(second), third) => {
            let Some((incidence, [1, 2])) =
                trivariate_specialize_axis_bivariate(incidence, 0, first)?
            else {
                return Ok(false);
            };
            return Ok(matches!(
                signed_coefficients_at_parameter(
                    &bivariate_specialize_first(&incidence, second)?,
                    third,
                    strict,
                )?,
                Classification::Decided(RealSign::Zero)
            ));
        }
        (first, BezierParameter2::Exact(second), BezierParameter2::Exact(third)) => {
            let Some((incidence, [0, 2])) =
                trivariate_specialize_axis_bivariate(incidence, 1, second)?
            else {
                return Ok(false);
            };
            return Ok(matches!(
                signed_coefficients_at_parameter(
                    &bivariate_specialize_second(&incidence, third)?,
                    first,
                    strict,
                )?,
                Classification::Decided(RealSign::Zero)
            ));
        }
        (BezierParameter2::Exact(first), second, BezierParameter2::Exact(third)) => {
            let Some((incidence, [1, 2])) =
                trivariate_specialize_axis_bivariate(incidence, 0, first)?
            else {
                return Ok(false);
            };
            return Ok(matches!(
                signed_coefficients_at_parameter(
                    &bivariate_specialize_second(&incidence, third)?,
                    second,
                    strict,
                )?,
                Classification::Decided(RealSign::Zero)
            ));
        }
        _ => {}
    }
    if !matches!(first_parameter, BezierParameter2::Algebraic(_))
        || !matches!(second_parameter, BezierParameter2::Algebraic(_))
        || !matches!(third_parameter, BezierParameter2::Algebraic(_))
    {
        return Ok(false);
    }

    let mut first_refinement = BezierParameterRefinement2::new(first_parameter, strict);
    let mut second_refinement = BezierParameterRefinement2::new(second_parameter, strict);
    let mut third_refinement = BezierParameterRefinement2::new(third_parameter, strict);
    let mut previous_box = None;
    for target_steps in [0_usize, 2, 4, 8, 16, 32, 64, 128, 256, 512] {
        if target_steps > maximum_steps {
            break;
        }
        // The incidence faces lie one target-box width away from the root.
        // Refine the retained source axes ahead of that width so their
        // coefficient variation cannot mask the transverse third-axis sign.
        let source_steps = target_steps.saturating_add(64);
        let first =
            crate::storage::require_slots(first_refinement.refine_to(source_steps)?)?.clone();
        let second =
            crate::storage::require_slots(second_refinement.refine_to(source_steps)?)?.clone();
        let third =
            crate::storage::require_slots(third_refinement.refine_to(target_steps)?)?.clone();
        if previous_box
            .as_ref()
            .is_some_and(|(old_first, old_second, old_third)| {
                old_first == &first && old_second == &second && old_third == &third
            })
        {
            break;
        }
        previous_box = Some((first.clone(), second.clone(), third.clone()));

        let defining_face_signs = |parameter: &BezierParameter2| {
            let BezierParameter2::Algebraic(parameter) = parameter else {
                return None;
            };
            let lower = Real::eval_poly(
                parameter.polynomial().coefficients(),
                parameter.interval().start(),
            );
            let upper = Real::eval_poly(
                parameter.polynomial().coefficients(),
                parameter.interval().end(),
            );
            Some((real_sign(&lower, strict)?, real_sign(&upper, strict)?))
        };
        let Some((first_lower, first_upper)) = defining_face_signs(&first) else {
            continue;
        };
        let Some((second_lower, second_upper)) = defining_face_signs(&second) else {
            continue;
        };
        if !strict_signs_are_opposite(Some(first_lower), Some(first_upper))
            || !strict_signs_are_opposite(Some(second_lower), Some(second_upper))
        {
            continue;
        }

        let restricted = trivariate_restrict_to_parameter_box(incidence, &first, &second, &third)?;
        let Some((third_coefficients, remaining)) =
            trivariate_axis_bivariate_coefficients(&restricted, 2)?
        else {
            continue;
        };
        if remaining != [0, 1] || third_coefficients.is_empty() {
            continue;
        }
        let lower_face = &third_coefficients[0];
        let upper_face = third_coefficients
            .iter()
            .skip(1)
            .fold(lower_face.clone(), |sum, coefficient| {
                bivariate_add(&sum, coefficient)
            });
        let lower_sign = bivariate_unit_square_strict_bernstein_sign(lower_face, strict)?;
        let upper_sign = bivariate_unit_square_strict_bernstein_sign(&upper_face, strict)?;
        if strict_signs_are_opposite(lower_sign, upper_sign) {
            return Ok(true);
        }
    }
    Ok(false)
}

/// Return a defining polynomial whose selected root is simple.
/// An exact linear equation suffices for a scalar. For a selected root,
/// try strict square-free reduction before testing successive derivatives
/// at that same root. A refused copy, reduction or derivative row blocks replay.
fn selected_parameter_simple_constraint(
    parameter: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<Vec<Real>>> {
    decided!(crate::policy::decided_after_work(()), Ok);
    let original = match parameter {
        BezierParameter2::Exact(value) => {
            let mut linear = decided!(crate::storage::workspace(2), Ok);
            linear.extend([-value.clone(), Real::one()]);
            return Ok(Classification::Decided(linear));
        }
        BezierParameter2::Algebraic(root) => root.polynomial().coefficients(),
    };
    let strict = policy.strict_counterpart();
    let row = decided!(crate::storage::copy(original), Ok);
    if let Some(square_free) = decided!(square_free_projection(row), Ok) {
        return Ok(Classification::Decided(square_free));
    }
    let mut constraint = decided!(crate::storage::copy(original), Ok);
    loop {
        if constraint.len() <= 1 {
            return Err(CurveError::InvalidBezierAlgebraicParameter);
        }
        let derivative = decided!(coefficient_storage(polynomial_derivative(&constraint)), Ok);
        match signed_coefficients_at_parameter(&derivative, parameter, &strict)? {
            Classification::Decided(RealSign::Positive | RealSign::Negative) => {
                return Ok(Classification::Decided(constraint));
            }
            Classification::Decided(RealSign::Zero) => constraint = derivative,
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
}

/// Replaces one projected parameter carrier by an exact lower-degree common
/// factor when that factor owns the already isolated root.
///
/// The proposal is accepted only after exact GCD construction, exact
/// square-free reduction, and a STRICT singleton root count in the original
/// isolating interval. Failure to find a smaller carrier is only a scheduling
/// miss. The original parameter remains authoritative. Refused work
/// or storage at any proof step blocks reuse of the input as a result.
fn selected_parameter_reduced_by_constraint(
    parameter: &BezierParameter2,
    constraint: &[Real],
) -> CurveResult<BezierParameter2> {
    let BezierParameter2::Algebraic(parameter) = parameter else {
        return Ok(parameter.clone());
    };
    let original = parameter.polynomial().coefficients();
    let Some(common) = greatest_common_divisor_univariate_polynomials_exact(original, constraint)?
    else {
        return Ok(BezierParameter2::Algebraic(parameter.clone()));
    };
    let Some(common) = crate::policy::require_projection(square_free_projection(common))? else {
        return Ok(BezierParameter2::Algebraic(parameter.clone()));
    };
    if common.len() <= 1 || common.len() >= original.len() {
        return Ok(BezierParameter2::Algebraic(parameter.clone()));
    }
    let Some(polynomial) = crate::policy::require_projection(crate::policy::optional_predicate(
        BezierParameterPolynomial::try_new_power_basis_with_policy(common, &CurveContext::STRICT)?,
    ))?
    else {
        return Ok(BezierParameter2::Algebraic(parameter.clone()));
    };
    match crate::policy::require_projection(crate::policy::optional_predicate(
        polynomial
            .root_count_in_interval_with_policy(parameter.interval(), &CurveContext::STRICT)?,
    ))? {
        Some(0) | None => Ok(BezierParameter2::Algebraic(parameter.clone())),
        Some(1) => Ok(BezierParameter2::Algebraic(
            BezierAlgebraicParameter2::from_certified_singleton(
                polynomial,
                parameter.interval().clone(),
            )?,
        )),
        Some(_) => Err(CurveError::Topology(
            "an exact common factor introduced multiple roots into a singleton interval".into(),
        )),
    }
}

/// Recover a square-free equation from the first algebraic parameter
/// of the unit-range projection. A degenerate fiber, a scalar-only list
/// or an inconclusive proof supplies no constraint. Work and storage
/// failures prevent the caller from falling back to the earlier carrier.
fn selected_trivariate_third_axis_constraint(
    polynomial: &TrivariatePolynomial,
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
) -> CurveResult<Option<Vec<Real>>> {
    let projection = selected_trivariate_third_axis_parameters(
        polynomial,
        first_parameter,
        second_parameter,
        SelectedThirdAxisDomain2::Finite(&CurveParameterRange2::unit()),
        &CurveContext::STRICT,
    )?;
    let Some(BezierAlgebraicFiberProjection2::Parameters(parameters)) =
        crate::policy::require_projection(crate::policy::optional_predicate(projection))?
    else {
        return Ok(None);
    };
    for parameter in parameters {
        if let BezierParameter2::Algebraic(root) = parameter {
            let row = crate::storage::require_slots(crate::storage::copy(
                root.polynomial().coefficients(),
            ))?;
            return crate::policy::require_projection(square_free_projection(row));
        }
    }
    Ok(None)
}

/// Lift the second parameter’s defining polynomial, or its linear equation for an exact
/// value, onto the second axis. The two selectors still choose the intended pair
/// independently.
fn independent_parameter_pair_incidence(second: &BezierParameter2) -> BivariatePolynomial {
    let coefficients = match second {
        BezierParameter2::Exact(parameter) => vec![-parameter.clone(), Real::one()],
        BezierParameter2::Algebraic(parameter) => parameter.polynomial().coefficients().to_vec(),
    };
    BivariatePolynomial::new(vec![coefficients])
}

/// Certifies projected-root membership through the first nonzero exact
/// subresultant in the selected source-pair fiber.
///
/// The ordinary resultant proves that the target constraint and projected
/// incidence share some root at the two selected source values. Scanning the
/// constrained subresultants then recovers their fiber GCD without a primitive
/// element. The target constraint is simple at the represented candidate, so
/// that GCD is transverse there even when the original geometric incidence
/// has even multiplicity; the existing product-box authority can therefore
/// correlate the exact root tuple.
fn projected_selected_trivariate_candidate_has_subresultant_root(
    projected_incidence: &TrivariatePolynomial,
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
    third_parameter: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<bool>> {
    projected_selected_trivariate_candidate_has_subresultant_root_with_resultant_limit(
        projected_incidence,
        first_parameter,
        second_parameter,
        third_parameter,
        MAX_PARALLEL_INTERSECTION_RESULTANT_DEGREE,
        policy,
    )
}

/// Trim leading terms that vanish on the selected pair and use the resultant to exclude
/// disjoint fibers. Correlate the candidate with the first surviving subresultant. Retry
/// a degree limit without the initial cap and propagate unresolved predicates.
/// A refused slice or reconstruction grid stops the subresultant search.
fn projected_selected_trivariate_candidate_has_subresultant_root_with_resultant_limit(
    projected_incidence: &TrivariatePolynomial,
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
    third_parameter: &BezierParameter2,
    max_resultant_degree: usize,
    policy: &CurveContext,
) -> CurveResult<Classification<bool>> {
    let strict = policy.strict_counterpart();
    let pair_incidence = independent_parameter_pair_incidence(second_parameter);
    let pair_sign = |polynomial: &BivariatePolynomial| {
        algebraic_selected_correlated_predicate_sign(
            &pair_incidence,
            polynomial,
            first_parameter,
            second_parameter,
            &strict,
        )
    };

    // Remove target-axis coefficients that vanish only in the selected pair
    // field. Retaining their globally nonzero conjugate values would give the
    // symbolic subresultant the wrong specialized degree.
    let Some((mut target_coefficients, [0, 1])) = decided!(
        polynomial_proof(trivariate_axis_bivariate_coefficients(
            projected_incidence,
            2
        )),
        Ok
    ) else {
        return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
    };
    while let Some(coefficient) = target_coefficients.last() {
        match pair_sign(coefficient)? {
            Classification::Decided(RealSign::Zero) if target_coefficients.len() > 1 => {
                target_coefficients.pop();
            }
            Classification::Decided(RealSign::Zero) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Decided(RealSign::Positive | RealSign::Negative) => break,
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
    let Some(projected_incidence) = decided!(
        polynomial_proof(trivariate_from_axis_bivariate_coefficients(
            &target_coefficients,
            2,
            [0, 1]
        )),
        Ok
    ) else {
        return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
    };
    let constraint = decided!(
        selected_parameter_simple_constraint(third_parameter, &strict)?,
        Ok
    );
    let mut config = CurveIntersectionResultantConfig {
        min_precision: hypersolve::PredicatePolicy::MAX_REFINEMENT_PRECISION,
        max_resultant_degree,
    };
    let mut resultant = resultant_trivariate_polynomial_univariate_constraint(
        &projected_incidence,
        &constraint,
        TrivariatePolynomialAxis::Third,
        config,
    );
    if resultant.status == TrivariateConstraintResultantStatus::DegreeBoundExceeded
        && config.max_resultant_degree != usize::MAX
    {
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "selected-pair-constrained-elimination",
            "unbounded-cold-continuation",
        );
        config.max_resultant_degree = usize::MAX;
        resultant = resultant_trivariate_polynomial_univariate_constraint(
            &projected_incidence,
            &constraint,
            TrivariatePolynomialAxis::Third,
            config,
        );
    }
    let resultant = match resultant.status {
        TrivariateConstraintResultantStatus::StorageUnavailable => {
            return Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable,
            ));
        }
        TrivariateConstraintResultantStatus::BudgetExhausted => {
            return Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
        }
        TrivariateConstraintResultantStatus::Constructed => resultant
            .resultant
            .expect("a constructed constrained resultant retains its polynomial"),
        TrivariateConstraintResultantStatus::UndecidedCoefficient => {
            return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
        }
        TrivariateConstraintResultantStatus::EmptyPolynomial
        | TrivariateConstraintResultantStatus::InvalidConstraint
        | TrivariateConstraintResultantStatus::DegreeBoundExceeded
        | TrivariateConstraintResultantStatus::ResultantError
        | TrivariateConstraintResultantStatus::InterpolationDivisionFailed => {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        }
    };
    match pair_sign(&resultant)? {
        Classification::Decided(RealSign::Positive | RealSign::Negative) => {
            return Ok(Classification::Decided(false));
        }
        Classification::Decided(RealSign::Zero) => {}
        Classification::Uncertain(reason) => {
            return Ok(Classification::Uncertain(reason));
        }
    }

    let maximum_order = target_coefficients
        .len()
        .saturating_sub(1)
        .min(constraint.len().saturating_sub(1));
    for order in 1..=maximum_order {
        let mut report = subresultant_trivariate_polynomial_univariate_constraint(
            &projected_incidence,
            &constraint,
            TrivariatePolynomialAxis::Third,
            order,
            config,
        );
        if report.status == TrivariateConstraintSubresultantStatus::DegreeBoundExceeded
            && config.max_resultant_degree != usize::MAX
        {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "selected-pair-constrained-elimination",
                "unbounded-cold-continuation",
            );
            config.max_resultant_degree = usize::MAX;
            report = subresultant_trivariate_polynomial_univariate_constraint(
                &projected_incidence,
                &constraint,
                TrivariatePolynomialAxis::Third,
                order,
                config,
            );
        }
        match report.status {
            TrivariateConstraintSubresultantStatus::Constructed => {}
            TrivariateConstraintSubresultantStatus::StorageUnavailable => {
                return Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable,
                ));
            }
            TrivariateConstraintSubresultantStatus::BudgetExhausted => {
                return Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted,
                ));
            }
            TrivariateConstraintSubresultantStatus::UndecidedCoefficient => {
                return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
            }
            TrivariateConstraintSubresultantStatus::EmptyPolynomial
            | TrivariateConstraintSubresultantStatus::InvalidConstraint
            | TrivariateConstraintSubresultantStatus::InvalidOrder
            | TrivariateConstraintSubresultantStatus::DegreeBoundExceeded
            | TrivariateConstraintSubresultantStatus::DeterminantError
            | TrivariateConstraintSubresultantStatus::InterpolationDivisionFailed => {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            }
        }
        let mut any_nonzero = false;
        let mut uncertainty = None;
        for coefficient in &report.coefficients {
            match pair_sign(coefficient)? {
                Classification::Decided(RealSign::Zero) => {}
                Classification::Decided(RealSign::Positive | RealSign::Negative) => {
                    any_nonzero = true;
                    break;
                }
                Classification::Uncertain(reason) => uncertainty = Some(reason),
            }
        }
        if !any_nonzero {
            if let Some(reason) = uncertainty {
                return Ok(Classification::Uncertain(reason));
            }
            continue;
        }
        let Some(gcd) = decided!(
            polynomial_proof(trivariate_from_axis_bivariate_coefficients(
                &report.coefficients,
                2,
                [0, 1]
            )),
            Ok
        ) else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
        if projected_selected_trivariate_candidate_has_box_root(
            &gcd,
            first_parameter,
            second_parameter,
            third_parameter,
            64,
        )? {
            return Ok(Classification::Decided(true));
        }
        return Ok(
            match trivariate_parameter_triple_sign_by_refinement(
                &gcd,
                first_parameter,
                second_parameter,
                third_parameter,
                &strict,
            )? {
                Classification::Decided(RealSign::Zero) => Classification::Decided(true),
                Classification::Decided(RealSign::Positive | RealSign::Negative) => {
                    Classification::Decided(false)
                }
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            },
        );
    }
    Err(CurveError::Topology(
        "a constrained subresultant sequence lost its nonzero terminal polynomial".into(),
    ))
}

/// Supply an exact scalar or a strictly certified isolated root to predicates that must
/// preserve the parameter selection.
/// Work denial or a refused point or isolated equation stops the selection.
fn bezier_parameter_root_representation(
    parameter: &BezierParameter2,
) -> CurveResult<AlgebraicRootRepresentation> {
    match parameter {
        BezierParameter2::Exact(parameter) => {
            Ok(AlgebraicRootRepresentation::from_exact_value(parameter)?)
        }
        BezierParameter2::Algebraic(parameter) => {
            certified_parameter_representation(parameter, &CurveContext::STRICT)
        }
    }
}

/// Applies one exact final-axis enumerator to the authored finite span and,
/// when requested, its regular incident ray.  Circle/parallel coefficient
/// authorities differ, but domain clipping and ordering are identical.
fn selected_axis_parameters_in_domain(
    domain: CurveParameterDomain2<'_>,
    policy: &CurveContext,
    mut parameters_in_domain: impl FnMut(
        SelectedThirdAxisDomain2<'_>,
    )
        -> CurveResult<Classification<BezierAlgebraicFiberProjection2>>,
) -> CurveResult<Classification<BezierAlgebraicFiberProjection2>> {
    let mut parameters =
        match parameters_in_domain(SelectedThirdAxisDomain2::Finite(domain.finite))? {
            Classification::Decided(BezierAlgebraicFiberProjection2::Parameters(parameters)) => {
                parameters
            }
            Classification::Decided(projection) => return Ok(Classification::Decided(projection)),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
    if domain.inclusion != [true; 2] {
        let mut owned = Vec::with_capacity(parameters.len());
        for parameter in parameters {
            match domain.contains_finite_parameter(&parameter.clone().into(), policy)? {
                Classification::Decided(true) => owned.push(parameter),
                Classification::Decided(false) => {}
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
        }
        parameters = owned;
    }
    if let Some(extension) = domain.extension {
        match parameters_in_domain(SelectedThirdAxisDomain2::IncidentRay {
            anchor: extension.anchor,
            direction: extension.direction,
            barrier: extension.barrier,
        })? {
            Classification::Decided(BezierAlgebraicFiberProjection2::Parameters(exterior)) => {
                parameters.reserve(exterior.len());
                for parameter in exterior {
                    // The finite cell owns shared roots, including its closed
                    // endpoints. Keep the original range authorities for this
                    // decision; outward root-isolation bounds are only a schedule.
                    match domain.contains_finite_parameter(&parameter.clone().into(), policy)? {
                        Classification::Decided(true) => {}
                        Classification::Decided(false) => parameters.push(parameter),
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                }
            }
            Classification::Decided(projection) => return Ok(Classification::Decided(projection)),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
    }
    Ok(Classification::Decided(
        BezierAlgebraicFiberProjection2::Parameters(parameters),
    ))
}

impl BezierDirectPairRadialParallelFastPath2 {
    /// Recover the two native source parameters in tensor order. A deeper dependency
    /// requires the recursive system.
    fn compact_source_parameters(&self) -> Option<[BezierParameter2; 2]> {
        self.pair_map.compact_source_parameters()
    }

    /// Sign the part independent of the target speed root on the original pair
    /// branch. Missing source axes leave this specialization unsupported.
    fn pair_expression_sign(
        &self,
        expression: &SquareRootExpression<TrivariatePolynomial>,
        target_parameter: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        let Some([first_parameter, second_parameter]) = self.compact_source_parameters() else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
        algebraic_cusp_trivariate_square_root_sum_sign(
            expression,
            &self.pair_discriminant,
            &first_parameter,
            &second_parameter,
            target_parameter,
            self.branch,
            policy,
        )
    }

    /// Restore both the oriented pair radical and the positive target speed at a
    /// selected target visit.
    fn expression_sign(
        &self,
        expression: &TwoSquareRootExpression<TrivariatePolynomial>,
        target_parameter: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        let Some([first_parameter, second_parameter]) = self.compact_source_parameters() else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
        algebraic_cusp_trivariate_two_square_root_sum_sign(
            expression,
            &self.pair_discriminant,
            &self.candidate_speed_squared,
            &first_parameter,
            &second_parameter,
            target_parameter,
            self.branch,
            policy,
        )
    }

    /// Isolate the twice-projected roots on the requested axis domain. Replay the
    /// original two-root equation to reject conjugates.
    fn expression_parameters(
        &self,
        domain: SelectedThirdAxisDomain2<'_>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierAlgebraicFiberProjection2>> {
        let Some([first_parameter, second_parameter]) = self.compact_source_parameters() else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
        selected_projected_trivariate_third_axis_parameters(
            &self.incidence_projection,
            &first_parameter,
            &second_parameter,
            domain,
            policy,
            |candidate, projected_root_certified| {
                algebraic_cusp_projected_trivariate_two_square_root_sum_sign(
                    &self.incidence,
                    Some(&self.incidence_candidate_norm),
                    &self.pair_discriminant,
                    &self.candidate_speed_squared,
                    &self.incidence_projection,
                    &first_parameter,
                    &second_parameter,
                    candidate,
                    self.branch,
                    projected_root_certified,
                    policy,
                )
            },
        )
    }

    /// Combine finite and permitted exterior visits. The closed finite range owns any
    /// shared boundary roots.
    fn parameters_with_incident_domain(
        &self,
        domain: CurveParameterDomain2<'_>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierAlgebraicFiberProjection2>> {
        selected_axis_parameters_in_domain(domain, policy, |domain| {
            self.expression_parameters(domain, policy)
        })
    }

    /// Check nonzero weight and positive source speed before normalizing the
    /// parallel. A negative squared speed contradicts the construction.
    fn target_is_regular(
        &self,
        target_parameter: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        match signed_coefficients_at_parameter(&self.target_weight, target_parameter, policy)? {
            Classification::Decided(RealSign::Positive | RealSign::Negative) => {}
            Classification::Decided(RealSign::Zero) => {
                return Ok(Classification::Decided(false));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
        Ok(
            match signed_coefficients_at_parameter(
                &self.target_speed_squared,
                target_parameter,
                policy,
            )? {
                Classification::Decided(RealSign::Positive) => Classification::Decided(true),
                Classification::Decided(RealSign::Zero) => Classification::Decided(false),
                Classification::Decided(RealSign::Negative) => {
                    return Err(CurveError::Topology(
                        "a pair-radial circle/parallel target had negative speed squared".into(),
                    ));
                }
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            },
        )
    }

    /// Assume regular incidence. Exclude the open opposite half and distinguish the
    /// two boundary points by the sign of the diameter projection.
    fn contact_location(
        &self,
        target_parameter: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<BezierAlgebraicCuspSemicircleContactLocation2>>> {
        let selected = decided!(
            self.expression_sign(&self.selected_half_plane, target_parameter, policy)?,
            Ok
        );
        Ok(match selected {
            RealSign::Negative => Classification::Decided(None),
            RealSign::Positive => Classification::Decided(Some(
                BezierAlgebraicCuspSemicircleContactLocation2::Interior,
            )),
            RealSign::Zero => {
                match self.expression_sign(&self.diameter, target_parameter, policy)? {
                    Classification::Decided(RealSign::Positive) => Classification::Decided(Some(
                        BezierAlgebraicCuspSemicircleContactLocation2::Start,
                    )),
                    Classification::Decided(RealSign::Negative) => Classification::Decided(Some(
                        BezierAlgebraicCuspSemicircleContactLocation2::End,
                    )),
                    Classification::Decided(RealSign::Zero) => {
                        return Err(CurveError::Topology(
                            "a pair-radial nonzero circle contact had zero local diameter".into(),
                        ));
                    }
                    Classification::Uncertain(reason) => Classification::Uncertain(reason),
                }
            }
        })
    }

    /// Bring the cross term to the dot term’s positive speed scale before signing
    /// their linear combination. A failed coefficient operation returns its
    /// reason before any sign decision on the selected source.
    fn tangent_cross_dot_source_sign(
        &self,
        target_parameter: &BezierParameter2,
        cross_scale: &Real,
        dot_scale: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        let expression = decided!(
            Classification::from((|| {
                Ok(TwoSquareRootExpression {
                    product: TrivariatePolynomial::linear_combination(&[
                        (&self.tangent_cross_source.radical, cross_scale),
                        (&self.tangent_dot_source.product, dot_scale),
                    ])?,
                    first: self.tangent_dot_source.first.scale(dot_scale)?,
                    second: TrivariatePolynomial::linear_combination(&[
                        (&self.tangent_cross_source.rational, cross_scale),
                        (&self.tangent_dot_source.second, dot_scale),
                    ])?,
                    rational: self.tangent_dot_source.rational.scale(dot_scale)?,
                })
            })()),
            Ok
        );
        self.expression_sign(&expression, target_parameter, policy)
    }

    /// Compare the radial projection with a homogeneous multiple of the squared
    /// radius using the same two radical sheets as the contact.
    fn diameter_parameter_sign(
        &self,
        target_parameter: &BezierParameter2,
        denominator: &Real,
        radial_coefficient: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        let expression = decided!(
            Classification::from(self.diameter.scale(denominator).and_then(|diameter| {
                self.radius_squared_denominator
                    .scale(radial_coefficient)
                    .and_then(|radius| diameter.subtract(&radius))
            })),
            Ok
        );
        self.expression_sign(&expression, target_parameter, policy)
    }
}

/// A missing field enclosure permits another proof or a finer box.
/// A work or storage failure must reach the caller before any fallback.
fn optional_enclosure<T>(bounds: Result<T, UncertaintyReason>) -> Classification<Option<T>> {
    match bounds {
        Ok(bounds) => crate::policy::decided_after_work(Some(bounds)),
        Err(UncertaintyReason::Unsupported) => crate::policy::decided_after_work(None),
        Err(reason) => Classification::Uncertain(reason),
    }
}

/// Keep the original source order and reserve the final slot for the
/// caller's target. Zero steps copy selectors without narrowing them.
/// Refusal drops the prefix before the target or its proof is evaluated.
fn refined_sources_for_target(
    sources: &[AlgebraicRootRepresentation],
    steps: usize,
) -> Classification<Vec<AlgebraicRootRepresentation>> {
    let mut roots = decided!(crate::storage::workspace(sources.len().saturating_add(1)));
    for source in sources {
        roots.push(decided!(hypersolve::refine_source_bounds(source, steps)));
    }
    crate::policy::decided_after_work(roots)
}

/// Retain each selected source in order and append one target visit.
/// Zero refinement steps copy the original selectors. If a source or
/// target cannot be retained, discard the prefix before signing a tensor.
/// Defer target refinement until every source has succeeded so a
/// refused source cannot spend work on the target or prime its cache.
fn sources_with_target<T: std::borrow::Borrow<BezierParameter2>>(
    sources: &[AlgebraicRootRepresentation],
    steps: usize,
    target: impl FnOnce() -> Classification<T>,
) -> Classification<Vec<AlgebraicRootRepresentation>> {
    let mut roots = decided!(refined_sources_for_target(sources, steps));
    let target = decided!(crate::policy::classification_after_work(target()));
    roots.push(decided!(
        bezier_parameter_root_representation(target.borrow())
            .map_or_else(crate::policy::projection_failure, Classification::Decided)
    ));
    crate::policy::decided_after_work(roots)
}

impl BezierRepresentedCircleParallelSystem2 {
    /// Evaluate a polynomial independent of the speed radical at the complete
    /// selected tuple.
    fn polynomial_sign(
        &self,
        polynomial: &DenseTensorPolynomial,
        target_parameter: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        dense_polynomial_tuple_sign(
            polynomial,
            &decided!(
                sources_with_target(&self.sources, 0, || Classification::Decided(
                    target_parameter
                )),
                Ok
            ),
            policy,
        )
    }

    /// Sign the original expression with the positive source speed. Squared candidate
    /// equations cannot select the intended normal.
    fn expression_sign(
        &self,
        expression: &BezierRepresentedCircleParallelExpression2,
        target_parameter: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        dense_positive_square_root_sum_sign(
            &expression.rational,
            &expression.radical,
            &self.speed_squared,
            &decided!(
                sources_with_target(&self.sources, 0, || Classification::Decided(
                    target_parameter
                )),
                Ok
            ),
            policy,
        )
    }

    /// Project the supplied equation onto the target axis, including any allowed
    /// incident ray. Projected roots still need branch checks.
    fn parameters_with_incident_domain(
        &self,
        polynomial: &DenseTensorPolynomial,
        domain: CurveParameterDomain2<'_>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierAlgebraicFiberProjection2>> {
        selected_dense_last_axis_parameters_with_incident_domain(
            polynomial,
            &self.sources,
            domain,
            policy,
        )
    }

    /// Exclude poles and stationary sources. A negative squared tangent length is an
    /// inconsistent represented frame.
    fn target_is_regular(
        &self,
        target_parameter: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        match self.polynomial_sign(&self.weight, target_parameter, policy)? {
            Classification::Decided(RealSign::Positive | RealSign::Negative) => {}
            Classification::Decided(RealSign::Zero) => {
                return Ok(Classification::Decided(false));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
        Ok(
            match self.polynomial_sign(&self.speed_squared, target_parameter, policy)? {
                Classification::Decided(RealSign::Positive) => Classification::Decided(true),
                Classification::Decided(RealSign::Zero) => Classification::Decided(false),
                Classification::Decided(RealSign::Negative) => {
                    return Err(CurveError::Topology(
                        "a represented circle/parallel target had negative speed squared".into(),
                    ));
                }
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            },
        )
    }

    /// Classify a regular incident point by the oriented half-plane. A zero diameter
    /// coordinate on its boundary contradicts a nonzero radius.
    fn contact_location(
        &self,
        target_parameter: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<BezierAlgebraicCuspSemicircleContactLocation2>>> {
        let selected = decided!(
            self.expression_sign(&self.selected_half_plane, target_parameter, policy)?,
            Ok
        );
        Ok(match selected {
            RealSign::Negative => Classification::Decided(None),
            RealSign::Positive => Classification::Decided(Some(
                BezierAlgebraicCuspSemicircleContactLocation2::Interior,
            )),
            RealSign::Zero => {
                match self.expression_sign(&self.diameter, target_parameter, policy)? {
                    Classification::Decided(RealSign::Positive) => Classification::Decided(Some(
                        BezierAlgebraicCuspSemicircleContactLocation2::Start,
                    )),
                    Classification::Decided(RealSign::Negative) => Classification::Decided(Some(
                        BezierAlgebraicCuspSemicircleContactLocation2::End,
                    )),
                    Classification::Decided(RealSign::Zero) => {
                        return Err(CurveError::Topology(
                            "a represented nonzero circle contact had zero local diameter".into(),
                        ));
                    }
                    Classification::Uncertain(reason) => Classification::Uncertain(reason),
                }
            }
        })
    }

    /// Scale the cross term by the same positive speed as the dot term and combine
    /// before deciding a sign. Tensor capacity can limit this proof.
    fn tangent_cross_dot_source_sign(
        &self,
        target_parameter: &BezierParameter2,
        cross_scale: &Real,
        dot_scale: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        let Some(expression) = (|| {
            Some(BezierRepresentedCircleParallelExpression2 {
                rational: self.tangent_dot_source.rational.scale(dot_scale)?,
                radical: self
                    .tangent_cross_source
                    .scale(cross_scale)?
                    .add(&self.tangent_dot_source.radical.scale(dot_scale)?)?,
            })
        })() else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
        self.expression_sign(&expression, target_parameter, policy)
    }

    /// Sign the denominator times the diameter projection minus the radial
    /// coefficient times the squared radius on the positive speed sheet.
    fn diameter_parameter_sign(
        &self,
        target_parameter: &BezierParameter2,
        denominator: &Real,
        radial_coefficient: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        let Some(expression) = (|| {
            Some(BezierRepresentedCircleParallelExpression2 {
                rational: self.diameter.rational.scale(denominator)?.subtract(
                    &self
                        .radius_squared_denominator
                        .rational
                        .scale(radial_coefficient)?,
                )?,
                radical: self.diameter.radical.scale(denominator)?.subtract(
                    &self
                        .radius_squared_denominator
                        .radical
                        .scale(radial_coefficient)?,
                )?,
            })
        })() else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
        self.expression_sign(&expression, target_parameter, policy)
    }
}

impl BezierChordNormalDenseChordParameterMapSystem2 {
    /// Import the selected affine target and the support roots once per
    /// contact branch. Missing branch evidence is a topology error. A failed
    /// field construction leaves the slot available for a later attempt.
    fn recursive_contact_field(
        &self,
        contact: &BezierAlgebraicCuspSemicircleChordContact2,
    ) -> CurveResult<Option<RecursiveQuadraticField>> {
        let index = match contact.branch {
            -1 => 0,
            0 => 1,
            1 => 2,
            _ => {
                return Err(CurveError::Topology(
                    "a dense chord contact retained an invalid radical branch".into(),
                ));
            }
        };
        let slot = &self.recursive_contact_fields[index];
        if let Some(field) = slot.get() {
            return Ok(Some(field.clone()));
        }
        let target = contact.projective_parameter.as_ref().ok_or_else(|| {
            CurveError::Topology(
                "a dense chord contact lost its target parameter while entering the recursive field"
                    .into(),
            )
        })?;
        let Some(field) = crate::storage::require_slots(RecursiveQuadraticField::base(
            crate::storage::require_slots(sources_with_target(
                &self.projective.source_representations,
                0,
                || Classification::Decided(target),
            ))?,
            crate::storage::require_slots(copy_recursive_tensor(
                &self.projective.first_speed_squared,
            ))?,
            crate::storage::require_slots(copy_recursive_tensor(
                &self.projective.second_speed_squared,
            ))?,
        ))?
        else {
            return Ok(None);
        };
        let _ = slot.set(field);
        Ok(slot.get().cloned())
    }
}

impl BezierChordNormalDenseMapSystem2 {
    /// Try strict interval signs through 64 refinement steps. If the
    /// intervals still meet zero, use the two-radical sign engine under
    /// the caller's policy with the last refined sources.
    fn expression_sign(
        &self,
        expression: &TwoSquareRootExpression<DenseTensorPolynomial>,
        target_parameter: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        let strict = &CurveContext::STRICT;
        let mut target_refinement = BezierParameterRefinement2::new(target_parameter, strict);
        let mut refined_sources = None;
        for refinement_steps in [0_usize, 2, 4, 8, 16, 32, 64] {
            let sources = decided!(
                sources_with_target(&self.source_representations, refinement_steps, || {
                    target_refinement
                        .refine_to(refinement_steps)
                        .unwrap_or_else(crate::policy::projection_failure)
                }),
                Ok
            );
            if let Some(sign) = decided!(
                optional_enclosure(dense_two_positive_square_root_interval(
                    expression,
                    &self.first_speed_squared,
                    &self.second_speed_squared,
                    &sources,
                    Default::default()
                )),
                Ok
            )
            .as_ref()
            .and_then(dense_strict_interval_sign)
            {
                return Ok(Classification::Decided(sign));
            }
            refined_sources = Some(sources);
        }
        dense_two_positive_square_root_sum_sign(
            expression,
            &self.first_speed_squared,
            &self.second_speed_squared,
            &refined_sources.expect("the schedule starts with zero refinement steps"),
            policy,
        )
    }
}

/// Largest stored target degree across every radical component of the
/// supplied expressions. Trailing zeros occupy slots in this chart.
/// Return no bound for an empty input or a component without a target
/// axis. Inspect only tensor shapes, without allocating a degree list.
fn dense_expression_last_axis_degree(
    expressions: &[&TwoSquareRootExpression<DenseTensorPolynomial>],
) -> Option<usize> {
    let mut extent = 0;
    for expression in expressions {
        for polynomial in [
            &expression.rational,
            &expression.first,
            &expression.second,
            &expression.product,
        ] {
            extent = extent.max(*polynomial.dimensions().last()?);
        }
    }
    extent.checked_sub(1)
}

/// Converts one coefficient of the final affine-parameter axis into the
/// existing retained two-radical base field. The unit final axis is removed
/// without eliminating a source root. Report resource refusals during
/// extraction or removal separately from unsupported field embedding.
fn recursive_quadratic_base_expression_coefficient(
    expression: &TwoSquareRootExpression<DenseTensorPolynomial>,
    power: usize,
    base: &triomphe::Arc<RecursiveQuadraticBaseField>,
) -> Result<RecursiveQuadraticValue, UncertaintyReason> {
    let unsupported = UncertaintyReason::Unsupported;
    let coefficient = |polynomial: &DenseTensorPolynomial| {
        let mut coefficient = match selected_dense_coefficient(polynomial, power) {
            Classification::Decided(row) => row,
            Classification::Uncertain(reason) => return Err(reason),
        };
        let axis = coefficient
            .dimensions()
            .len()
            .checked_sub(1)
            .ok_or(unsupported)?;
        match coefficient
            .remove_independent_axis(axis, hypersolve::PredicatePolicy::MAX_REFINEMENT_PRECISION)
        {
            Classification::Decided(true) => Ok(coefficient),
            Classification::Decided(false) => Err(unsupported),
            Classification::Uncertain(reason) => Err(reason),
        }
    };
    RecursiveQuadraticValue::from_base(
        base.clone(),
        TwoSquareRootExpression {
            rational: coefficient(&expression.rational)?,
            first: coefficient(&expression.first)?,
            second: coefficient(&expression.second)?,
            product: coefficient(&expression.product)?,
        },
    )
}

/// Evaluates `E(n/d)` homogeneously as `d^degree E(n/d)` in a retained
/// recursive field. The caller supplies one common degree when expressions
/// must later be added, so their positive projective scales remain identical.
/// Preserve the first coefficient, lift or Horner arithmetic failure.
fn recursive_quadratic_expression_projective_numerator(
    expression: &TwoSquareRootExpression<DenseTensorPolynomial>,
    base: &triomphe::Arc<RecursiveQuadraticBaseField>,
    field: &RecursiveQuadraticField,
    numerator: &RecursiveQuadraticValue,
    denominator: &RecursiveQuadraticValue,
    degree: usize,
) -> Result<RecursiveQuadraticValue, UncertaintyReason> {
    let coefficient = |power| {
        field.lift(&recursive_quadratic_base_expression_coefficient(
            expression, power, base,
        )?)
    };
    let mut value = coefficient(degree)?;
    let mut denominator_power = field.constant(Real::one())?;
    for power in (0..degree).rev() {
        denominator_power = denominator_power.multiply(denominator)?;
        value = value
            .multiply(numerator)?
            .add(&coefficient(power)?.multiply(&denominator_power)?)?;
    }
    Ok(value)
}

/// Check each target coefficient in the selected two-speed field.
/// A nonzero coefficient rules out identity even if the norm vanishes.
/// Propagate an unavailable coefficient or undecided sign.
fn chord_normal_dense_expression_is_identically_zero(
    map: &BezierChordNormalDenseMapSystem2,
    expression: &TwoSquareRootExpression<DenseTensorPolynomial>,
    policy: &CurveContext,
) -> CurveResult<Classification<bool>> {
    let target_count = [
        expression
            .rational
            .dimensions()
            .last()
            .copied()
            .unwrap_or(1),
        expression.first.dimensions().last().copied().unwrap_or(1),
        expression.second.dimensions().last().copied().unwrap_or(1),
        expression.product.dimensions().last().copied().unwrap_or(1),
    ]
    .into_iter()
    .max()
    .unwrap_or(1);
    for power in 0..target_count {
        let coefficient = TwoSquareRootExpression {
            rational: decided!(selected_dense_coefficient(&expression.rational, power), Ok),
            first: decided!(selected_dense_coefficient(&expression.first, power), Ok),
            second: decided!(selected_dense_coefficient(&expression.second, power), Ok),
            product: decided!(selected_dense_coefficient(&expression.product, power), Ok),
        };
        match map.expression_sign(&coefficient, &BezierParameter2::Exact(Real::zero()), policy)? {
            Classification::Decided(RealSign::Zero) => {}
            Classification::Decided(RealSign::Negative | RealSign::Positive) => {
                return Ok(Classification::Decided(false));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
    Ok(Classification::Decided(true))
}

/// Test one isolated norm root against the continuous positive speed
/// sheet supplied by the caller. Strict separation excludes it. Opposite
/// signs on the two faces certify a crossing because the isolator contains
/// only one projected zero. A point interval or an even contact can require
/// exact replay after the last refinement. Refused work stops both paths.
fn dense_transverse_root(
    source_representations: &[AlgebraicRootRepresentation],
    target_parameter: &BezierParameter2,
    enclosure: impl Fn(&[AlgebraicRootRepresentation]) -> Result<RealInterval, UncertaintyReason>,
) -> Classification<Option<bool>> {
    let sign = |tuple: &[AlgebraicRootRepresentation]| {
        optional_enclosure(enclosure(tuple))
            .map(|bounds| bounds.as_ref().and_then(dense_strict_interval_sign))
    };
    let strict = &CurveContext::STRICT;
    let mut target_refinement = BezierParameterRefinement2::new(target_parameter, strict);
    for target_steps in [0_usize, 2, 4, 8, 16, 32, 64, 128, 256, 512] {
        let source_steps = target_steps.saturating_add(64);
        let mut sources = decided!(sources_with_target(
            source_representations,
            source_steps,
            || target_refinement
                .refine_to(target_steps)
                .unwrap_or_else(crate::policy::projection_failure)
        ));
        if matches!(
            decided!(sign(&sources)),
            Some(RealSign::Negative | RealSign::Positive)
        ) {
            return Classification::Decided(Some(false));
        }
        let last = sources.last_mut().expect("target follows all sources");
        let lower_root = decided!(coefficient_storage(
            AlgebraicRootRepresentation::from_exact_value(&last.interval.lower)
        ));
        let upper_root = decided!(coefficient_storage(
            AlgebraicRootRepresentation::from_exact_value(&last.interval.upper)
        ));
        *last = lower_root;
        let lower = decided!(sign(&sources));
        *sources
            .last_mut()
            .expect("the lower face replaced the target") = upper_root;
        let upper = decided!(sign(&sources));
        if strict_signs_are_opposite(lower, upper) {
            return crate::policy::decided_after_work(Some(true));
        }
    }
    crate::policy::decided_after_work(None)
}

/// Replay projected candidates in isolation order, keeping the selected
/// visits and their multiplicities in the original buffer. On error,
/// cancellation or an undecided sign, discard the entire partial result.
fn retain_projected_parameters(
    mut candidates: Vec<BezierParameter2>,
    mut belongs: impl FnMut(&BezierParameter2) -> CurveResult<Classification<bool>>,
) -> CurveResult<Classification<Vec<BezierParameter2>>> {
    let mut retained = 0;
    for index in 0..candidates.len() {
        if decided!(
            crate::policy::classify_result_with_work(|| belongs(&candidates[index]))?,
            Ok
        ) {
            candidates.swap(retained, index);
            retained += 1;
        }
    }
    candidates.truncate(retained);
    Ok(crate::policy::decided_after_work(candidates))
}

#[cfg(test)]
use crate::test_support::check_rational_dispatch;

/// Project over both radical signs, then filter isolated candidates on
/// the original speed sheets. For a zero projection, distinguish a true
/// identity from a degenerate norm by replaying every coefficient.
fn chord_normal_dense_expression_parameters(
    map: &BezierChordNormalDenseMapSystem2,
    expression: &TwoSquareRootExpression<DenseTensorPolynomial>,
    domain: SelectedThirdAxisDomain2<'_>,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierAlgebraicFiberProjection2>> {
    let projection = decided!(
        Classification::from(expression.projection(
            &map.first_speed_squared,
            &map.second_speed_squared,
            &map.source_representations,
        )),
        Ok
    );
    let candidates = match selected_dense_last_axis_parameters(
        &projection,
        &map.source_representations,
        domain,
        policy,
    )? {
        Classification::Decided(BezierAlgebraicFiberProjection2::Parameters(candidates)) => {
            candidates
        }
        Classification::Decided(BezierAlgebraicFiberProjection2::IdenticallyZero) => {
            return Ok(
                match chord_normal_dense_expression_is_identically_zero(map, expression, policy)? {
                    Classification::Decided(true) => {
                        Classification::Decided(BezierAlgebraicFiberProjection2::IdenticallyZero)
                    }
                    Classification::Decided(false) => {
                        Classification::Decided(BezierAlgebraicFiberProjection2::Degenerate)
                    }
                    Classification::Uncertain(reason) => Classification::Uncertain(reason),
                },
            );
        }
        Classification::Decided(BezierAlgebraicFiberProjection2::Degenerate) => {
            return Ok(Classification::Decided(
                BezierAlgebraicFiberProjection2::Degenerate,
            ));
        }
        Classification::Uncertain(reason) => {
            return Ok(Classification::Uncertain(reason));
        }
    };
    let retained = retain_projected_parameters(candidates, |candidate| {
        let transverse = decided!(
            dense_transverse_root(&map.source_representations, candidate, |tuple| {
                dense_two_positive_square_root_interval(
                    expression,
                    &map.first_speed_squared,
                    &map.second_speed_squared,
                    tuple,
                    Default::default(),
                )
            }),
            Ok
        );
        if let Some(accepted) = transverse {
            return Ok(Classification::Decided(accepted));
        }
        Ok(map
            .expression_sign(expression, candidate, policy)?
            .map(|sign| sign == RealSign::Zero))
    })?;
    Ok(retained.map(BezierAlgebraicFiberProjection2::Parameters))
}

/// Order the selected roots as the pair's two source choices followed by
/// the two chord endpoints. A recursive pair without compact parameters
/// cannot supply this four-axis chart.
fn selected_radial_chord_parameters(
    system: &BezierSelectedRadialCircleChordParameterMapSystem2,
) -> Option<[BezierParameter2; 4]> {
    let [first, second] = system.pair_map.compact_source_parameters()?;
    Some([
        first,
        second,
        system.first_parameter.clone(),
        system.second_parameter.clone(),
    ])
}

/// Sign a coefficient in the selected pair extension over all four roots.
/// A double pair root drops the radical. Otherwise apply the pair branch
/// before comparing magnitudes, so a conjugate cannot certify cancellation.
/// A denied coefficient product propagates the recorded work refusal.
fn selected_radial_chord_pair_expression_sign(
    system: &BezierSelectedRadialCircleChordParameterMapSystem2,
    expression: &SquareRootExpression<DenseTensorPolynomial>,
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    let Some(owned_parameters) = selected_radial_chord_parameters(system) else {
        return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
    };
    let parameters = [
        &owned_parameters[0],
        &owned_parameters[1],
        &owned_parameters[2],
        &owned_parameters[3],
    ];
    let rational = decided!(
        quadrivariate_parameter_tuple_sign_by_refinement(&expression.rational, parameters, policy,)?,
        Ok
    );
    if system.pair_branch == 0 {
        return Ok(Classification::Decided(rational));
    }
    let radical = match quadrivariate_parameter_tuple_sign_by_refinement(
        &expression.radical,
        parameters,
        policy,
    )? {
        Classification::Decided(sign) if system.pair_branch < 0 => match sign {
            RealSign::Negative => RealSign::Positive,
            RealSign::Zero => RealSign::Zero,
            RealSign::Positive => RealSign::Negative,
        },
        Classification::Decided(sign) => sign,
        Classification::Uncertain(reason) => {
            return Ok(Classification::Uncertain(reason));
        }
    };
    match (rational, radical) {
        (RealSign::Zero, sign) | (sign, RealSign::Zero) => {
            return Ok(Classification::Decided(sign));
        }
        (first, second) if first == second => {
            return Ok(Classification::Decided(first));
        }
        _ => {}
    }
    let Some(radical_squared) = expression.radical.multiply(&expression.radical) else {
        return Ok(crate::policy::classification_after_work(
            Classification::Uncertain(UncertaintyReason::Unsupported),
        ));
    };
    let Some(magnitude) = DenseTensorPolynomial::sum_products(&[
        (&expression.rational, &expression.rational, false),
        (&radical_squared, &system.pair_discriminant, true),
    ]) else {
        return Ok(crate::policy::classification_after_work(
            Classification::Uncertain(UncertaintyReason::Unsupported),
        ));
    };
    Ok(
        match quadrivariate_parameter_tuple_sign_by_refinement(&magnitude, parameters, policy)? {
            Classification::Decided(RealSign::Positive) => Classification::Decided(rational),
            Classification::Decided(RealSign::Negative) => Classification::Decided(radical),
            Classification::Decided(RealSign::Zero) => Classification::Decided(RealSign::Zero),
            Classification::Uncertain(reason) => Classification::Uncertain(reason),
        },
    )
}

/// Sign the retained term plus the signed chord radical times its coefficient.
/// Both coefficients use the selected pair sheet. Only opposite nonzero terms
/// need a magnitude comparison in that same extension.
/// Report an exhausted tensor product separately from unsupported arithmetic.
fn selected_radial_chord_nested_expression_sign(
    system: &BezierSelectedRadialCircleChordParameterMapSystem2,
    expression: &NestedChordExpression<DenseTensorPolynomial>,
    branch: i8,
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    debug_assert!((-1..=1).contains(&branch));
    let retained = decided!(
        selected_radial_chord_pair_expression_sign(system, &expression.retained, policy)?,
        Ok
    );
    if branch == 0 {
        return Ok(Classification::Decided(retained));
    }
    let candidate =
        match selected_radial_chord_pair_expression_sign(system, &expression.candidate, policy)? {
            Classification::Decided(sign) if branch < 0 => match sign {
                RealSign::Negative => RealSign::Positive,
                RealSign::Zero => RealSign::Zero,
                RealSign::Positive => RealSign::Negative,
            },
            Classification::Decided(sign) => sign,
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
    match (retained, candidate) {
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
            expression
                .retained
                .square(&system.pair_discriminant)
                .and_then(|retained_squared| {
                    expression
                        .candidate
                        .square(&system.pair_discriminant)
                        .and_then(|candidate_squared| {
                            candidate_squared
                                .multiply(&system.chord_discriminant, &system.pair_discriminant)
                                .and_then(|candidate_term| {
                                    retained_squared.subtract(&candidate_term)
                                })
                        })
                })
        ),
        Ok
    );
    Ok(
        match selected_radial_chord_pair_expression_sign(system, &magnitude, policy)? {
            Classification::Decided(RealSign::Positive) => Classification::Decided(retained),
            Classification::Decided(RealSign::Negative) => Classification::Decided(candidate),
            Classification::Decided(RealSign::Zero) => Classification::Decided(RealSign::Zero),
            Classification::Uncertain(reason) => Classification::Uncertain(reason),
        },
    )
}

/// Sign a trivariate coefficient on the positive source-speed sheet,
/// before selecting either line contact.
fn retained_offset_chord_speed_expression_sign(
    system: &BezierAlgebraicCuspSemicircleRetainedOffsetChordParameterMapSystem2,
    expression: &SquareRootExpression<TrivariatePolynomial>,
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    algebraic_cusp_trivariate_square_root_components_sign(
        &expression.rational,
        &expression.radical,
        &system.speed_squared,
        &system.first_parameter,
        &system.second_parameter,
        &system.cusp_parameter,
        1,
        policy,
    )
}

/// Sign both terms in the positive speed extension before combining them
/// on the requested chord branch. A double contact uses only the retained
/// term. Opposing signs require a squared-magnitude comparison.
fn retained_offset_chord_nested_expression_sign(
    system: &BezierAlgebraicCuspSemicircleRetainedOffsetChordParameterMapSystem2,
    expression: &NestedChordExpression<TrivariatePolynomial>,
    branch: i8,
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    debug_assert!((-1..=1).contains(&branch));
    let retained = decided!(
        retained_offset_chord_speed_expression_sign(system, &expression.retained, policy)?,
        Ok
    );
    if branch == 0 {
        return Ok(Classification::Decided(retained));
    }
    let candidate =
        match retained_offset_chord_speed_expression_sign(system, &expression.candidate, policy)? {
            Classification::Decided(sign) if branch < 0 => product_sign(sign, RealSign::Negative),
            Classification::Decided(sign) => sign,
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
    match (retained, candidate) {
        (RealSign::Zero, sign) | (sign, RealSign::Zero) => {
            return Ok(Classification::Decided(sign));
        }
        (first, second) if first == second => {
            return Ok(Classification::Decided(first));
        }
        _ => {}
    }
    let magnitude = decided!(
        Classification::from(expression.retained.square(&system.speed_squared).and_then(
            |retained_squared| {
                expression
                    .candidate
                    .square(&system.speed_squared)
                    .and_then(|candidate_squared| {
                        candidate_squared
                            .multiply(&system.contact_discriminant, &system.speed_squared)
                            .and_then(|candidate_term| retained_squared.subtract(&candidate_term))
                    })
            }
        )),
        Ok
    );
    Ok(
        match retained_offset_chord_speed_expression_sign(system, &magnitude, policy)? {
            Classification::Decided(RealSign::Positive) => Classification::Decided(retained),
            Classification::Decided(RealSign::Negative) => Classification::Decided(candidate),
            Classification::Decided(RealSign::Zero) => Classification::Decided(RealSign::Zero),
            Classification::Uncertain(reason) => Classification::Uncertain(reason),
        },
    )
}

/// Test endpoint coincidence before refining the determinant of three independently
/// selected point images. Restore the end and query weight signs after clearing the
/// squared start weight. Unavailable determinant evidence can leave the side
/// unsupported.
fn algebraic_point_oriented_line_side_distinct_fields(
    start: &RationalBezierAlgebraicPointPredicate2<'_>,
    end: &RationalBezierAlgebraicPointPredicate2<'_>,
    point: &RationalBezierAlgebraicPointPredicate2<'_>,
    policy: &CurveContext,
) -> CurveResult<Classification<crate::classify::LineSide>> {
    let one = Real::one();
    let zero = Real::zero();
    for endpoint in [start, end] {
        let x = signed_algebraic_point_linear_difference(endpoint, point, &one, &zero, policy)?;
        if x == Classification::Decided(RealSign::Zero)
            && signed_algebraic_point_linear_difference(endpoint, point, &zero, &one, policy)?
                == Classification::Decided(RealSign::Zero)
        {
            return Ok(Classification::Decided(crate::classify::LineSide::On));
        }
    }

    let (start_x, start_y, start_denominator) = start.coordinate_polynomials();
    let (end_x, end_y, end_denominator) = end.coordinate_polynomials();
    let (point_x, point_y, point_denominator) = point.coordinate_polynomials();
    let line_x = bivariate_subtract(
        &bivariate_outer_product(start_denominator, end_x)?,
        &bivariate_outer_product(start_x, end_denominator)?,
    );
    let line_y = bivariate_subtract(
        &bivariate_outer_product(start_denominator, end_y)?,
        &bivariate_outer_product(start_y, end_denominator)?,
    );
    let point_delta_x = bivariate_subtract(
        &bivariate_outer_product(start_denominator, point_x)?,
        &bivariate_outer_product(start_x, point_denominator)?,
    );
    let point_delta_y = bivariate_subtract(
        &bivariate_outer_product(start_denominator, point_y)?,
        &bivariate_outer_product(start_y, point_denominator)?,
    );
    let determinant = decided!(
        Classification::from(TrivariatePolynomial::ab_ac_determinant(
            &line_x,
            &point_delta_y,
            &line_y,
            &point_delta_x
        )),
        Ok
    );
    let denominator_sign = product_sign(end.denominator_sign(), point.denominator_sign());
    Ok(trivariate_parameter_triple_sign_by_refinement(
        &determinant,
        start.retained_parameter(),
        end.retained_parameter(),
        point.retained_parameter(),
        policy,
    )?
    .map(|sign| crate::classify::LineSide::from_real_sign(product_sign(sign, denominator_sign))))
}

/// Orient the query against a directed line through selected images. Use a bivariate
/// determinant when the endpoints share a selected root and the independent three-field
/// path otherwise.
fn algebraic_point_oriented_line_side(
    start: &RationalBezierAlgebraicPointPredicate2<'_>,
    end: &RationalBezierAlgebraicPointPredicate2<'_>,
    point: &RationalBezierAlgebraicPointPredicate2<'_>,
    policy: &CurveContext,
) -> CurveResult<Classification<crate::classify::LineSide>> {
    if start.retained_parameter() != end.retained_parameter() {
        return algebraic_point_oriented_line_side_distinct_fields(start, end, point, policy);
    }
    let (start_x, start_y, start_denominator) = start.coordinate_polynomials();
    let (end_x, end_y, end_denominator) = end.coordinate_polynomials();
    let (point_x, point_y, point_denominator) = point.coordinate_polynomials();

    // Start and end are rational images in one retained selected-root field. Clear
    // that shared field first, leaving one bivariate expression against the
    // independent query field.
    let line_x = polynomial_subtract(
        &polynomial_multiply(end_x, start_denominator),
        &polynomial_multiply(start_x, end_denominator),
    );
    let line_y = polynomial_subtract(
        &polynomial_multiply(end_y, start_denominator),
        &polynomial_multiply(start_y, end_denominator),
    );
    let point_delta_x = bivariate_subtract(
        &bivariate_outer_product(start_denominator, point_x)?,
        &bivariate_outer_product(start_x, point_denominator)?,
    );
    let point_delta_y = bivariate_subtract(
        &bivariate_outer_product(start_denominator, point_y)?,
        &bivariate_outer_product(start_y, point_denominator)?,
    );
    let determinant = bivariate_multiply_first_parameter(&point_delta_y, &line_x)?.difference(
        &bivariate_multiply_first_parameter(&point_delta_x, &line_y)?,
    )?;
    let denominator_sign = product_sign(end.denominator_sign(), point.denominator_sign());
    Ok(
        selected_bivariate_parameter_pair_sign(&determinant, start, point, policy)?.map(|sign| {
            crate::classify::LineSide::from_real_sign(product_sign(sign, denominator_sign))
        }),
    )
}

/// Sign the radial residual for two selected rational images. Clear
/// their common denominator and square it, so reversing either weight
/// sign leaves the physical squared-distance comparison unchanged.
fn algebraic_point_circle_residual_sign(
    center: &RationalBezierAlgebraicPointPredicate2<'_>,
    point: &RationalBezierAlgebraicPointPredicate2<'_>,
    radius_squared: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    let (center_x, center_y, center_denominator) = center.coordinate_polynomials();
    let (point_x, point_y, point_denominator) = point.coordinate_polynomials();
    let delta_x = bivariate_subtract(
        &bivariate_outer_product(center_denominator, point_x)?,
        &bivariate_outer_product(center_x, point_denominator)?,
    );
    let delta_y = bivariate_subtract(
        &bivariate_outer_product(center_denominator, point_y)?,
        &bivariate_outer_product(center_y, point_denominator)?,
    );
    let common_denominator = bivariate_outer_product(center_denominator, point_denominator)?;
    let residual = bivariate_subtract(
        &bivariate_add(
            &bivariate_multiply(&delta_x, &delta_x),
            &bivariate_multiply(&delta_y, &delta_y),
        ),
        &bivariate_scale(
            bivariate_multiply(&common_denominator, &common_denominator),
            radius_squared,
        ),
    );
    // Both affine denominators are squared, so the cleared residual has the
    // physical squared-distance sign regardless of projective orientation.
    selected_bivariate_parameter_pair_sign(&residual, center, point, policy)
}

impl BezierAlgebraicChordParameter2 {
    /// Returns which endpoint of this identical chord the parameter is, if
    /// it is one.
    pub(crate) fn endpoint_of(&self, chord: &BezierAlgebraicChord2) -> Option<bool> {
        match &self.data {
            BezierAlgebraicChordParameterStorage2::Endpoint {
                chord: endpoint_chord,
                at_end,
            } if triomphe::Arc::ptr_eq(&endpoint_chord.data, &chord.data) => Some(*at_end),
            _ => None,
        }
    }

    /// Returns whether this is the named traversal endpoint of `chord` by
    /// retained identity. No coordinate equality or policy-terminal
    /// approximation participates in this topology query.
    pub(crate) fn is_endpoint_of(&self, chord: &BezierAlgebraicChord2, at_start: bool) -> bool {
        matches!(
            &self.data,
            BezierAlgebraicChordParameterStorage2::Endpoint {
                chord: parameter_chord,
                at_end,
            } if triomphe::Arc::ptr_eq(&parameter_chord.data, &chord.data) && *at_end != at_start
        )
    }

    /// Return the finite chord whose traversal or incidence this parameter records.
    pub(crate) fn chord(&self) -> &BezierAlgebraicChord2 {
        match &self.data {
            BezierAlgebraicChordParameterStorage2::Endpoint { chord, .. } => chord,
            BezierAlgebraicChordParameterStorage2::Interior(data) => &data.chord,
        }
    }

    /// Returns true only when the parameter's constructing kernel certified
    /// both strict inequalities against its retained chord endpoints.
    pub(crate) fn has_certified_strict_interior_location(&self) -> bool {
        matches!(
            &self.data,
            BezierAlgebraicChordParameterStorage2::Interior(data)
                if data.certified_strict_interior
        )
    }

    /// Returns true only when this exact parameter was constructed after the
    /// authoritative pair kernel proved strict containment in this identical
    /// finite chord. A shared infinite support is insufficient because a
    /// later split can have narrower bounds.
    pub(crate) fn is_certified_strict_interior_of(&self, chord: &BezierAlgebraicChord2) -> bool {
        matches!(
            &self.data,
            BezierAlgebraicChordParameterStorage2::Interior(data)
                if data.certified_strict_interior && triomphe::Arc::ptr_eq(&data.chord.data, &chord.data)
        )
    }

    /// Recover the injective Cartesian component and its traversal direction.
    fn axis(&self) -> BezierAlgebraicChordParameterAxis2 {
        match &self.data {
            BezierAlgebraicChordParameterStorage2::Endpoint { chord, .. } => {
                chord.data.parameter_axis
            }
            BezierAlgebraicChordParameterStorage2::Interior(data) => data.axis,
        }
    }

    /// Borrow the exact endpoint or selected intersection point without projecting it.
    pub(crate) fn point(&self) -> &CurvePoint2 {
        match &self.data {
            BezierAlgebraicChordParameterStorage2::Endpoint { chord, at_end } => {
                if *at_end {
                    chord.end()
                } else {
                    chord.start()
                }
            }
            BezierAlgebraicChordParameterStorage2::Interior(data) => &data.point,
        }
    }

    /// Replay both the directed chart and the selected image. Even
    /// endpoint and interior certificates depend on their construction.
    fn consume_policy(&self, policy: &CurveContext) -> CurveResult<Classification<()>> {
        decided!(crate::policy::decided_after_work(()), Ok);
        decided!(policy.consume_retained_policy(self.chord().policy()), Ok);
        self.point().validate_image(policy)
    }

    /// Publishes this local chord coordinate as the source parameter of an
    /// exact affine-line parameterization.
    ///
    /// The chord parameter normally retains only point/order evidence: that
    /// is both smaller and stronger for chord topology.  A line-valued
    /// rational or analytic carrier, however, uses the identical normalized
    /// affine coordinate as its source parameter.  Recover that scalar in the
    /// point's existing recursive tower instead of projecting the contact
    /// through a second rational-curve resultant.
    pub(crate) fn exact_line_curve_parameter(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<CurveParameter2>> {
        self.chord().validate_policy(policy)?;
        decided!(self.consume_policy(policy)?, Ok);
        let Some(line) = self.chord().exact_line() else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
        if self.is_endpoint_of(self.chord(), true) {
            return Ok(Classification::Decided(CurveParameter2::from(
                BezierParameter2::Exact(Real::zero()),
            )));
        }
        if self.is_endpoint_of(self.chord(), false) {
            return Ok(Classification::Decided(CurveParameter2::from(
                BezierParameter2::Exact(Real::one()),
            )));
        }
        if let CurvePoint2(CurvePointData2::AlgebraicCuspChord(point)) = self.point() {
            let (map, contact) = point.map_contact();
            if triomphe::Arc::ptr_eq(&map.data.chord.data, &self.chord().data)
                && let Some(system) = map.recursive_quadratic_line_system()
            {
                return Ok(Classification::Decided(
                    CurveParameter2::from_recursive_projective(
                        system.contact(contact.branch)?.parameter.clone(),
                    ),
                ));
            }
        }
        affine_line_parameter_at_incident_point(&line, self.point(), policy)
    }

    /// Order positions in their shared oriented chart. Endpoint and incidence
    /// certificates can decide before comparing the selected coordinate. The
    /// Cartesian fallback requires identical axes and traversal directions.
    /// An exhausted scope blocks even a stored endpoint proof. Only a
    /// non-resource decline permits another incidence or coordinate test.
    pub(crate) fn cmp_by_refinement(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<std::cmp::Ordering>> {
        use crate::policy::{classification_after_work, optional_predicate};
        decided!(self.consume_policy(policy)?, Ok);
        decided!(other.consume_policy(policy)?, Ok);
        if let (
            BezierAlgebraicChordParameterStorage2::Endpoint {
                chord: first,
                at_end: first_at_end,
            },
            BezierAlgebraicChordParameterStorage2::Endpoint {
                chord: second,
                at_end: second_at_end,
            },
        ) = (&self.data, &other.data)
            && triomphe::Arc::ptr_eq(&first.data, &second.data)
        {
            return Ok(Classification::Decided(first_at_end.cmp(second_at_end)));
        }
        let certified_interior_to_endpoint =
            |interior: &Self, endpoint: &Self| -> Option<std::cmp::Ordering> {
                let chord = endpoint.chord();
                if !interior.is_certified_strict_interior_of(chord) {
                    return None;
                }
                if endpoint.is_endpoint_of(chord, true) {
                    Some(std::cmp::Ordering::Greater)
                } else if endpoint.is_endpoint_of(chord, false) {
                    Some(std::cmp::Ordering::Less)
                } else {
                    None
                }
            };
        if let Some(order) = certified_interior_to_endpoint(self, other) {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "algebraic-chord-parameter-order",
                "authored-strict-interior",
            );
            return Ok(Classification::Decided(order));
        }
        if let Some(order) = certified_interior_to_endpoint(other, self) {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "algebraic-chord-parameter-order",
                "authored-strict-interior",
            );
            return Ok(Classification::Decided(order.reverse()));
        }
        {
            if let (
                CurvePoint2(CurvePointData2::AlgebraicCuspChord(first)),
                CurvePoint2(CurvePointData2::AlgebraicCuspChord(second)),
            ) = (self.point(), other.point())
                && decided!(optional_predicate(first.same_point(second, policy)), Ok) == Some(true)
            {
                return Ok(Classification::Decided(std::cmp::Ordering::Equal));
            }
            if let CurvePoint2(CurvePointData2::AlgebraicChordPair(point)) = self.point() {
                return point
                    .cmp_on_chord_to_evidence(self.chord(), other.point(), policy)
                    .map(classification_after_work);
            }
            if let CurvePoint2(CurvePointData2::AlgebraicChordPair(point)) = other.point() {
                return Ok(classification_after_work(
                    point
                        .cmp_on_chord_to_evidence(other.chord(), self.point(), policy)?
                        .map(std::cmp::Ordering::reverse),
                ));
            }
            if let CurvePoint2(CurvePointData2::AlgebraicCuspChord(point)) = self.point() {
                return point
                    .cmp_on_chord_to_parameter(self.chord(), other, policy)
                    .map(classification_after_work);
            }
            if let CurvePoint2(CurvePointData2::AlgebraicCuspChord(point)) = other.point() {
                return Ok(classification_after_work(
                    point
                        .cmp_on_chord_to_parameter(other.chord(), self, policy)?
                        .map(std::cmp::Ordering::reverse),
                ));
            }
            if matches!(
                (self.point(), other.point()),
                (
                    CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(_)),
                    CurvePoint2(CurvePointData2::AlgebraicChordParallel(_)),
                ) | (
                    CurvePoint2(CurvePointData2::AlgebraicChordParallel(_)),
                    CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(_)),
                )
            ) && decided!(
                optional_predicate(
                    policy.strict_predicate_pass(|| self.point().same_point(other.point(), policy))
                ),
                Ok
            ) == Some(true)
            {
                // The concentric-circle and accumulated chord-normal
                // constructions can name the same endpoint without sharing a
                // coordinate field. Consume that exact identity before the
                // monotone-axis comparison, whose independent boxes cannot
                // prove equality under STRICT.
                return Ok(Classification::Decided(std::cmp::Ordering::Equal));
            }
        }
        let axis = self.axis();
        if axis != other.axis() {
            return Err(CurveError::Topology(
                "cannot compare parameters from distinct algebraic-chord domains".into(),
            ));
        }
        let order =
            algebraic_chord_point_coordinate_order(self.point(), other.point(), axis.axis, policy)?;
        Ok(if axis.coordinate_increases {
            order
        } else {
            order.map(std::cmp::Ordering::reverse)
        })
    }
}

/// Evaluate a rational contact with caller-proved finite domain.
/// An algebraic root may keep its original map when coordinate
/// projection declines. A boundary or resource refusal stops replay.
fn rational_point_evidence_at_parameter(
    source: &RationalBezier2,
    parameter: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<CurvePoint2>> {
    decided!(crate::policy::decided_after_work(()), Ok);
    match crate::policy::classification_after_work(exact_contact_point_evidence(
        source, parameter, policy,
    )?) {
        Classification::Decided(point) => Ok(Classification::Decided(point)),
        Classification::Uncertain(reason)
            if reason == UncertaintyReason::Boundary || reason.is_resource_failure() =>
        {
            Ok(Classification::Uncertain(reason))
        }
        Classification::Uncertain(reason) => match parameter {
            BezierParameter2::Algebraic(parameter) => {
                Ok(Classification::Decided(CurvePoint2::from(
                    // These contact callers own a finite source-domain proof.
                    // Coordinate projection may be unavailable, but a certified
                    // zero denominator above must never be replaced by this source.
                    RationalBezierAlgebraicPointImage2::from_parametric_source(
                        source.clone(),
                        parameter.clone(),
                        policy,
                    )?,
                )))
            }
            BezierParameter2::Exact(_) => Ok(Classification::Uncertain(reason)),
        },
    }
}

/// Evaluate scalar contacts directly. Other fields keep the source
/// and selected parameter together in a zero-distance analytic image.
fn contact_point_evidence_at_region_parameter(
    source: &RationalBezier2,
    parameter: &CurveParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<CurvePoint2>> {
    if let Some(parameter) = parameter.as_bezier_parameter() {
        return rational_point_evidence_at_parameter(source, parameter, policy);
    }
    if let Some(value) = parameter.scalar() {
        return rational_point_evidence_at_parameter(
            source,
            &BezierParameter2::Exact(value.clone()),
            policy,
        );
    }
    rational_point_evidence_at_region_parameter(source, parameter, policy)
}

/// Keep an algebraic root in its own image. For other parameters
/// retain the zero-distance analytic parallel to preserve source
/// relations. An unavailable native chart leaves the point uncertain.
fn rational_point_evidence_at_region_parameter(
    source: &RationalBezier2,
    parameter: &CurveParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<CurvePoint2>> {
    decided!(crate::policy::decided_after_work(()), Ok);
    if let Some(parameter @ BezierParameter2::Algebraic(_)) = parameter.as_bezier_parameter() {
        return rational_point_evidence_at_parameter(source, parameter, policy);
    }
    // Even a represented parameter may be irrational. Keep the source map
    // until a predicate has compared its coefficients with the other point;
    // eager coordinate evaluation can hide exact cancellations with opaque
    // Real coefficients in the rationalized parallel component.
    let parallel = source.parallel_left(Real::zero())?;
    Ok(
        BezierAnalyticParallelPoint2::new_with_region_parameter_and_tangent_distance(
            parallel,
            parameter,
            Real::zero(),
            policy,
        )
        .map(CurvePoint2::from)
        .map(Classification::Decided)
        .unwrap_or(Classification::Uncertain(UncertaintyReason::Unsupported)),
    )
}

/// Sort a collinear partition by exact source order and combine
/// duplicate cuts, keeping their endpoint evidence. Conflicting
/// endpoint identities are a topology error. An unresolved comparison
/// or a work refusal blocks publication.
fn sort_and_dedup_collinear_partition_boundaries(
    mut boundaries: Vec<BezierAlgebraicChordRationalPartitionBoundary2>,
    policy: &CurveContext,
) -> CurveResult<Classification<Vec<BezierAlgebraicChordRationalPartitionBoundary2>>> {
    decided!(crate::policy::decided_after_work(()), Ok);
    for index in 1..boundaries.len() {
        let mut cursor = index;
        while cursor > 0 {
            match boundaries[cursor]
                .source_parameter
                .cmp_by_refinement(&boundaries[cursor - 1].source_parameter, policy)?
            {
                Classification::Decided(std::cmp::Ordering::Less) => {
                    boundaries.swap(cursor, cursor - 1);
                    cursor -= 1;
                }
                Classification::Decided(_) => break,
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
    }
    let mut unique: Vec<BezierAlgebraicChordRationalPartitionBoundary2> =
        Vec::with_capacity(boundaries.len());
    for boundary in boundaries {
        let Some(previous) = unique.last() else {
            unique.push(boundary);
            continue;
        };
        match boundary
            .source_parameter
            .cmp_by_refinement(&previous.source_parameter, policy)?
        {
            Classification::Decided(std::cmp::Ordering::Equal) => {
                let retained_endpoint = previous.chord_endpoint_at_end;
                match (retained_endpoint, boundary.chord_endpoint_at_end) {
                    (Some(first), Some(second)) if first != second => {
                        return Err(CurveError::Topology(
                            "one source parameter represented both endpoints of a nondegenerate chord"
                                .into(),
                        ));
                    }
                    (None, Some(_)) => {
                        unique
                            .last_mut()
                            .expect("the retained duplicate boundary exists")
                            .chord_endpoint_at_end = boundary.chord_endpoint_at_end;
                    }
                    _ => {}
                }
            }
            Classification::Decided(std::cmp::Ordering::Greater) => unique.push(boundary),
            Classification::Decided(std::cmp::Ordering::Less) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Ordering));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
    Ok(crate::policy::decided_after_work(unique))
}

impl BezierAlgebraicChordRationalContact2 {
    /// Borrow the chord chart at this isolated hit.
    pub(crate) fn chord_parameter(&self) -> &BezierAlgebraicChordParameter2 {
        &self.chord_parameter
    }

    /// Borrow the rational source cut without converting its root.
    pub(crate) fn other_parameter(&self) -> &CurveParameter2 {
        &self.other_parameter
    }

    /// Borrow the common image used to split either operand.
    pub(crate) fn point(&self) -> &CurvePoint2 {
        &self.point
    }

    /// Return the crossing sign with the chord traversal first.
    pub(crate) const fn tangent_cross_sign(&self) -> RealSign {
        self.tangent_cross_sign
    }
}

impl BezierAlgebraicChordParallelContact2 {
    /// Borrow the position in the chord chart.
    pub(crate) fn chord_parameter(&self) -> &BezierAlgebraicChordParameter2 {
        &self.chord_parameter
    }

    /// Borrow the offset's retained source parameter.
    pub(crate) fn parallel_parameter(&self) -> &CurveParameter2 {
        &self.parallel_parameter
    }

    /// Borrow the selected parallel image on the chord.
    pub(crate) fn point(&self) -> &CurvePoint2 {
        &self.point
    }

    /// Return the oriented crossing sign after offset direction correction.
    pub(crate) const fn tangent_cross_sign(&self) -> RealSign {
        self.tangent_cross_sign
    }

    /// Return the sign distinguishing acute, right and obtuse tangent angles.
    pub(crate) const fn tangent_dot_sign(&self) -> RealSign {
        self.tangent_dot_sign
    }
}

impl BezierAlgebraicChordRetainedParallelContact2 {
    /// Borrow the chord position of the monotone crossing.
    pub(crate) fn chord_parameter(&self) -> &BezierAlgebraicChordParameter2 {
        &self.chord_parameter
    }

    /// Borrow its uniquely selected parallel parameter.
    pub(crate) fn parallel_parameter(&self) -> &CurveParameter2 {
        &self.parallel_parameter
    }

    /// Borrow the incident point without expanding its recursive field.
    pub(crate) fn point(&self) -> &CurvePoint2 {
        &self.point
    }

    /// Return the chord-first orientation of the selected crossing.
    pub(crate) const fn tangent_cross_sign(&self) -> RealSign {
        self.tangent_cross_sign
    }
}

impl BezierAlgebraicChordPairContact2 {
    /// Borrow the contact parameter on the first finite chord.
    pub(crate) fn first_parameter(&self) -> &BezierAlgebraicChordParameter2 {
        &self.first_parameter
    }

    /// Borrow the contact parameter on the second finite chord.
    pub(crate) fn second_parameter(&self) -> &BezierAlgebraicChordParameter2 {
        &self.second_parameter
    }

    /// Borrow the common point evidence used by both traversals.
    pub(crate) fn point(&self) -> &CurvePoint2 {
        &self.point
    }

    /// Return the signed crossing orientation in operand order.
    pub(crate) const fn tangent_cross_sign(&self) -> RealSign {
        self.tangent_cross_sign
    }
}

impl BezierAlgebraicChordPairOverlap2 {
    /// Borrow the two overlap parameters in forward order on the first chord.
    pub(crate) fn first_range(&self) -> [&BezierAlgebraicChordParameter2; 2] {
        [&self.first_range[0], &self.first_range[1]]
    }

    /// Borrow the corresponding second-chord parameters in the same geometric order.
    pub(crate) fn second_range(&self) -> [&BezierAlgebraicChordParameter2; 2] {
        [&self.second_range[0], &self.second_range[1]]
    }

    /// Report whether the second traversal runs forward between those two boundaries.
    pub(crate) const fn orientation(&self) -> CurveOverlapOrientation2 {
        self.orientation
    }
}

impl BezierAlgebraicChordRationalOverlap2 {
    /// The caller has certified a finite monotone rational branch on this chord.
    /// Both ranges must retain corresponding endpoints, in the same order.
    pub(crate) fn from_certified_ranges(
        chord: BezierAlgebraicChord2,
        source: RationalBezier2,
        chord_range: [BezierAlgebraicChordParameter2; 2],
        source_range: CurveParameterRange2,
        orientation: CurveOverlapOrientation2,
    ) -> Self {
        Self {
            chord,
            source,
            chord_range,
            source_range,
            orientation,
        }
    }

    /// Clips either operand through the original monotone correspondence.
    pub(crate) fn clipped_ranges(
        &self,
        chord_range: &CurveParameterRange2,
        source_range: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<(CurveParameterRange2, CurveParameterRange2)>>> {
        let original_chord = CurveParameterRange2::new_validated(
            CurveParameter2::from_algebraic_chord(self.chord_range[0].clone()),
            CurveParameter2::from_algebraic_chord(self.chord_range[1].clone()),
        );
        crate::bezier_split::clip_corresponding_parameter_ranges(
            &original_chord,
            &self.source_range,
            chord_range,
            source_range,
            policy,
            |parameter| {
                self.source_parameter_at_chord_parameter(
                    parameter
                        .as_algebraic_chord()
                        .ok_or(CurveError::InvalidCurveParameter)?,
                    policy,
                )
            },
            |parameter| {
                Ok(self
                    .chord_parameter_at_source_parameter(parameter, policy)?
                    .map(|parameter| parameter.map(CurveParameter2::from_algebraic_chord)))
            },
        )
    }

    /// Map a chord cut onto this monotone rational branch. Reuse paired
    /// boundaries or an incident source parameter before solving on the
    /// restricted interval. Cuts outside the overlap yield no parameter.
    pub(crate) fn source_parameter_at_chord_parameter(
        &self,
        parameter: &BezierAlgebraicChordParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<CurveParameter2>>> {
        let mut orders = [std::cmp::Ordering::Equal; 2];
        for (index, (chord, source)) in [
            (&self.chord_range[0], self.source_range.start()),
            (&self.chord_range[1], self.source_range.end()),
        ]
        .into_iter()
        .enumerate()
        {
            match parameter.cmp_by_refinement(chord, policy)? {
                Classification::Decided(std::cmp::Ordering::Equal) => {
                    return Ok(Classification::Decided(Some(source.clone())));
                }
                Classification::Decided(order) => orders[index] = order,
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
        }
        if orders[0] == orders[1] {
            return Ok(Classification::Decided(None));
        }
        let domain = CurveParameterDomain2::new(&self.source_range, None);
        if let CurvePoint2(CurvePointData2::AnalyticParallel(point)) = parameter.point()
            && let BezierParallelSource2::Rational(source) = point.data.parallel.source()
            && source == &self.source
            && [
                point.data.parallel.distance(),
                &point.data.tangent_distance,
                &point.data.translation_x,
                &point.data.translation_y,
            ]
            .into_iter()
            .all(|value| value == &Real::zero())
        {
            let retained = match &point.data.parameter {
                BezierAnalyticParallelPointParameter2::Bezier(parameter) => {
                    CurveParameter2::from(parameter.clone())
                }
                BezierAnalyticParallelPointParameter2::SelectedFiber(parameter) => {
                    CurveParameter2::from_selected_fiber(parameter.clone())
                }
                BezierAnalyticParallelPointParameter2::RecursiveProjective(parameter) => {
                    CurveParameter2::from_recursive_projective(parameter.clone())
                }
            };
            match domain.contains_finite_parameter(&retained, policy)? {
                Classification::Decided(true) => {
                    return Ok(Classification::Decided(Some(retained)));
                }
                Classification::Decided(false) => {}
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
        }
        if let Some(parameters) = decided!(
            crate::policy::optional_predicate(
                self.chord.collinear_source_parameters_at_chord_endpoint(
                    &self.source,
                    parameter.point(),
                    &self.source_range,
                    policy,
                )?
            ),
            Ok
        ) {
            for candidate in parameters {
                match domain.contains_finite_parameter(&candidate, policy)? {
                    Classification::Decided(true) => {
                        return Ok(Classification::Decided(Some(candidate)));
                    }
                    Classification::Decided(false) => {}
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
        }
        let [low, high] = decided!(self.source_range.ordered_endpoints(policy)?, Ok);
        let source_order = if self.chord.data.parameter_axis.coordinate_increases
            == (self.orientation == CurveOverlapOrientation2::Same)
        {
            std::cmp::Ordering::Less
        } else {
            std::cmp::Ordering::Greater
        };
        self.chord
            .collinear_monotone_source_parameter_at_chord_endpoint(
                &self.source,
                parameter.point(),
                &[low.clone(), high.clone()],
                source_order,
                policy,
            )
    }

    /// Borrow the two cuts in forward chord order.
    pub(crate) fn chord_range(&self) -> [&BezierAlgebraicChordParameter2; 2] {
        [&self.chord_range[0], &self.chord_range[1]]
    }

    /// Borrow their matching source interval in the same geometric order.
    pub(crate) const fn source_range(&self) -> &CurveParameterRange2 {
        &self.source_range
    }

    /// Report how increasing source parameters traverse the chord.
    pub(crate) const fn orientation(&self) -> CurveOverlapOrientation2 {
        self.orientation
    }

    /// Map a rational cut back to the chord after admitting the paired
    /// boundaries. Outside cuts yield no image. Strictly intervening
    /// parameters inherit the overlap's finite interior proof.
    pub(crate) fn chord_parameter_at_source_parameter(
        &self,
        parameter: &CurveParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<BezierAlgebraicChordParameter2>>> {
        decided!(crate::policy::decided_after_work(()), Ok);
        decided!(policy.consume_retained_policy(self.chord.policy()), Ok);
        for boundary in &self.chord_range {
            decided!(boundary.consume_policy(policy)?, Ok);
        }
        let mut orders = [std::cmp::Ordering::Equal; 2];
        for (index, (source_boundary, chord_boundary)) in [
            (self.source_range.start(), &self.chord_range[0]),
            (self.source_range.end(), &self.chord_range[1]),
        ]
        .into_iter()
        .enumerate()
        {
            match parameter.cmp_by_refinement(source_boundary, policy)? {
                Classification::Decided(std::cmp::Ordering::Equal) => {
                    return Ok(Classification::Decided(Some(chord_boundary.clone())));
                }
                Classification::Decided(order) => orders[index] = order,
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
        if orders[0] == orders[1] {
            return Ok(Classification::Decided(None));
        }
        let point = decided!(
            rational_point_evidence_at_region_parameter(&self.source, parameter, policy)?,
            Ok
        );
        // The retained monotone correspondence proves that every source
        // parameter strictly between these paired boundaries lies in the
        // finite chord's interior. Reuse that proof instead of reconstructing
        // independent Cartesian fields to rediscover finite membership.
        self.chord.validate_policy(policy)?;
        Ok(Classification::Decided(Some(
            self.chord.parameter_at_certified_interior_point(point)?,
        )))
    }
}

/// Pick the first Cartesian component with a strictly signed line
/// delta. Neither axis may be usable within the current proof scope.
fn incident_line_axis(line: &LineSeg2, policy: &CurveContext) -> Option<(Axis2, RealSign)> {
    let (dx, dy) = line.delta();
    [(Axis2::X, dx), (Axis2::Y, dy)]
        .into_iter()
        .find_map(
            |(axis, delta)| match real_sign(&delta, &policy.strict_counterpart()) {
                Some(direction @ (RealSign::Positive | RealSign::Negative)) => {
                    Some((axis, direction))
                }
                _ => None,
            },
        )
}

/// Recover the affine coordinate of a point already proved incident
/// on a nondegenerate line. Prefer direct scalar arithmetic or the
/// point's own field. The parameter may be exterior. A failed axis
/// sign or unavailable field can leave the result uncertain.
pub(crate) fn affine_line_parameter_at_incident_point(
    line: &LineSeg2,
    point: &CurvePoint2,
    policy: &CurveContext,
) -> CurveResult<Classification<CurveParameter2>> {
    decided!(crate::policy::decided_after_work(()), Ok);
    decided!(point.validate_image(policy)?, Ok);
    let Some((axis, direction)) = incident_line_axis(line, policy) else {
        return Ok(Classification::Uncertain(UncertaintyReason::RealSign));
    };
    if let CurvePoint2(CurvePointData2::Exact(point)) = point {
        let (coordinate, start, delta) = match axis {
            Axis2::X => (
                point.x(),
                line.start().x(),
                line.end().x() - line.start().x(),
            ),
            Axis2::Y => (
                point.y(),
                line.start().y(),
                line.end().y() - line.start().y(),
            ),
        };
        return Ok(Classification::Decided(CurveParameter2::from(
            BezierParameter2::Exact(((coordinate - start) / delta)?),
        )));
    }
    if matches!(point.0, CurvePointData2::Algebraic(_)) {
        // Rational coordinate images and their replayed expressions must
        // extract the same affine parameter from their shared source root.
        // Strict construction and replay therefore use that canonical form.
        // Under an approximate policy, later sign decisions on the source
        // root can settle at the 512-bit terminal although the recursive
        // projective form decides them exactly, so prefer that form there.
        if *policy != CurveContext::STRICT
            && let Some(recursive) = decided!(
                crate::policy::optional_predicate(recursive_line_parameter_at_incident_point(
                    line, point, axis, direction, policy
                )?),
                Ok
            )
        {
            return Ok(Classification::Decided(recursive));
        }
        let (start, delta) = match axis {
            Axis2::X => (line.start().x(), line.end().x() - line.start().x()),
            Axis2::Y => (line.start().y(), line.end().y() - line.start().y()),
        };
        let scale = (Real::one() / delta)?;
        let offset = -start * &scale;
        let (a, b) = match axis {
            Axis2::X => (scale, Real::zero()),
            Axis2::Y => (Real::zero(), scale),
        };
        // Try the source root under strict predicates only, so this form
        // never consumes approximate evidence; otherwise use the recursive
        // projective parameter below.
        if let Some(parameter) = decided!(
            crate::policy::optional_predicate(point_affine_form_parameter(
                point,
                &[a, b, offset],
                &policy.strict_counterpart()
            )?),
            Ok
        ) {
            return Ok(Classification::Decided(parameter));
        }
    }
    let recursive =
        recursive_line_parameter_at_incident_point(line, point, axis, direction, policy)?;
    if matches!(recursive, Classification::Uncertain(reason) if !reason.is_resource_failure())
        && point_retains_joint_field(point)
    {
        let (start, delta) = match axis {
            Axis2::X => (line.start().x(), line.end().x() - line.start().x()),
            Axis2::Y => (line.start().y(), line.end().y() - line.start().y()),
        };
        let scale = (Real::one() / delta)?;
        let offset = -start * &scale;
        let form = match axis {
            Axis2::X => [scale, Real::zero(), offset],
            Axis2::Y => [Real::zero(), scale, offset],
        };
        let selected = point_affine_form_parameter(point, &form, policy)?;
        if !matches!(
            selected,
            Classification::Uncertain(UncertaintyReason::Unsupported)
        ) {
            return Ok(selected);
        }
    }
    Ok(recursive)
}

/// The recursive projective form of an incident point's affine line
/// parameter, independent of any retained source root.
#[cfg(test)]
pub(crate) fn recursive_affine_line_parameter_at_incident_point(
    line: &LineSeg2,
    point: &CurvePoint2,
    policy: &CurveContext,
) -> CurveResult<Classification<CurveParameter2>> {
    let Some((axis, direction)) = incident_line_axis(line, policy) else {
        return Ok(Classification::Uncertain(UncertaintyReason::RealSign));
    };
    recursive_line_parameter_at_incident_point(line, point, axis, direction, policy)
}

/// Normalize the selected coordinate difference by the directed line
/// delta in a common projective field. Keep the denominator positive
/// and attach the original affine identity for later equality tests.
fn recursive_line_parameter_at_incident_point(
    line: &LineSeg2,
    point: &CurvePoint2,
    axis: Axis2,
    direction: RealSign,
    policy: &CurveContext,
) -> CurveResult<Classification<CurveParameter2>> {
    let original_point = point.clone();
    let points = match recursive_projective_evidence_points(&[point], policy)? {
        Classification::Decided(Some(points)) => points,
        Classification::Decided(None) => {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        }
        Classification::Uncertain(reason) => {
            return Ok(Classification::Uncertain(reason));
        }
    };
    let point = match positive_recursive_projective_point(
        points
            .into_iter()
            .next()
            .expect("one affine parameter imports one projective point"),
    )? {
        Classification::Decided(point) => point,
        Classification::Uncertain(reason) => {
            return Ok(Classification::Uncertain(reason));
        }
    };
    let (coordinate, start, delta) = match axis {
        Axis2::X => (
            &point.x,
            line.start().x(),
            line.end().x() - line.start().x(),
        ),
        Axis2::Y => (
            &point.y,
            line.start().y(),
            line.end().y() - line.start().y(),
        ),
    };
    let mut numerator = decided!(
        Classification::from(coordinate.subtract(&decided!(
            Classification::from(point.denominator.scale(start)),
            Ok
        ))),
        Ok
    );
    let mut denominator = decided!(Classification::from(point.denominator.scale(&delta)), Ok);
    if direction == RealSign::Negative {
        let negative = Real::from(-1_i8);
        let reversed_numerator = decided!(Classification::from(numerator.scale(&negative)), Ok);
        let reversed_denominator = decided!(Classification::from(denominator.scale(&negative)), Ok);
        numerator = reversed_numerator;
        denominator = reversed_denominator;
    }
    let parameter = decided!(
        BezierRecursiveProjectiveParameter2::new(
            RecursiveQuadraticProjectiveScalar {
                numerator,
                denominator,
            },
            policy,
        )?,
        Ok
    );
    let scale = (Real::one() / &delta)
        .expect("the selected affine coordinate has certified nonzero direction");
    let offset = -start * &scale;
    let (a, b) = match axis {
        Axis2::X => (scale, Real::zero()),
        Axis2::Y => (Real::zero(), scale),
    };
    Ok(Classification::Decided(
        CurveParameter2::from_recursive_projective(
            parameter.with_affine_form_identity(original_point.affine_form(a, b, offset))?,
        ),
    ))
}

/// Select a monotone component for two distinct endpoints. Rounded
/// midpoints schedule the axes only. Strict box separation or a
/// coordinate comparison must establish traversal. Return uncertainty
/// when neither component supplies an order. A work or storage refusal
/// stops axis selection even in the initial scheduling pass.
fn algebraic_chord_parameter_axis(
    start: &CurvePoint2,
    end: &CurvePoint2,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierAlgebraicChordParameterAxis2>> {
    let mut uncertainty = None;
    let mut axes = [Axis2::X, Axis2::Y];
    let bounds = |steps| {
        crate::policy::optional_predicate(
            algebraic_chord_endpoint_bounds_refined(start, steps, policy)
                .zip(algebraic_chord_endpoint_bounds_refined(end, steps, policy)),
        )
    };
    if let Some((start, end)) = decided!(bounds(0), Ok) {
        let midpoint = |bounds: &Aabb2, axis| {
            let (lower, upper) = match axis {
                Axis2::X => (bounds.min().x(), bounds.max().x()),
                Axis2::Y => (bounds.min().y(), bounds.max().y()),
            };
            Some((lower.to_f64_lossy()? + upper.to_f64_lossy()?) * 0.5)
        };
        let separation = |axis| Some((midpoint(&end, axis)? - midpoint(&start, axis)?).abs());
        if matches!(
            (separation(Axis2::X), separation(Axis2::Y)),
            (Some(x), Some(y)) if y > x
        ) {
            // This is scheduling only. The chosen coordinate still has to
            // pass the exact order predicate below; no approximate value is
            // retained by the chord.
            axes.swap(0, 1);
        }
    }
    // Search every coordinate for a strict interval separation before asking
    // either coordinate to prove equality. A nonzero multi-field vector may
    // have one exactly equal component; solving that component first can build
    // a large compositum even though the other component is already separated
    // in the two carriers' native interval fields.
    for refinement_steps in [0, 2, 4, 8, 16, 32, 64] {
        let Some((start_bounds, end_bounds)) = decided!(bounds(refinement_steps), Ok) else {
            continue;
        };
        for axis in axes {
            let Some(order @ (std::cmp::Ordering::Less | std::cmp::Ordering::Greater)) =
                algebraic_chord_bounds_axis_order(&start_bounds, &end_bounds, axis)
            else {
                continue;
            };
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "algebraic-chord-parameter-axis",
                "cross-axis-interval-separated",
            );
            return Ok(Classification::Decided(
                BezierAlgebraicChordParameterAxis2 {
                    axis,
                    coordinate_increases: order == std::cmp::Ordering::Less,
                },
            ));
        }
    }
    for axis in axes {
        match algebraic_chord_point_coordinate_order(start, end, axis, policy)? {
            Classification::Decided(std::cmp::Ordering::Less) => {
                return Ok(Classification::Decided(
                    BezierAlgebraicChordParameterAxis2 {
                        axis,
                        coordinate_increases: true,
                    },
                ));
            }
            Classification::Decided(std::cmp::Ordering::Greater) => {
                return Ok(Classification::Decided(
                    BezierAlgebraicChordParameterAxis2 {
                        axis,
                        coordinate_increases: false,
                    },
                ));
            }
            Classification::Decided(std::cmp::Ordering::Equal) => {}
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                return Ok(Classification::Uncertain(reason));
            }
            Classification::Uncertain(reason) => {
                uncertainty.get_or_insert(reason);
            }
        }
    }
    Ok(uncertainty.map_or(
        Classification::Uncertain(UncertaintyReason::Boundary),
        Classification::Uncertain,
    ))
}

/// Order a Cartesian component of two retained points. A denied work scope
/// takes precedence over identity or a later successful coordinate proof.
/// Keep invalid image and policy errors distinct from undecided predicates.
pub(crate) fn algebraic_chord_point_coordinate_order(
    first: &CurvePoint2,
    second: &CurvePoint2,
    axis: Axis2,
    policy: &CurveContext,
) -> CurveResult<Classification<std::cmp::Ordering>> {
    decided!(crate::policy::decided_after_work(()), Ok);
    compare_admitted_point_coordinates(first, second, axis, policy)
        .map(crate::policy::classification_after_work)
}

/// Validate both images and try the shared field, source chart and
/// family-specific coordinate predicates in cost order. A resource
/// refusal ends the search, even when a cheaper proof was optional.
fn compare_admitted_point_coordinates(
    first: &CurvePoint2,
    second: &CurvePoint2,
    axis: Axis2,
    policy: &CurveContext,
) -> CurveResult<Classification<std::cmp::Ordering>> {
    use crate::policy::{optional_predicate, optional_specialization};
    for point in [first, second] {
        if let Classification::Uncertain(reason) = point.validate_image(policy)? {
            return Ok(Classification::Uncertain(reason));
        }
    }
    if first.shares_storage(second) {
        return Ok(Classification::Decided(std::cmp::Ordering::Equal));
    }
    let joint_point_field = |point: &CurvePoint2| match &point.0 {
        // Field alignment compares the unmapped sources themselves. They
        // already own both selected scalar coordinates; do not recursively
        // ask for common-source alignment again at that base case.
        CurvePointData2::Polynomial(point) => point.has_rational_maps(),
        CurvePointData2::RationalImage(_) => true,
        // Pull wrappers back only when they retain a joint point field.
        // Native selected-circle contacts have their own cheaper predicates;
        // a lazy endpoint wrapper alone is not a reason to merge their fields.
        CurvePointData2::Similarity(_) | CurvePointData2::Endpoint(_) => {
            point_retains_joint_field(point)
        }
        _ => false,
    };
    if joint_point_field(first) || joint_point_field(second) {
        // Coordinate order is a cardinal linear query in the existing field.
        // Reuse that relation before projecting either coordinate into a new
        // selected scalar, including during native chord-range replay.
        let (a, b) = match axis {
            Axis2::X => (Real::one(), Real::zero()),
            Axis2::Y => (Real::zero(), Real::one()),
        };
        if let Some(order) = decided!(
            optional_predicate(common_point_linear_order(first, second, &a, &b, policy)?),
            Ok
        ) {
            return Ok(Classification::Decided(order));
        }
    }
    for (candidate, other, reverse) in [(first, second, false), (second, first, true)] {
        if let CurvePointData2::Similarity(image) = &candidate.0
            && matches!(image.data.source.0, CurvePointData2::Polynomial(_))
            && let Some(other) = other.coordinates()
        {
            // Pull the coordinate through the image into the original joint
            // field. An equal image need not have a singleton coordinate box.
            let (a, b, value) = match axis {
                Axis2::X => (Real::one(), Real::zero(), other.x()),
                Axis2::Y => (Real::zero(), Real::one(), other.y()),
            };
            return point_affine_form_order_to_real(candidate, &a, &b, value, policy)
                .map(|order| order.map(|order| if reverse { order.reverse() } else { order }));
        }
        if let CurvePointData2::Similarity(image) = &candidate.0
            && matches!(image.data.source.0, CurvePointData2::Polynomial(_))
        {
            // A mapped polynomial coordinate still belongs to its retained
            // base/fiber field. Its counterpart may be an ordinary rational
            // image of that same base root, so compare the selected scalar
            // charts before unrelated coordinate enclosures or elimination.
            let form = match axis {
                Axis2::X => [Real::one(), Real::zero(), Real::zero()],
                Axis2::Y => [Real::zero(), Real::one(), Real::zero()],
            };
            let first = decided!(
                optional_predicate(point_affine_form_parameter(candidate, &form, policy)?),
                Ok
            );
            let second = decided!(
                optional_predicate(point_affine_form_parameter(other, &form, policy)?),
                Ok
            );
            if let (Some(first), Some(second)) = (first, second)
                && let Some(order) = decided!(
                    optional_predicate(first.cmp_by_refinement(&second, policy)?),
                    Ok
                )
            {
                return Ok(Classification::Decided(if reverse {
                    order.reverse()
                } else {
                    order
                }));
            }
        }
    }
    for (candidate, other, reverse) in [(first, second, false), (second, first, true)] {
        if let CurvePointData2::Polynomial(point) = &candidate.0 {
            let (a, b) = match axis {
                Axis2::X => (Real::one(), Real::zero()),
                Axis2::Y => (Real::zero(), Real::one()),
            };
            let other = decided!(
                point_affine_form_parameter(other, &[a, b, Real::zero()], policy)?,
                Ok
            );
            let coordinate = decided!(point.coordinate_parameter(axis, policy)?, Ok);
            return coordinate
                .cmp_by_refinement(&other, policy)
                .map(|order| order.map(|order| if reverse { order.reverse() } else { order }));
        }
    }
    // A cardinal support already owns one coordinate of its intersection.
    // Reuse that endpoint for every point family before refining or promoting
    // the intersection's independent Cartesian coordinates.
    for (candidate, other, reverse) in [(first, second, false), (second, first, true)] {
        if let CurvePoint2(CurvePointData2::AlgebraicChordPair(candidate)) = candidate
            && let Some(support) = decided!(
                optional_predicate(candidate.constant_axis_support_point(axis, policy)?),
                Ok
            )
            && let Some(order) = decided!(
                optional_predicate(algebraic_chord_point_coordinate_order(
                    support, other, axis, policy
                )?),
                Ok
            )
        {
            return Ok(Classification::Decided(if reverse {
                order.reverse()
            } else {
                order
            }));
        }
    }
    if let (
        CurvePoint2(CurvePointData2::AnalyticParallel(first)),
        CurvePoint2(CurvePointData2::AnalyticParallel(second)),
    ) = (first, second)
        && let Some(order) = first.same_zero_distance_source_axis_order(second, axis, policy)?
    {
        return Ok(order);
    }
    if let (
        CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(derived)),
        CurvePoint2(CurvePointData2::AlgebraicChordParallel(parallel)),
    ) = (first, second)
        && let Some(order) =
            derived.selected_chord_normal_parallel_axis_order(parallel, axis, policy)
    {
        return order;
    }
    if let (
        CurvePoint2(CurvePointData2::AlgebraicChordParallel(parallel)),
        CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(derived)),
    ) = (first, second)
        && let Some(order) =
            derived.selected_chord_normal_parallel_axis_order(parallel, axis, policy)
    {
        return Ok(order?.map(std::cmp::Ordering::reverse));
    }
    let cusp_parallel_order = |cusp: &BezierAlgebraicCuspChordPoint2,
                               parallel: &BezierAlgebraicChordParallelPoint2|
     -> CurveResult<Classification<std::cmp::Ordering>> {
        let Some(coordinate) = decided!(
            optional_specialization(parallel.exact_axis_coordinate(axis, policy)?),
            Ok
        ) else {
            return Ok(Classification::Uncertain(UncertaintyReason::Ordering));
        };
        let order = cusp.axis_coordinate_order_to_real(axis, &coordinate, policy)?;
        #[cfg(feature = "dispatch-trace")]
        if matches!(order, Classification::Decided(_)) {
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "algebraic-chord-parallel-axis-order",
                "exact-cardinal-coordinate",
            );
        }
        Ok(order)
    };
    match (first, second) {
        (
            CurvePoint2(CurvePointData2::AlgebraicCuspChord(cusp)),
            CurvePoint2(CurvePointData2::AlgebraicChordParallel(parallel)),
        ) => {
            if let Some(order) =
                decided!(optional_predicate(cusp_parallel_order(cusp, parallel)?), Ok)
            {
                return Ok(Classification::Decided(order));
            }
        }
        (
            CurvePoint2(CurvePointData2::AlgebraicChordParallel(parallel)),
            CurvePoint2(CurvePointData2::AlgebraicCuspChord(cusp)),
        ) => {
            if let Some(order) =
                decided!(optional_predicate(cusp_parallel_order(cusp, parallel)?), Ok)
            {
                return Ok(Classification::Decided(order.reverse()));
            }
        }
        _ => {}
    }
    if matches!(
        (first, second),
        (
            CurvePoint2(CurvePointData2::AlgebraicCuspChord(_)),
            CurvePoint2(CurvePointData2::Algebraic(_)),
        ) | (
            CurvePoint2(CurvePointData2::Algebraic(_)),
            CurvePoint2(CurvePointData2::AlgebraicCuspChord(_)),
        )
    ) && let (Some(first_coordinates), Some(second_coordinates)) = (
        decided!(
            optional_predicate(represented_point_evidence_coordinates(first, policy)?),
            Ok
        ),
        decided!(
            optional_predicate(represented_point_evidence_coordinates(second, policy)?),
            Ok
        ),
    ) {
        let coordinate = usize::from(axis == Axis2::Y);
        if let Some(order) = decided!(
            optional_predicate(represented_order(
                &first_coordinates[coordinate],
                &second_coordinates[coordinate],
            )),
            Ok
        ) {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "algebraic-chord-point-axis-order",
                "direct-represented-coordinate",
            );
            return Ok(Classification::Decided(order));
        }
    }
    if let (
        CurvePoint2(CurvePointData2::AlgebraicChordParallel(first)),
        CurvePoint2(CurvePointData2::AlgebraicChordParallel(second)),
    ) = (first, second)
        && let Some(order) = first.cardinal_axis_order_to_parallel(second, axis, policy)
    {
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "algebraic-chord-parallel-axis-order",
            "cardinal-frame-cancellation",
        );
        return order;
    }
    if let CurvePoint2(CurvePointData2::AlgebraicChordParallel(displaced)) = first
        && let Some(source) = displaced.strict_preserved_axis_source(axis, policy)
    {
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "algebraic-chord-parallel-axis-order",
            "preserved-source-coordinate",
        );
        return algebraic_chord_point_coordinate_order(source, second, axis, policy);
    }
    if let CurvePoint2(CurvePointData2::AlgebraicChordParallel(displaced)) = second
        && let Some(source) = displaced.strict_preserved_axis_source(axis, policy)
    {
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "algebraic-chord-parallel-axis-order",
            "preserved-source-coordinate",
        );
        return algebraic_chord_point_coordinate_order(first, source, axis, policy);
    }
    if let CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(derived)) = first
        && !matches!(
            second,
            CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(_))
        )
        && let Some(source) = derived.identity_source_point(policy)?
    {
        return algebraic_chord_point_coordinate_order(&source, second, axis, policy);
    }
    if let CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(derived)) = second
        && !matches!(
            first,
            CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(_))
        )
        && let Some(source) = derived.identity_source_point(policy)?
    {
        return algebraic_chord_point_coordinate_order(first, &source, axis, policy);
    }
    let use_x = axis == Axis2::X;
    match (first, second) {
        (
            CurvePoint2(CurvePointData2::Exact(first)),
            CurvePoint2(CurvePointData2::Exact(second)),
        ) => Ok(compare_reals(
            if use_x { first.x() } else { first.y() },
            if use_x { second.x() } else { second.y() },
            policy,
        )
        .map_or(
            Classification::Uncertain(UncertaintyReason::Ordering),
            Classification::Decided,
        )),
        (
            CurvePoint2(CurvePointData2::Algebraic(first)),
            CurvePoint2(CurvePointData2::Exact(second)),
        ) => first.coordinate_order_to_real(
            use_x,
            if use_x { second.x() } else { second.y() },
            policy,
        ),
        (
            CurvePoint2(CurvePointData2::Exact(first)),
            CurvePoint2(CurvePointData2::Algebraic(second)),
        ) => Ok(second
            .coordinate_order_to_real(use_x, if use_x { first.x() } else { first.y() }, policy)?
            .map(std::cmp::Ordering::reverse)),
        (
            CurvePoint2(CurvePointData2::Algebraic(first)),
            CurvePoint2(CurvePointData2::Algebraic(second)),
        ) => {
            if first == second {
                return Ok(Classification::Decided(std::cmp::Ordering::Equal));
            }
            {
                let first = decided!(first.predicate_evaluator(policy)?, Ok);
                let second = decided!(second.predicate_evaluator(policy)?, Ok);
                let one = Real::one();
                let zero = Real::zero();
                algebraic_point_linear_order(
                    &first,
                    &second,
                    if use_x { &one } else { &zero },
                    if use_x { &zero } else { &one },
                    policy,
                )
            }
        }
        (
            CurvePoint2(CurvePointData2::AlgebraicChordPair(first)),
            CurvePoint2(CurvePointData2::AlgebraicChordPair(second)),
        ) if first == second => Ok(Classification::Decided(std::cmp::Ordering::Equal)),
        (
            CurvePoint2(CurvePointData2::AlgebraicCuspChord(first)),
            CurvePoint2(CurvePointData2::AlgebraicCuspChord(second)),
        ) if first == second => Ok(Classification::Decided(std::cmp::Ordering::Equal)),
        (
            CurvePoint2(CurvePointData2::AlgebraicCuspChord(first)),
            CurvePoint2(CurvePointData2::Exact(second)),
        ) => {
            if first
                .map_contact()
                .0
                .recursive_quadratic_line_system()
                .is_some()
            {
                return first.axis_coordinate_order_to_real(
                    axis,
                    if use_x { second.x() } else { second.y() },
                    policy,
                );
            }
            if decided!(
                optional_predicate(
                    first.same_point_evidence(&CurvePoint2::from(second.clone()), policy)
                ),
                Ok
            ) == Some(true)
            {
                return Ok(Classification::Decided(std::cmp::Ordering::Equal));
            }
            first.axis_coordinate_order_to_real(
                axis,
                if use_x { second.x() } else { second.y() },
                policy,
            )
        }
        (
            CurvePoint2(CurvePointData2::Exact(first)),
            CurvePoint2(CurvePointData2::AlgebraicCuspChord(second)),
        ) => {
            if second
                .map_contact()
                .0
                .recursive_quadratic_line_system()
                .is_some()
            {
                return Ok(second
                    .axis_coordinate_order_to_real(
                        axis,
                        if use_x { first.x() } else { first.y() },
                        policy,
                    )?
                    .map(std::cmp::Ordering::reverse));
            }
            if decided!(
                optional_predicate(
                    second.same_point_evidence(&CurvePoint2::from(first.clone()), policy)
                ),
                Ok
            ) == Some(true)
            {
                return Ok(Classification::Decided(std::cmp::Ordering::Equal));
            }
            Ok(second
                .axis_coordinate_order_to_real(
                    axis,
                    if use_x { first.x() } else { first.y() },
                    policy,
                )?
                .map(std::cmp::Ordering::reverse))
        }
        (
            CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(first)),
            CurvePoint2(CurvePointData2::AlgebraicCuspChord(second)),
        ) => {
            if let Some(order) =
                first.recursive_projective_axis_order_to_chord(second, axis, policy)?
            {
                return Ok(order);
            }
            Ok(algebraic_chord_point_coordinate_order_fallback(
                &CurvePoint2::from(first.clone()),
                &CurvePoint2::from(second.clone()),
                axis,
                policy,
            ))
        }
        (
            CurvePoint2(CurvePointData2::AlgebraicCuspChord(first)),
            CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(second)),
        ) => {
            if let Some(order) =
                second.recursive_projective_axis_order_to_chord(first, axis, policy)?
            {
                return Ok(order.map(std::cmp::Ordering::reverse));
            }
            Ok(algebraic_chord_point_coordinate_order_fallback(
                &CurvePoint2::from(first.clone()),
                &CurvePoint2::from(second.clone()),
                axis,
                policy,
            ))
        }
        (
            CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(first)),
            CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(second)),
        ) if first == second => Ok(Classification::Decided(std::cmp::Ordering::Equal)),
        (
            CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(first)),
            CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(second)),
        ) => {
            if let Some(order) = first.complementary_mapped_axis_order(second, axis, policy)? {
                return Ok(Classification::Decided(order));
            }
            if let Some(order) = first.common_radial_source_axis_order(second, axis, policy)? {
                return Ok(Classification::Decided(order));
            }
            if let Some(order) = first.recursive_projective_axis_order(second, axis, policy)? {
                return Ok(order);
            }
            if let (Some(first), Some(second)) = (
                first.identity_source_point(policy)?,
                second.identity_source_point(policy)?,
            ) {
                return algebraic_chord_point_coordinate_order(&first, &second, axis, policy);
            }
            let first = CurvePoint2::from(first.clone());
            let second = CurvePoint2::from(second.clone());
            Ok(algebraic_chord_point_coordinate_order_fallback(
                &first, &second, axis, policy,
            ))
        }
        (
            CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(first)),
            CurvePoint2(CurvePointData2::Exact(second)),
        ) => first.axis_coordinate_order_to_real(
            axis,
            if use_x { second.x() } else { second.y() },
            policy,
        ),
        (
            CurvePoint2(CurvePointData2::Exact(first)),
            CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(second)),
        ) => Ok(second
            .axis_coordinate_order_to_real(axis, if use_x { first.x() } else { first.y() }, policy)?
            .map(std::cmp::Ordering::reverse)),
        (
            CurvePoint2(CurvePointData2::AlgebraicChordParallel(first)),
            CurvePoint2(CurvePointData2::AlgebraicChordParallel(second)),
        ) if first.shares_carrier(second) => {
            if first.at_end == second.at_end {
                return Ok(Classification::Decided(std::cmp::Ordering::Equal));
            }
            algebraic_chord_point_coordinate_order(
                first.source_endpoint(),
                second.source_endpoint(),
                axis,
                policy,
            )
        }
        (
            CurvePoint2(CurvePointData2::AlgebraicChordParallel(first)),
            CurvePoint2(CurvePointData2::Exact(second)),
        ) => Ok(first.axis_coordinate_order_to_real(
            axis,
            if use_x { second.x() } else { second.y() },
            policy,
        )),
        (
            CurvePoint2(CurvePointData2::Exact(first)),
            CurvePoint2(CurvePointData2::AlgebraicChordParallel(second)),
        ) => Ok(second
            .axis_coordinate_order_to_real(axis, if use_x { first.x() } else { first.y() }, policy)
            .map(std::cmp::Ordering::reverse)),
        (
            CurvePoint2(CurvePointData2::AnalyticParallel(first)),
            CurvePoint2(CurvePointData2::AnalyticParallel(second)),
        ) if first == second => Ok(Classification::Decided(std::cmp::Ordering::Equal)),
        (
            CurvePoint2(CurvePointData2::AnalyticParallel(first)),
            CurvePoint2(CurvePointData2::Exact(second)),
        ) => Ok(first.axis_coordinate_order_to_real(
            axis,
            if use_x { second.x() } else { second.y() },
            policy,
        )),
        (
            CurvePoint2(CurvePointData2::Exact(first)),
            CurvePoint2(CurvePointData2::AnalyticParallel(second)),
        ) => Ok(second
            .axis_coordinate_order_to_real(axis, if use_x { first.x() } else { first.y() }, policy)
            .map(std::cmp::Ordering::reverse)),
        (CurvePoint2(CurvePointData2::AlgebraicChordPair(_)), _)
        | (_, CurvePoint2(CurvePointData2::AlgebraicChordPair(_)))
        | (CurvePoint2(CurvePointData2::AlgebraicCuspChord(_)), _)
        | (_, CurvePoint2(CurvePointData2::AlgebraicCuspChord(_)))
        | (CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(_)), _)
        | (_, CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(_)))
        | (CurvePoint2(CurvePointData2::AlgebraicChordParallel(_)), _)
        | (_, CurvePoint2(CurvePointData2::AlgebraicChordParallel(_)))
        | (CurvePoint2(CurvePointData2::AnalyticParallel(_)), _)
        | (_, CurvePoint2(CurvePointData2::AnalyticParallel(_)))
        | (
            CurvePoint2(
                CurvePointData2::Similarity(_)
                | CurvePointData2::Endpoint(_)
                | CurvePointData2::Polynomial(_)
                | CurvePointData2::RationalImage(_),
            ),
            _,
        )
        | (
            _,
            CurvePoint2(
                CurvePointData2::Similarity(_)
                | CurvePointData2::Endpoint(_)
                | CurvePointData2::Polynomial(_)
                | CurvePointData2::RationalImage(_),
            ),
        ) => Ok(algebraic_chord_point_coordinate_order_fallback(
            first, second, axis, policy,
        )),
    }
}

/// Prove separation of closed axis intervals or equality of singleton
/// intervals. Touching or overlapping non-singletons need another proof.
fn algebraic_chord_bounds_axis_order(
    first: &Aabb2,
    second: &Aabb2,
    axis: Axis2,
) -> Option<std::cmp::Ordering> {
    let (first_min, first_max, second_min, second_max) = match axis {
        Axis2::X => (
            first.min().x(),
            first.max().x(),
            second.min().x(),
            second.max().x(),
        ),
        Axis2::Y => (
            first.min().y(),
            first.max().y(),
            second.min().y(),
            second.max().y(),
        ),
    };
    if compare_reals(first_max, second_min, &CurveContext::STRICT) == Some(std::cmp::Ordering::Less)
    {
        return Some(std::cmp::Ordering::Less);
    }
    if compare_reals(second_max, first_min, &CurveContext::STRICT) == Some(std::cmp::Ordering::Less)
    {
        return Some(std::cmp::Ordering::Greater);
    }
    (compare_reals(first_min, first_max, &CurveContext::STRICT) == Some(std::cmp::Ordering::Equal)
        && compare_reals(second_min, second_max, &CurveContext::STRICT)
            == Some(std::cmp::Ordering::Equal)
        && compare_reals(first_min, second_min, &CurveContext::STRICT)
            == Some(std::cmp::Ordering::Equal))
    .then_some(std::cmp::Ordering::Equal)
}

/// Compare two successfully refined enclosures. An undecided bound is
/// distinct from two valid overlapping intervals. Only the latter can
/// support terminal equality at the requested final precision.
fn algebraic_chord_point_coordinate_order_from_bounds(
    first: &CurvePoint2,
    second: &CurvePoint2,
    axis: Axis2,
    refinement_steps: usize,
    policy: &CurveContext,
) -> Classification<Option<std::cmp::Ordering>> {
    use crate::policy::optional_predicate;
    let first = decided!(optional_predicate(algebraic_chord_endpoint_bounds_refined(
        first,
        refinement_steps,
        policy
    )));
    let second = decided!(optional_predicate(algebraic_chord_endpoint_bounds_refined(
        second,
        refinement_steps,
        policy
    )));
    match (first, second) {
        (Some(a), Some(b)) => {
            crate::policy::decided_after_work(algebraic_chord_bounds_axis_order(&a, &b, axis))
        }
        _ => Classification::Uncertain(UncertaintyReason::Ordering),
    }
}

/// Match both coordinates without letting a disjoint axis hide resource
/// refusal on the other. Read x before y. Both direct storage errors and
/// resource denials wrapped in projection errors block a geometric answer.
pub(crate) fn exact_point_matches_axes(
    point: &Point2,
    mut compare: impl FnMut(Axis2, &Real) -> CurveResult<Classification<std::cmp::Ordering>>,
) -> Classification<bool> {
    let mut equal = |axis, value: &Real| match compare(axis, value) {
        Ok(order) => order.map(|order| order == std::cmp::Ordering::Equal),
        Err(error) => crate::policy::projection_failure(error),
    };
    parallel_pair_sets::parameter_pair_equality(equal(Axis2::X, point.x()), || {
        Ok(equal(Axis2::Y, point.y()))
    })
    .expect("coordinate errors were converted to classification blockers")
}

/// Keep both selected coordinate witnesses. Compact each when a lower
/// degree witness exists, preserving any refusal from either projection.
fn compact_contact_coordinates(
    x: Classification<AlgebraicRootRepresentation>,
    y: Classification<AlgebraicRootRepresentation>,
) -> Classification<[AlgebraicRootRepresentation; 2]> {
    x.zip(y).map(|(x, y)| {
        [x, y].map(|coordinate| {
            hypersolve::compact_algebraic_root_low_degree_witness(&coordinate).unwrap_or(coordinate)
        })
    })
}

use crate::policy::require_projection;

/// Admit an optional point projection whose return type lacks an
/// uncertainty arm. A strict pass can decline a qualified source.
/// A work or storage refusal must remain visible on the error channel.
fn admit_optional_projection(admission: Classification<()>) -> CurveResult<bool> {
    match crate::policy::classification_after_work(admission) {
        Classification::Decided(()) => Ok(true),
        Classification::Uncertain(reason) if reason.is_resource_failure() => {
            Err(CurveError::UncertainFiniteCurveProjection { reason })
        }
        Classification::Uncertain(_) => Ok(false),
    }
}

/// Try small boxes, retained field comparisons and exact coordinate
/// differences before deeper refinement. A bounded pass stops at eight
/// steps. Only overlapping valid 512-step boxes permit a qualified tie.
/// Refused difference construction or sign comparison stops refinement.
fn algebraic_chord_point_coordinate_order_fallback(
    first: &CurvePoint2,
    second: &CurvePoint2,
    axis: Axis2,
    policy: &CurveContext,
) -> Classification<std::cmp::Ordering> {
    use crate::policy::{decided_after_work, optional_predicate};
    decided!(decided_after_work(()));
    let bounds = |steps| {
        optional_predicate(algebraic_chord_point_coordinate_order_from_bounds(
            first, second, axis, steps, policy,
        ))
    };
    for refinement_steps in [0, 2, 4, 8, 16] {
        if policy.has_bounded_exact_predicate_budget() && refinement_steps > 8 {
            break;
        }
        if let Some(Some(order)) = decided!(bounds(refinement_steps)) {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "algebraic-chord-point-axis-order",
                "interval-separated",
            );
            return Classification::Decided(order);
        }
    }
    for (candidate, other, reverse) in [(first, second, false), (second, first, true)] {
        if let CurvePoint2(CurvePointData2::AnalyticParallel(candidate)) = candidate
            && let Some(Some(order)) =
                decided!(optional_coordinate_proof(policy.strict_predicate_pass(
                    || { candidate.retained_parameter_axis_order_to_point(other, axis, policy) }
                )))
        {
            return Classification::Decided(if reverse { order.reverse() } else { order });
        }
    }
    if policy.has_bounded_exact_predicate_budget() {
        return Classification::Uncertain(UncertaintyReason::Ordering);
    }
    // Every point family can carry reusable homogeneous evidence. Compare
    // only the requested coordinate in its least shared retained field before
    // publishing independent Cartesian roots. The source authority preserves
    // denominator signs, selected generators and the positive speed sheet.
    if let Some(Some(order)) = decided!(optional_coordinate_proof(
        recursive_projective_point_evidence_axis_order(first, second, axis, policy)
    )) {
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "algebraic-chord-point-axis-order",
            "retained-field",
        );
        return Classification::Decided(order);
    }
    if let (Some(first_coordinates), Some(second_coordinates)) = (
        decided!(optional_coordinate_proof(
            represented_point_evidence_coordinates(first, policy)
        )),
        decided!(optional_coordinate_proof(
            represented_point_evidence_coordinates(second, policy)
        )),
    ) {
        let coordinate_index = usize::from(axis == Axis2::Y);
        if let Some(difference) = decided!(optional_predicate(represented_affine_coordinate(
            &[
                (&first_coordinates[coordinate_index], &Real::one()),
                (&second_coordinates[coordinate_index], &Real::from(-1_i8)),
            ],
            &Real::zero(),
        ))) && let Some(sign) = decided!(optional_predicate(represented_policy_sign(
            &difference,
            &CurveContext::STRICT
        ))) {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "algebraic-chord-point-axis-order",
                "represented-cold-fallback",
            );
            return Classification::Decided(match sign {
                RealSign::Negative => std::cmp::Ordering::Less,
                RealSign::Zero => std::cmp::Ordering::Equal,
                RealSign::Positive => std::cmp::Ordering::Greater,
            });
        }
    }
    let mut terminal_refined = false;
    for refinement_steps in [32, 64, 128, 256, 512] {
        match decided!(bounds(refinement_steps)) {
            Some(Some(order)) => return Classification::Decided(order),
            Some(None) => terminal_refined |= refinement_steps == 512,
            None => {}
        }
    }
    if terminal_refined && policy.permits_approximate_512() {
        policy.observe_approximate_512();
        Classification::Decided(std::cmp::Ordering::Equal)
    } else {
        Classification::Uncertain(UncertaintyReason::Ordering)
    }
}

/// Copy both numerators and the shared weight without trimming any
/// slots or changing the selected source. Different projected weights
/// do not supply this chart. A failed deferred conversion or row copy
/// stops the operation before a second evaluation can mask the refusal.
fn algebraic_chord_owned_coordinate_polynomials(
    point: &RationalBezierAlgebraicPointImage2,
) -> CurveResult<Classification<[Vec<Real>; 3]>> {
    crate::policy::classify_result_with_work(|| {
        let Some((x, y, weight)) = point.retained_coordinate_polynomials()? else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
        Ok(Classification::Decided([
            decided!(crate::storage::copy(x), Ok),
            decided!(crate::storage::copy(y), Ok),
            decided!(crate::storage::copy(weight), Ok),
        ]))
    })
}

/// One point in a single parameter field for incidence with a second
/// carrier. All polynomials use increasing powers of the same variable.
#[derive(Debug)]
struct BezierAlgebraicAxisPointCoordinates2 {
    /// Selected source root, or zero for a constant scalar point.
    parameter: BezierParameter2,
    /// Horizontal numerator with the common weight sign applied.
    x: Vec<Real>,
    /// Vertical numerator scaled by the same factor as the horizontal one.
    y: Vec<Real>,
    /// Shared denominator proved positive at the selected parameter.
    denominator: Vec<Real>,
}

/// Normalizes one represented or singly-selected point to a positive affine
/// denominator. Correlated multi-carrier points deliberately stay outside this
/// two-field construction.
fn algebraic_axis_point_coordinates(
    point: &CurvePoint2,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierAlgebraicAxisPointCoordinates2>> {
    decided!(crate::policy::decided_after_work(()), Ok);
    let (parameter, mut x, mut y, mut denominator) = match point {
        CurvePoint2(CurvePointData2::Exact(point)) => (
            BezierParameter2::Exact(Real::zero()),
            vec![point.x().clone()],
            vec![point.y().clone()],
            vec![Real::one()],
        ),
        CurvePoint2(CurvePointData2::Algebraic(point)) => {
            let parameter = match algebraic_chord_image_parameter(point, policy)? {
                Classification::Decided(parameter) => BezierParameter2::Algebraic(parameter),
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            };
            let [x, y, denominator] =
                decided!(algebraic_chord_owned_coordinate_polynomials(point)?, Ok);
            (parameter, x, y, denominator)
        }
        CurvePoint2(CurvePointData2::AlgebraicChordPair(_))
        | CurvePoint2(CurvePointData2::AlgebraicCuspChord(_))
        | CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(_))
        | CurvePoint2(CurvePointData2::AlgebraicChordParallel(_))
        | CurvePoint2(CurvePointData2::AnalyticParallel(_))
        | CurvePoint2(
            CurvePointData2::Similarity(_)
            | CurvePointData2::Endpoint(_)
            | CurvePointData2::Polynomial(_)
            | CurvePointData2::RationalImage(_),
        ) => {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        }
    };
    let denominator_sign = decided!(
        signed_coefficients_at_parameter(&denominator, &parameter, policy)?,
        Ok
    );
    match denominator_sign {
        RealSign::Positive => {}
        RealSign::Negative => {
            x = polynomial_scale(&x, &Real::from(-1_i8));
            y = polynomial_scale(&y, &Real::from(-1_i8));
            denominator = polynomial_scale(&denominator, &Real::from(-1_i8));
        }
        RealSign::Zero => {
            return Err(CurveError::Topology(
                "retained axis point had a zero affine denominator".into(),
            ));
        }
    }
    Ok(Classification::Decided(
        BezierAlgebraicAxisPointCoordinates2 {
            parameter,
            x,
            y,
            denominator,
        },
    ))
}

/// Project an endpoint onto the chord's ordering axis where an independent
/// root is available. Other carriers may still separate by joint bounds.
/// Preserve work and storage refusals through this optional projection.
fn algebraic_chord_point_coordinate_representation(
    point: &CurvePoint2,
    axis: Axis2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<AlgebraicRootRepresentation>>> {
    use crate::policy::{decided_after_work, optional_predicate, optional_specialization};
    decided!(decided_after_work(()), Ok);
    let coordinates = match point {
        CurvePoint2(CurvePointData2::Exact(point)) => {
            return Ok(decided_after_work(Some(
                AlgebraicRootRepresentation::from_exact_value(match axis {
                    Axis2::X => point.x(),
                    Axis2::Y => point.y(),
                })?,
            )));
        }
        CurvePoint2(CurvePointData2::Algebraic(point)) => {
            optional_predicate(point.represented_coordinates(policy)?)
        }
        CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(point)) => {
            optional_specialization(point.represented_coordinates(policy)?)
        }
        _ => return Ok(Classification::Decided(None)),
    };
    Ok(coordinates.map(|pair| {
        pair.map(|[x, y]| match axis {
            Axis2::X => x,
            Axis2::Y => y,
        })
    }))
}

/// Materialize both selected coordinates when a tensor predicate requires
/// independent roots. Follow transported points to the source, validate the
/// transform receipt and retain failures from deferred image projection.
fn represented_point_evidence_coordinates(
    point: &CurvePoint2,
    policy: &CurveContext,
) -> CurveResult<Classification<[AlgebraicRootRepresentation; 2]>> {
    decided!(crate::policy::decided_after_work(()), Ok);
    if let CurvePoint2(CurvePointData2::Algebraic(point)) = point {
        return point.represented_coordinates(policy);
    }
    if let CurvePoint2(CurvePointData2::AlgebraicChordPair(point)) = point {
        return point.represented_coordinates(policy);
    }
    if let CurvePoint2(CurvePointData2::AlgebraicChordParallel(point)) = point {
        return point.represented_coordinates(policy);
    }
    if let CurvePoint2(CurvePointData2::AlgebraicCuspChord(point)) = point {
        return point.represented_coordinates(policy);
    }
    if let CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(point)) = point {
        return Ok(match point.represented_coordinates(policy)? {
            Classification::Decided(Some(coordinates)) => Classification::Decided(coordinates),
            Classification::Decided(None) => {
                Classification::Uncertain(UncertaintyReason::Unsupported)
            }
            Classification::Uncertain(reason) => Classification::Uncertain(reason),
        });
    }
    if let CurvePoint2(CurvePointData2::AnalyticParallel(point)) = point {
        return match point.predicate_point_evidence(policy)? {
            Classification::Decided(Some(point)) => {
                represented_point_evidence_coordinates(&point, policy)
            }
            Classification::Decided(None) => point.represented_coordinates(policy),
            Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
        };
    }
    if let CurvePoint2(CurvePointData2::Similarity(point)) = point {
        policy.validate_retained_policy(point.data.policy)?;
        decided!(point.consume_policy(policy), Ok);
        let source = decided!(
            represented_point_evidence_coordinates(&point.data.source, policy)?,
            Ok
        );
        return Ok(represented_similarity_point(&source, &point.data.transform));
    }
    if let CurvePoint2(CurvePointData2::Exact(point)) = point {
        return Ok(Classification::Decided([
            AlgebraicRootRepresentation::from_exact_value(point.x())?,
            AlgebraicRootRepresentation::from_exact_value(point.y())?,
        ]));
    }
    Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
}

/// Reconstruct an exact point at the certified affine parameter `u`.
/// A complete matching parallel chart can supply its direction and speed.
/// Otherwise evaluate `A + u(B - A)` on the selected endpoint and parameter
/// roots. Certified rational affine relations and equal roots share axes.
/// Other axes can still be algebraically related. Denied work or storage
/// during axis identification stops evaluation of both coordinates.
fn represented_chord_parameter_coordinates(
    chord: &BezierAlgebraicChord2,
    parameter: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<[AlgebraicRootRepresentation; 2]>> {
    chord.validate_policy(policy)?;
    decided!(chord.consume_policy(policy), Ok);
    // The support can be longer than a cut made before or after
    // displacement. Only a complete matching chart can reuse its speed
    // and direction to interpolate an affine parameter on the finite chord.
    if let Some(reversed) = chord.procedural_parallel_parameter_reversed()
        && let Some(parallel) = decided!(represented_parallel_chord_support(chord, policy)?, Ok)
    {
        return Ok(represented_parallel_chord_parameter_coordinates(
            reversed, parameter, parallel,
        ));
    }
    let start = decided!(
        represented_point_evidence_coordinates(chord.start(), policy)?,
        Ok
    );
    let end = decided!(
        represented_point_evidence_coordinates(chord.end(), policy)?,
        Ok
    );
    let parameter = bezier_parameter_root_representation(parameter)?;
    let represented = [
        start[0].clone(),
        start[1].clone(),
        end[0].clone(),
        end[1].clone(),
        parameter,
    ];
    let (sources, coordinates) = decided!(represented_tensor_coordinates(&represented), Ok);
    let coordinate = |start: usize, end: usize| {
        coordinates[end]
            .subtract(&coordinates[start])?
            .multiply(&coordinates[4])?
            .add(&coordinates[start])
    };
    let (Some(x), Some(y)) = (coordinate(0, 2), coordinate(1, 3)) else {
        return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
    };
    let x = represented_dense_value_refined(&x, &sources);
    let y = represented_dense_value_refined(&y, &sources);
    Ok(match (x, y) {
        (Classification::Decided(x), Classification::Decided(y)) => {
            Classification::Decided([x, y].map(|coordinate| {
                hypersolve::compact_algebraic_root_low_degree_witness(&coordinate)
                    .unwrap_or(coordinate)
            }))
        }
        (Classification::Uncertain(UncertaintyReason::Unsupported), _)
        | (_, Classification::Uncertain(UncertaintyReason::Unsupported)) => {
            Classification::Uncertain(UncertaintyReason::Unsupported)
        }
        _ => Classification::Uncertain(UncertaintyReason::Predicate),
    })
}

/// Represents a chord direction and speed in one source field when one
/// endpoint is exact and the other is a rational map `(X, Y) / W` of one
/// algebraic parameter. With the exact endpoint last, the difference
/// is `dx = (e_x W - X) / W` and likewise for y. Negate both when the
/// exact endpoint comes first. In either orientation,
/// `dx^2 + dy^2 = (D_x^2 + D_y^2) / W^2` are all rational images of that one
/// root. Independent coordinate roots would instead need a two-root
/// resultant to recover the identity that couples them. A resource stop propagates
/// to the caller before it can retry with independent coordinates.
fn represented_single_field_chord_direction_speed(
    chord: &BezierAlgebraicChord2,
) -> Option<
    Classification<(
        [AlgebraicRootRepresentation; 2],
        AlgebraicRootRepresentation,
    )>,
> {
    let (exact, algebraic, sign) = match (chord.start(), chord.end()) {
        (
            CurvePoint2(CurvePointData2::Algebraic(start)),
            CurvePoint2(CurvePointData2::Exact(end)),
        ) => (end, start, Real::one()),
        (
            CurvePoint2(CurvePointData2::Exact(start)),
            CurvePoint2(CurvePointData2::Algebraic(end)),
        ) => (start, end, Real::from(-1_i8)),
        _ => return None,
    };
    let (x, y, weight) = match algebraic.retained_coordinate_polynomials() {
        Ok(coordinates) => coordinates?,
        Err(error) => return Some(crate::policy::projection_failure(error)),
    };
    let root = algebraic.parameter();
    // Orient as end - start: `sign * (exact * W - X)`.
    let difference = |coordinate: &[Real], value: &Real| {
        let length = coordinate.len().max(weight.len());
        (0..length)
            .map(|index| {
                let scaled = weight.get(index).map_or_else(Real::zero, |w| w * value);
                let source = coordinate.get(index).cloned().unwrap_or_else(Real::zero);
                (scaled - source) * &sign
            })
            .collect::<Vec<_>>()
    };
    let dx = difference(x, exact.x());
    let dy = difference(y, exact.y());
    let norm_squared = polynomial_add(
        &polynomial_multiply(&dx, &dx),
        &polynomial_multiply(&dy, &dy),
    );
    let weight_squared = polynomial_multiply(weight, weight);
    let strict = hypersolve::PredicatePolicy::STRICT;
    let [dx, dy] =
        hypersolve::transform_algebraic_root_rational_images(root, [&dx, &dy], weight, strict);
    let [norm_squared] = hypersolve::transform_algebraic_root_rational_images(
        root,
        [&norm_squared],
        &weight_squared,
        strict,
    );
    if [&dx, &dy, &norm_squared]
        .iter()
        .any(|image| image.status == hypersolve::AlgebraicRootRationalImageStatus::BudgetExhausted)
    {
        return Some(Classification::Uncertain(
            UncertaintyReason::BudgetExhausted,
        ));
    }
    if [&dx, &dy, &norm_squared].iter().any(|image| {
        image.status == hypersolve::AlgebraicRootRationalImageStatus::StorageUnavailable
    }) {
        return Some(Classification::Uncertain(
            UncertaintyReason::StorageUnavailable,
        ));
    }
    let transformed = |report: hypersolve::AlgebraicRootRationalImageReport| {
        (report.status == hypersolve::AlgebraicRootRationalImageStatus::Transformed)
            .then_some(report.representation)
            .flatten()
    };
    let (dx, dy, norm_squared) = (
        transformed(dx)?,
        transformed(dy)?,
        transformed(norm_squared)?,
    );
    let speed = square_root_algebraic_root_representation(&norm_squared, 1);
    match speed.status {
        AlgebraicRootSquareRootStatus::Transformed => {
            Some(Classification::Decided(([dx, dy], speed.representation?)))
        }
        AlgebraicRootSquareRootStatus::BudgetExhausted => Some(Classification::Uncertain(
            UncertaintyReason::BudgetExhausted,
        )),
        AlgebraicRootSquareRootStatus::StorageUnavailable => Some(Classification::Uncertain(
            UncertaintyReason::StorageUnavailable,
        )),
        _ => None,
    }
}

/// Represent end minus start on this finite traversal and its positive
/// Euclidean length. Try the shared algebraic parameter first, then
/// coordinate differences and a selected square root. Unresolved signs,
/// missing representations and storage refusal have distinct outcomes.
fn represented_chord_direction_speed(
    chord: &BezierAlgebraicChord2,
    policy: &CurveContext,
) -> CurveResult<
    Classification<(
        [AlgebraicRootRepresentation; 2],
        AlgebraicRootRepresentation,
    )>,
> {
    chord.validate_policy(policy)?;
    decided!(chord.consume_policy(policy), Ok);
    #[cfg(feature = "dispatch-trace")]
    let evidence_kind = |point: &CurvePoint2| match point {
        CurvePoint2(CurvePointData2::Polynomial(_)) => "polynomial",
        CurvePoint2(CurvePointData2::RationalImage(_)) => "rational-image",
        CurvePoint2(CurvePointData2::Exact(_)) => "exact",
        CurvePoint2(CurvePointData2::Algebraic(_)) => "algebraic",
        CurvePoint2(CurvePointData2::AlgebraicChordPair(_)) => "chord-pair",
        CurvePoint2(CurvePointData2::AlgebraicCuspChord(_)) => "cusp-chord",
        CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(_)) => "cusp-chord-derived",
        CurvePoint2(CurvePointData2::AlgebraicChordParallel(_)) => "chord-parallel",
        CurvePoint2(CurvePointData2::AnalyticParallel(_)) => "analytic-parallel",
        CurvePoint2(CurvePointData2::Similarity(_) | CurvePointData2::Endpoint(_)) => "similarity",
    };
    if let Some(direction_speed) = represented_single_field_chord_direction_speed(chord) {
        return Ok(direction_speed);
    }
    let start = match represented_point_evidence_coordinates(chord.start(), policy)? {
        Classification::Decided(start) => start,
        Classification::Uncertain(reason) => {
            #[cfg(feature = "dispatch-trace")]
            {
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "represented-chord-direction-speed-blocker",
                    "start",
                );
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "represented-chord-direction-speed-start-kind",
                    evidence_kind(chord.start()),
                );
            }
            return Ok(Classification::Uncertain(reason));
        }
    };
    let end = match represented_point_evidence_coordinates(chord.end(), policy)? {
        Classification::Decided(end) => end,
        Classification::Uncertain(reason) => {
            #[cfg(feature = "dispatch-trace")]
            {
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "represented-chord-direction-speed-blocker",
                    "end",
                );
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "represented-chord-direction-speed-end-kind",
                    evidence_kind(chord.end()),
                );
            }
            return Ok(Classification::Uncertain(reason));
        }
    };
    let difference = |end: &AlgebraicRootRepresentation, start: &AlgebraicRootRepresentation| {
        represented_affine_coordinate(
            &[(end, &Real::one()), (start, &Real::from(-1_i8))],
            &Real::zero(),
        )
    };
    let dx = match difference(&end[0], &start[0]) {
        Classification::Decided(dx) => dx,
        Classification::Uncertain(reason) => {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "represented-chord-direction-speed-blocker",
                "dx",
            );
            return Ok(Classification::Uncertain(reason));
        }
    };
    let dy = match difference(&end[1], &start[1]) {
        Classification::Decided(dy) => dy,
        Classification::Uncertain(reason) => {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "represented-chord-direction-speed-blocker",
                "dy",
            );
            return Ok(Classification::Uncertain(reason));
        }
    };
    let norm_squared =
        match represented_vector_dot_cross(&[dx.clone(), dy.clone()], &[dx.clone(), dy.clone()]) {
            Classification::Decided([norm_squared, _]) => norm_squared,
            Classification::Uncertain(reason) => {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "represented-chord-direction-speed-blocker",
                    "norm-squared",
                );
                return Ok(Classification::Uncertain(reason));
            }
        };
    let speed = square_root_algebraic_root_representation(&norm_squared, 1);
    let speed = match speed.status {
        AlgebraicRootSquareRootStatus::Transformed => speed
            .representation
            .expect("a transformed chord speed retains its representation"),
        AlgebraicRootSquareRootStatus::BudgetExhausted => {
            return Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
        }
        AlgebraicRootSquareRootStatus::StorageUnavailable => {
            return Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable,
            ));
        }
        AlgebraicRootSquareRootStatus::UndecidedEvidence
        | AlgebraicRootSquareRootStatus::UndecidedSign => {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "represented-chord-direction-speed-blocker",
                "speed-predicate",
            );
            return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
        }
        AlgebraicRootSquareRootStatus::InvalidEvidence
        | AlgebraicRootSquareRootStatus::InvalidBranch
        | AlgebraicRootSquareRootStatus::NegativeRadicand
        | AlgebraicRootSquareRootStatus::NonzeroZeroBranch
        | AlgebraicRootSquareRootStatus::InvalidTransformedEvidence => {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "represented-chord-direction-speed-blocker",
                "speed-unsupported",
            );
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        }
    };
    Ok(Classification::Decided(([dx, dy], speed)))
}

/// Represents any nonzero direction on a chord's authoritative affine
/// support, oriented with the finite chord traversal.
///
/// A trimmed retained chord can end at a correlated multi-support point whose
/// standalone coordinate field is intentionally unavailable. Its root support
/// still owns two representable endpoints and the same unit tangent. Reusing
/// that support avoids materializing the trim point and transports orientation
/// through the chord's retained parameter axis exactly.
fn represented_chord_support_direction_speed(
    chord: &BezierAlgebraicChord2,
    policy: &CurveContext,
) -> CurveResult<
    Classification<(
        [AlgebraicRootRepresentation; 2],
        AlgebraicRootRepresentation,
    )>,
> {
    chord.validate_policy(policy)?;
    decided!(chord.consume_policy(policy), Ok);
    let support = chord.retained_support();
    let ([mut dx, mut dy], speed) =
        decided!(represented_chord_direction_speed(support, policy)?, Ok);
    if !triomphe::Arc::ptr_eq(&support.data, &chord.data)
        && chord.retained_support_orientation_is_reversed()
    {
        let negate = |coordinate: &AlgebraicRootRepresentation| {
            represented_affine_coordinate(&[(coordinate, &Real::from(-1_i8))], &Real::zero())
        };
        dx = decided!(negate(&dx), Ok);
        dy = decided!(negate(&dy), Ok);
    }
    Ok(Classification::Decided(([dx, dy], speed)))
}

/// Common selected-root axes for the displacement of an oriented chord support.
struct BezierRepresentedChordDirectionTensor2 {
    /// Selected algebraic coordinates furnishing the tensor's input axes.
    sources: Vec<AlgebraicRootRepresentation>,
    /// End minus start on the retained support, signed for the chord's traversal.
    direction: [DenseTensorPolynomial; 2],
    /// Sum of the squared direction components, reduced by the source equations.
    speed_squared: DenseTensorPolynomial,
    /// Selected positive square root used to normalize the displacement.
    speed: AlgebraicRootRepresentation,
    /// Caller-supplied coordinates in input order, expressed on the same axes.
    trailing: Vec<DenseTensorPolynomial>,
}

/// Keeps one chord's authoritative displacement, its positive speed, and any
/// caller-supplied selected scalars in a shared exact tensor.
fn represented_chord_direction_tensor(
    chord: &BezierAlgebraicChord2,
    trailing: &[AlgebraicRootRepresentation],
    known_speed: Option<AlgebraicRootRepresentation>,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierRepresentedChordDirectionTensor2>> {
    chord.validate_policy(policy)?;
    decided!(chord.consume_policy(policy), Ok);
    let speed = if let Some(speed) = known_speed {
        speed
    } else {
        match represented_chord_support_direction_speed(chord, policy)? {
            Classification::Decided((_, speed)) => speed,
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    };
    let support = chord.retained_support();
    let start = decided!(
        represented_point_evidence_coordinates(support.start(), policy)?,
        Ok
    );
    let end = decided!(
        represented_point_evidence_coordinates(support.end(), policy)?,
        Ok
    );
    let represented = start
        .into_iter()
        .chain(end)
        .chain(trailing.iter().cloned())
        .collect::<Vec<_>>();
    let (sources, coordinates) = decided!(represented_tensor_coordinates(&represented), Ok);
    let mut coordinates = coordinates.into_iter();
    let [start_x, start_y, end_x, end_y] = [(); 4].map(|_| {
        coordinates
            .next()
            .expect("a chord direction tensor retains both endpoints")
    });
    let trailing = coordinates.collect::<Vec<_>>();
    let reduce = |polynomial| dense_reduce_selected_root_relations(polynomial, &sources);
    let direction = (|| {
        let mut dx = reduce(
            end_x
                .subtract(&start_x)
                .ok_or_else(dense_operation_failure)?,
        )?;
        let mut dy = reduce(
            end_y
                .subtract(&start_y)
                .ok_or_else(dense_operation_failure)?,
        )?;
        if !triomphe::Arc::ptr_eq(&support.data, &chord.data)
            && chord.retained_support_orientation_is_reversed()
        {
            dx = reduce(
                dx.scale(&Real::from(-1_i8))
                    .ok_or_else(dense_operation_failure)?,
            )?;
            dy = reduce(
                dy.scale(&Real::from(-1_i8))
                    .ok_or_else(dense_operation_failure)?,
            )?;
        }
        let squared = dx
            .multiply(&dx)
            .and_then(|square_x| {
                dy.multiply(&dy)
                    .and_then(|square_y| square_x.add(&square_y))
            })
            .ok_or_else(dense_operation_failure)?;
        Ok(([dx, dy], reduce(squared)?))
    })();
    let ([dx, dy], speed_squared) = decided!(Classification::from(direction), Ok);
    Ok(Classification::Decided(
        BezierRepresentedChordDirectionTensor2 {
            sources,
            direction: [dx, dy],
            speed_squared,
            speed,
            trailing,
        },
    ))
}

/// Selects the oriented unit tangent or left normal under the chord's policy.
/// A denied operation budget applies to cached directions and to attempts that
/// reach the limit while reducing or compacting either coordinate.
fn represented_chord_unit_direction(
    chord: &BezierAlgebraicChord2,
    direction: BezierAlgebraicChordUnitDisplacement2,
    policy: &CurveContext,
) -> CurveResult<Classification<[AlgebraicRootRepresentation; 2]>> {
    chord.validate_policy(policy)?;
    decided!(chord.consume_policy(policy), Ok);
    construct_chord_unit_direction(chord, direction, policy)
        .map(crate::policy::classification_after_work)
}

/// Reuses a certified direction or shared analytic field before dividing by
/// the positive speed. A correlated tensor retains the norm relation when
/// independently represented quotients cannot select the two coordinates.
/// A refused generator lookup or construction stops the direction proof.
fn construct_chord_unit_direction(
    chord: &BezierAlgebraicChord2,
    direction: BezierAlgebraicChordUnitDisplacement2,
    policy: &CurveContext,
) -> CurveResult<Classification<[AlgebraicRootRepresentation; 2]>> {
    if let Some((x, y)) = chord.certified_unit_tangent() {
        let components = match direction {
            BezierAlgebraicChordUnitDisplacement2::Tangent => [x, y],
            BezierAlgebraicChordUnitDisplacement2::LeftNormal => [-y, x],
        };
        return Ok(Classification::Decided([
            AlgebraicRootRepresentation::from_exact_value(&components[0])?,
            AlgebraicRootRepresentation::from_exact_value(&components[1])?,
        ]));
    }
    let (support, reversed) = chord.smallest_incidence_support();
    let analytic_line = if let (
        CurvePoint2(CurvePointData2::AnalyticParallel(start)),
        CurvePoint2(CurvePointData2::AnalyticParallel(end)),
    ) = (support.start(), support.end())
    {
        match start.recursive_tangent_line_to(end, policy)? {
            Classification::Decided(line) => line,
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                return Ok(Classification::Uncertain(reason));
            }
            Classification::Uncertain(_) => None,
        }
    } else {
        None
    };
    if let Some(line) = analytic_line {
        // The oriented line owns (-dy, dx) up to a positive scale. Its
        // shared source point, normal displacement, and translation have
        // already cancelled. Normalize in that field before publishing any
        // coordinate roots; projecting the two endpoints first duplicates
        // their source and speed fields merely to subtract them again.
        let normalized = (|| -> CurveResult<Classification<[AlgebraicRootRepresentation; 2]>> {
            let speed_squared = decided!(
                Classification::from(line.x.square().and_then(|x| x.add(&line.y.square()?))),
                Ok
            );
            match speed_squared.sign_with_nonzero_certificate()? {
                Classification::Decided(RealSign::Positive) => {}
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
                Classification::Decided(_) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
                }
            }
            let parent = speed_squared.field();
            let (field, speed) = if let Some(speed) =
                decided!(parent.retained_positive_square_root(&speed_squared), Ok)
            {
                (parent, speed)
            } else {
                let field = decided!(Classification::from(parent.extension(speed_squared)), Ok);
                let Some(speed) = decided!(field.extension_generator(), Ok) else {
                    return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
                };
                (field, speed)
            };
            let orientation = Real::from(if reversed { -1_i8 } else { 1_i8 });
            let components = match direction {
                BezierAlgebraicChordUnitDisplacement2::Tangent => {
                    [line.y.scale(&orientation), line.x.scale(&(-orientation))]
                }
                BezierAlgebraicChordUnitDisplacement2::LeftNormal => {
                    [line.x.scale(&orientation), line.y.scale(&orientation)]
                }
            };
            let [x, y] = components.map(|component| component.and_then(|value| field.lift(&value)));
            let x = decided!(Classification::from(x), Ok);
            let y = decided!(Classification::from(y), Ok);
            let mut represented = Vec::with_capacity(2);
            for numerator in [x, y] {
                match (RecursiveQuadraticProjectiveScalar {
                    numerator,
                    denominator: speed.clone(),
                })
                .represented_value(policy)?
                {
                    Classification::Decided(value) => represented.push(value),
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            Ok(Classification::Decided(
                represented
                    .try_into()
                    .expect("a unit direction has two coordinates"),
            ))
        })()?;
        match normalized {
            Classification::Decided(_) => return Ok(normalized),
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                return Ok(normalized);
            }
            Classification::Uncertain(_) => {}
        }
    }
    let ([dx, dy], speed) = match represented_chord_support_direction_speed(chord, policy)? {
        Classification::Decided(direction_speed) => direction_speed,
        Classification::Uncertain(reason) => {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "represented-chord-unit-direction-blocker",
                "support-direction",
            );
            return Ok(Classification::Uncertain(reason));
        }
    };
    let (direction_x, direction_y) = match direction {
        BezierAlgebraicChordUnitDisplacement2::LeftNormal => {
            let direction_x =
                match represented_affine_coordinate(&[(&dy, &Real::from(-1_i8))], &Real::zero()) {
                    Classification::Decided(value) => value,
                    Classification::Uncertain(reason) => {
                        #[cfg(feature = "dispatch-trace")]
                        hyperreal::dispatch_trace::record(
                            "hypercurve",
                            "represented-chord-unit-direction-blocker",
                            "normal-negation",
                        );
                        return Ok(Classification::Uncertain(reason));
                    }
                };
            (direction_x, dx)
        }
        BezierAlgebraicChordUnitDisplacement2::Tangent => (dx, dy),
    };
    let x = represented_ratio(&direction_x, &speed);
    let y = represented_ratio(&direction_y, &speed);
    let compact = |(x, y): (AlgebraicRootRepresentation, AlgebraicRootRepresentation)| {
        [x, y].map(|coordinate| {
            hypersolve::compact_algebraic_root_low_degree_witness(&coordinate).unwrap_or(coordinate)
        })
    };
    let independent = x.zip(y).map(compact);
    if let Classification::Uncertain(reason) = independent
        && reason.is_resource_failure()
    {
        return Ok(independent);
    }
    if matches!(independent, Classification::Decided(_)) {
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "represented-chord-unit-direction",
            "independent-quotients",
        );
        return Ok(independent);
    }
    #[cfg(feature = "dispatch-trace")]
    hyperreal::dispatch_trace::record(
        "hypercurve",
        "represented-chord-unit-direction-fallback",
        match independent {
            Classification::Uncertain(UncertaintyReason::Unsupported) => "independent-unsupported",
            Classification::Uncertain(_) => "independent-predicate",
            Classification::Decided(_) => unreachable!(),
        },
    );

    // Dividing two independently materialized roots can forget the defining
    // identity `speed^2 = dx^2 + dy^2`.  Preserve the original endpoint axes
    // and eliminate both normalized coordinates from that one correlated
    // tensor when the smaller quotient authority cannot isolate a sheet.
    let BezierRepresentedChordDirectionTensor2 {
        sources,
        direction: [dx, dy],
        speed_squared,
        speed,
        trailing,
    } = match represented_chord_direction_tensor(chord, &[], Some(speed), policy)? {
        Classification::Decided(tensor) => tensor,
        Classification::Uncertain(reason) => {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "represented-chord-unit-direction-blocker",
                "correlated-direction-tensor",
            );
            return Ok(Classification::Uncertain(reason));
        }
    };
    debug_assert!(trailing.is_empty());
    let (numerator_x, numerator_y) = match direction {
        BezierAlgebraicChordUnitDisplacement2::LeftNormal => {
            let Some(normal_x) = dy.scale(&Real::from(-1_i8)) else {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            };
            (normal_x, dx)
        }
        BezierAlgebraicChordUnitDisplacement2::Tangent => (dx, dy),
    };
    let rank = sources.len() + 1;
    let Some((zero, one)) =
        DenseTensorPolynomial::from_axis_polynomial(rank, 0, std::slice::from_ref(&Real::zero()))
            .zip(DenseTensorPolynomial::from_axis_polynomial(
                rank,
                0,
                std::slice::from_ref(&Real::one()),
            ))
    else {
        return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
    };
    let x = represented_tensor_nested_ratio(
        &numerator_x,
        &zero,
        &zero,
        &one,
        &speed_squared,
        &sources,
        &speed,
    );
    let y = represented_tensor_nested_ratio(
        &numerator_y,
        &zero,
        &zero,
        &one,
        &speed_squared,
        &sources,
        &speed,
    );
    #[cfg(feature = "dispatch-trace")]
    hyperreal::dispatch_trace::record(
        "hypercurve",
        "represented-chord-unit-direction-fallback",
        match (&x, &y) {
            (Classification::Decided(_), Classification::Decided(_)) => "correlated-quotients",
            (Classification::Uncertain(UncertaintyReason::Unsupported), _)
            | (_, Classification::Uncertain(UncertaintyReason::Unsupported)) => {
                "correlated-unsupported"
            }
            _ => "correlated-predicate",
        },
    );
    Ok(x.zip(y).map(compact))
}

/// Shared retained field for the angular half of a represented
/// chord-normal-circle/line solve.  The target contact radical is appended to
/// the anchor normalization field instead of first materializing unrelated X
/// and Y roots for the same point.
#[derive(Debug)]
struct BezierRepresentedChordNormalLineAngularSystem2 {
    /// Common coordinate roots and the positive anchor speed radical.
    field: RecursiveQuadraticField,
    /// Oriented support direction whose left normal sets the initial radius.
    anchor_direction: [RecursiveQuadraticValue; 2],
    /// Target line end minus start in its own traversal.
    target_direction: [RecursiveQuadraticValue; 2],
    /// Squared length of the nonzero target direction.
    direction_squared: RecursiveQuadraticValue,
    /// Foot of the center perpendicular relative to the center, multiplied by direction_squared.
    radial_retained: [RecursiveQuadraticValue; 2],
    /// Squared projection minus direction_squared times the start radius residual.
    discriminant: RecursiveQuadraticValue,
    /// Positive length of anchor_direction in the shared field.
    anchor_speed: RecursiveQuadraticValue,
    /// Normal multiplier selecting the start side and circle radius.
    signed_radius: Real,
    /// Positive one for counterclockwise traversal and negative one for clockwise.
    turn: Real,
}

/// Form the angular comparison for a nonzero line against a circle
/// anchored by a chord normal. Keep the perpendicular foot and discriminant
/// separate so both secant roots can reuse the same field. A failed tensor
/// reduction or field construction leaves the representation unsupported.
/// Preserve a resource refusal while removing the output axis.
fn represented_chord_normal_line_angular_system(
    anchor: &BezierAlgebraicChord2,
    line_start: &[AlgebraicRootRepresentation; 2],
    line_end: &[AlgebraicRootRepresentation; 2],
    center: &[AlgebraicRootRepresentation; 2],
    signed_radius: &Real,
    turn: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierRepresentedChordNormalLineAngularSystem2>> {
    let trailing = line_start
        .iter()
        .chain(line_end)
        .chain(center)
        .cloned()
        .collect::<Vec<_>>();
    let BezierRepresentedChordDirectionTensor2 {
        sources,
        direction: mut anchor_direction,
        mut speed_squared,
        speed: _,
        trailing,
    } = decided!(
        represented_chord_direction_tensor(anchor, &trailing, None, policy)?,
        Ok
    );
    let [start_x, start_y, end_x, end_y, center_x, center_y]: [DenseTensorPolynomial; 6] = trailing
        .try_into()
        .expect("a chord-normal angular tensor retains its line and center coordinates");

    let (
        mut target_direction,
        mut direction_squared,
        mut radial_retained,
        mut discriminant,
        mut one,
    ) = decided!(
        Classification::from((|| {
            let dx = reduce_aligned_output(&sources, || end_x.subtract(&start_x))?;
            let dy = reduce_aligned_output(&sources, || end_y.subtract(&start_y))?;
            let vx = reduce_aligned_output(&sources, || start_x.subtract(&center_x))?;
            let vy = reduce_aligned_output(&sources, || start_y.subtract(&center_y))?;
            let direction_squared =
                reduce_aligned_output(&sources, || dx.multiply(&dx)?.add(&dy.multiply(&dy)?))?;
            let projection =
                reduce_aligned_output(&sources, || vx.multiply(&dx)?.add(&vy.multiply(&dy)?))?;
            let radius_squared = signed_radius * signed_radius;
            let rank = sources.len() + 1;
            let radius_squared = DenseTensorPolynomial::from_axis_polynomial(
                rank,
                0,
                std::slice::from_ref(&radius_squared),
            )
            .ok_or_else(dense_operation_failure)?;
            let radial_residual = reduce_aligned_output(&sources, || {
                vx.multiply(&vx)?
                    .add(&vy.multiply(&vy)?)?
                    .subtract(&radius_squared)
            })?;
            let discriminant = reduce_aligned_output(&sources, || {
                projection
                    .multiply(&projection)?
                    .subtract(&direction_squared.multiply(&radial_residual)?)
            })?;
            let point_retained_x = reduce_aligned_output(&sources, || {
                start_x
                    .multiply(&direction_squared)?
                    .subtract(&dx.multiply(&projection)?)
            })?;
            let point_retained_y = reduce_aligned_output(&sources, || {
                start_y
                    .multiply(&direction_squared)?
                    .subtract(&dy.multiply(&projection)?)
            })?;
            let radial_retained_x = reduce_aligned_output(&sources, || {
                point_retained_x.subtract(&center_x.multiply(&direction_squared)?)
            })?;
            let radial_retained_y = reduce_aligned_output(&sources, || {
                point_retained_y.subtract(&center_y.multiply(&direction_squared)?)
            })?;
            let one = DenseTensorPolynomial::from_axis_polynomial(
                rank,
                0,
                std::slice::from_ref(&Real::one()),
            )
            .ok_or_else(dense_operation_failure)?;
            Ok((
                [dx, dy],
                direction_squared,
                [radial_retained_x, radial_retained_y],
                discriminant,
                one,
            ))
        })()),
        Ok
    );
    let tensors = anchor_direction
        .iter_mut()
        .chain(&mut target_direction)
        .chain([&mut speed_squared, &mut direction_squared])
        .chain(&mut radial_retained)
        .chain([&mut discriminant, &mut one]);
    let Some(()) = decided!(remove_independent_output_axes(tensors, sources.len()), Ok) else {
        return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
    };
    let Some(field) = decided!(
        RecursiveQuadraticField::base(
            sources,
            speed_squared,
            decided!(copy_recursive_tensor(&one), Ok)
        ),
        Ok
    ) else {
        return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
    };
    let RecursiveQuadraticField::Base(base) = &field else {
        unreachable!("a represented chord-normal angular field begins at its dense base")
    };
    let rational = |polynomial| {
        TwoSquareRootExpression::from_rational(polynomial)
            .and_then(|expression| RecursiveQuadraticValue::from_base(base.clone(), expression))
    };
    let (
        anchor_direction,
        target_direction,
        direction_squared,
        radial_retained,
        discriminant,
        anchor_speed,
    ) = decided!(
        Classification::from((|| {
            let [anchor_x, anchor_y] = anchor_direction;
            let [target_x, target_y] = target_direction;
            let [radial_x, radial_y] = radial_retained;
            Ok((
                [rational(anchor_x)?, rational(anchor_y)?],
                [rational(target_x)?, rational(target_y)?],
                rational(direction_squared)?,
                [rational(radial_x)?, rational(radial_y)?],
                rational(discriminant)?,
                TwoSquareRootExpression::from_first_radical(one).and_then(|expression| {
                    RecursiveQuadraticValue::from_base(base.clone(), expression)
                })?,
            ))
        })()),
        Ok
    );
    Ok(Classification::Decided(
        BezierRepresentedChordNormalLineAngularSystem2 {
            field,
            anchor_direction,
            target_direction,
            direction_squared,
            radial_retained,
            discriminant,
            anchor_speed,
            signed_radius: signed_radius.clone(),
            turn: turn.clone(),
        },
    ))
}

impl BezierRepresentedChordNormalLineAngularSystem2 {
    /// Select the lower (−1), tangent (0) or upper (+1) line root.
    /// A branch inconsistent with the discriminant is a topology error.
    /// Return no visit on the opposite half. On the selected half retain
    /// exact diameter endpoints or the interior angular fraction formed
    /// from the oriented cross product and the radial dot product.
    fn contact_location_parameter(
        &self,
        branch: i8,
    ) -> CurveResult<
        Classification<
            Option<(
                BezierAlgebraicCuspSemicircleContactLocation2,
                BezierRepresentedCircleChordAngularParameter2,
            )>,
        >,
    > {
        if !matches!(branch, -1..=1) {
            return Err(CurveError::Topology(
                "a represented chord-normal contact retained an invalid radical branch".into(),
            ));
        }
        let discriminant_sign = decided!(self.discriminant.sign(&CurveContext::STRICT)?, Ok);
        if (branch == 0 && discriminant_sign != RealSign::Zero)
            || (branch != 0 && discriminant_sign != RealSign::Positive)
        {
            return Err(CurveError::Topology(
                "a represented chord-normal contact branch disagreed with its discriminant".into(),
            ));
        }
        let field = if branch == 0 {
            self.field.clone()
        } else {
            crate::policy::require_projection(optional_recursive_image(
                self.field.extension(self.discriminant.clone()),
            ))?
            .ok_or_else(|| {
                CurveError::Topology(
                    "a represented chord-normal contact could not extend its base field".into(),
                )
            })?
        };
        let radial = if branch == 0 {
            self.radial_retained.clone()
        } else {
            let coefficient = Real::from(branch);
            let radial = |axis: usize| {
                field.element(
                    self.radial_retained[axis].clone(),
                    self.target_direction[axis].scale(&coefficient)?,
                )
            };
            [
                decided!(Classification::from(radial(0)), Ok),
                decided!(Classification::from(radial(1)), Ok),
            ]
        };
        let (anchor_direction, direction_squared, anchor_speed) = decided!(
            Classification::from((|| {
                Ok((
                    [
                        field.lift(&self.anchor_direction[0])?,
                        field.lift(&self.anchor_direction[1])?,
                    ],
                    field.lift(&self.direction_squared)?,
                    field.lift(&self.anchor_speed)?,
                ))
            })()),
            Ok
        );
        let [anchor_x, anchor_y]: [RecursiveQuadraticValue; 2] = anchor_direction;
        let [radial_x, radial_y] = radial;
        let (dot, oriented_cross) = decided!(
            Classification::from((|| {
                let dot = anchor_x
                    .multiply(&radial_y)?
                    .subtract(&anchor_y.multiply(&radial_x)?)?
                    .scale(&self.signed_radius)?;
                let cross = anchor_x
                    .multiply(&radial_x)?
                    .add(&anchor_y.multiply(&radial_y)?)?
                    .scale(&(-(&self.signed_radius * &self.turn)))?;
                Ok((dot, cross))
            })()),
            Ok
        );
        let cross_sign = decided!(oriented_cross.sign(&CurveContext::STRICT)?, Ok);
        if cross_sign == RealSign::Negative {
            return Ok(Classification::Decided(None));
        }
        if cross_sign == RealSign::Zero {
            return Ok(match dot.sign(&CurveContext::STRICT)? {
                Classification::Decided(RealSign::Positive) => Classification::Decided(Some((
                    BezierAlgebraicCuspSemicircleContactLocation2::Start,
                    BezierRepresentedCircleChordAngularParameter2::Materialized(
                        BezierParameter2::Exact(Real::zero()),
                    ),
                ))),
                Classification::Decided(RealSign::Negative) => Classification::Decided(Some((
                    BezierAlgebraicCuspSemicircleContactLocation2::End,
                    BezierRepresentedCircleChordAngularParameter2::Materialized(
                        BezierParameter2::Exact(Real::one()),
                    ),
                ))),
                Classification::Decided(RealSign::Zero) => {
                    return Err(CurveError::Topology(
                        "a chord-normal nonzero contact had zero diameter coordinates".into(),
                    ));
                }
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            });
        }
        let radius_squared = &self.signed_radius * &self.signed_radius;
        let Some(radial_complement) = decided!(
            optional_recursive_image(
                anchor_speed
                    .multiply(&direction_squared)
                    .and_then(|value| value.scale(&radius_squared))
                    .and_then(|value| value.add(&dot))
            ),
            Ok
        ) else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
        match radial_complement.sign(&CurveContext::STRICT)? {
            Classification::Decided(RealSign::Positive) => {}
            Classification::Decided(RealSign::Zero | RealSign::Negative) => {
                return Err(CurveError::Topology(
                    "an interior chord-normal contact had a nonpositive angular complement".into(),
                ));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
        let Some(denominator) = decided!(
            optional_recursive_image(radial_complement.add(&oriented_cross)),
            Ok
        ) else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
        Ok(Classification::Decided(Some((
            BezierAlgebraicCuspSemicircleContactLocation2::Interior,
            BezierRepresentedCircleChordAngularParameter2::Recursive(
                RecursiveQuadraticProjectiveScalar {
                    numerator: oriented_cross,
                    denominator,
                },
            ),
        ))))
    }
}

/// Which line parameter the selected polynomial root measures.
#[derive(Clone, Copy, Debug)]
enum BezierChordTargetChart2 {
    /// Zero and one correspond to the current chord's start and end.
    Traversal,
    /// The root follows the displaced source support before finite clipping
    /// or reversal of the target. Its unit interval can exceed the target.
    ParallelSupport,
}

/// A translated line with one retained positive normalization speed.
struct BezierRepresentedParallelChordSupport2 {
    /// Oriented support origin, direction and speed in the order x, y, dx, dy, s.
    coordinates: [AlgebraicRootRepresentation; 5],
    /// Signed distance along the selected unit vector.
    distance: Real,
    /// Horizontal translation after displacement.
    translation_x: Real,
    /// Vertical translation after displacement.
    translation_y: Real,
    /// Use the source tangent or its left normal.
    direction: BezierAlgebraicChordUnitDisplacement2,
}

/// Evaluates a retained procedural parallel without first materializing both
/// displaced endpoints. With source direction `D`, positive speed `s`, and
/// selected source parameter `u`, the homogeneous point is
///
/// `s * (A + uD + translation) + distance * unit_numerator`.
///
/// Dividing once by `s` retains the authored positive normalization sheet and
/// avoids constructing two large endpoint fields only to interpolate them.
fn represented_parallel_chord_parameter_coordinates(
    reversed: bool,
    parameter: &BezierParameter2,
    parallel: BezierRepresentedParallelChordSupport2,
) -> Classification<[AlgebraicRootRepresentation; 2]> {
    let BezierRepresentedParallelChordSupport2 {
        coordinates,
        distance,
        translation_x,
        translation_y,
        direction,
    } = parallel;
    let parameter = decided!(
        bezier_parameter_root_representation(parameter)
            .map_or_else(crate::policy::projection_failure, Classification::Decided)
    );
    let represented = coordinates
        .into_iter()
        .chain(std::iter::once(parameter))
        .collect::<Vec<_>>();
    let (sources, coordinates) = decided!(represented_tensor_coordinates(&represented));
    let [origin_x, origin_y, dx, dy, speed, parameter]: [DenseTensorPolynomial; 6] = coordinates
        .try_into()
        .expect("a represented parallel retains its source frame and target parameter");
    let rank = sources.len() + 1;
    let constant = |value: &Real| {
        DenseTensorPolynomial::from_axis_polynomial(rank, 0, std::slice::from_ref(value))
    };
    let Some((x_numerator, y_numerator)) = (|| {
        let selected_parameter = if reversed {
            constant(&Real::one())?.subtract(&parameter)?
        } else {
            parameter.clone()
        };
        let source_x = origin_x
            .add(&dx.multiply(&selected_parameter)?)?
            .add(&constant(&translation_x)?)?;
        let source_y = origin_y
            .add(&dy.multiply(&selected_parameter)?)?
            .add(&constant(&translation_y)?)?;
        let (unit_x, unit_y) = match direction {
            BezierAlgebraicChordUnitDisplacement2::LeftNormal => {
                (dy.scale(&Real::from(-1_i8))?, dx.clone())
            }
            BezierAlgebraicChordUnitDisplacement2::Tangent => (dx.clone(), dy.clone()),
        };
        Some((
            source_x.multiply(&speed)?.add(&unit_x.scale(&distance)?)?,
            source_y.multiply(&speed)?.add(&unit_y.scale(&distance)?)?,
        ))
    })() else {
        return Classification::Uncertain(UncertaintyReason::Unsupported);
    };
    let materialize = |numerator: &DenseTensorPolynomial| {
        for (candidate, representation) in [
            (&origin_x, &represented[0]),
            (&origin_y, &represented[1]),
            (&dx, &represented[2]),
            (&dy, &represented[3]),
            (&speed, &represented[4]),
            (&parameter, &represented[5]),
        ] {
            let Some(residual) = speed
                .multiply(candidate)
                .and_then(|product| product.subtract(numerator))
            else {
                continue;
            };
            if polynomial_coefficients_are_identically_zero(
                residual.coefficients(),
                &CurveContext::STRICT,
            ) == Classification::Decided(true)
            {
                return Classification::Decided(representation.clone());
            }
        }
        represented_tensor_ratio(numerator, &speed, &sources)
    };
    let x = materialize(&x_numerator);
    let y = materialize(&y_numerator);
    match (x, y) {
        (Classification::Decided(x), Classification::Decided(y)) => {
            Classification::Decided([x, y].map(|coordinate| {
                hypersolve::compact_algebraic_root_low_degree_witness(&coordinate)
                    .unwrap_or(coordinate)
            }))
        }
        (Classification::Uncertain(UncertaintyReason::Unsupported), _)
        | (_, Classification::Uncertain(UncertaintyReason::Unsupported)) => {
            Classification::Uncertain(UncertaintyReason::Unsupported)
        }
        _ => Classification::Uncertain(UncertaintyReason::Predicate),
    }
}

/// Retained source and signed displacement defining an infinite line.
/// Its endpoints need not bound the current chord.
#[derive(Clone, Debug)]
struct BezierChordParallelSupportSource2 {
    /// Source segment whose traversal defines the unit vector.
    source: BezierAlgebraicChord2,
    /// Signed multiple of the selected unit vector.
    distance: Real,
    /// Horizontal shift independent of the normalization.
    translation_x: Real,
    /// Vertical shift independent of the normalization.
    translation_y: Real,
    /// Choice of unit tangent or left normal.
    direction: BezierAlgebraicChordUnitDisplacement2,
}

/// Require opposite ends of a single displacement construction on the
/// retained support. A missing frame or a qualified frame in a strict
/// subpass can decline. Report denied work on the projection channel.
fn chord_parallel_support_source(
    chord: &BezierAlgebraicChord2,
    policy: &CurveContext,
) -> CurveResult<Option<BezierChordParallelSupportSource2>> {
    chord.validate_policy(policy)?;
    if !admit_optional_projection(chord.consume_policy(policy))? {
        return Ok(None);
    }
    // Finite Boolean splits and reversals replace endpoint evidence while
    // retaining the same affine support in `source`.  The procedural parallel
    // certificate belongs to that authoritative support, not necessarily to
    // the descendant's current endpoints.
    let chord = chord.retained_support();
    let (
        CurvePoint2(CurvePointData2::AlgebraicChordParallel(first)),
        CurvePoint2(CurvePointData2::AlgebraicChordParallel(second)),
    ) = (chord.start(), chord.end())
    else {
        return Ok(None);
    };
    if !triomphe::Arc::ptr_eq(&first.data, &second.data)
        || first.at_end == second.at_end
        || first.data.source_point.is_some()
        || !admit_optional_projection(first.consume_policy(policy))?
    {
        return Ok(None);
    }
    Ok(Some(BezierChordParallelSupportSource2 {
        source: first.data.source.clone(),
        distance: first.data.distance.clone(),
        translation_x: first.data.translation_x.clone(),
        translation_y: first.data.translation_y.clone(),
        direction: first.data.direction,
    }))
}

/// Express the displaced source support in its original oriented chart.
/// Anchor at the same endpoint used for the direction even when a trim has
/// changed the finite origin. A missing structural frame permits fallback.
fn represented_parallel_chord_support(
    chord: &BezierAlgebraicChord2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<BezierRepresentedParallelChordSupport2>>> {
    chord.validate_policy(policy)?;
    decided!(chord.consume_policy(policy), Ok);
    let Some(structural) = chord_parallel_support_source(chord, policy)? else {
        return Ok(Classification::Decided(None));
    };
    let support = structural.source.retained_support();
    let anchor = if structural.source.retained_support_orientation_is_reversed() {
        support.end()
    } else {
        support.start()
    };
    let origin = decided!(represented_point_evidence_coordinates(anchor, policy)?, Ok);
    let ([dx, dy], speed) = decided!(
        represented_chord_support_direction_speed(&structural.source, policy)?,
        Ok
    );
    Ok(Classification::Decided(Some(
        BezierRepresentedParallelChordSupport2 {
            coordinates: [origin[0].clone(), origin[1].clone(), dx, dy, speed],
            distance: structural.distance,
            translation_x: structural.translation_x,
            translation_y: structural.translation_y,
            direction: structural.direction,
        },
    )))
}

/// Given distinct endpoints ordered by a certified chord axis, construct
/// a scalar strictly inside their open coordinate interval. Try separated
/// local boxes first, then validated scalar roots. Without two roots, refine
/// local and correlated boxes through level 512. Overlap at that limit
/// leaves ordering unresolved. Propagate resource refusals on either end.
fn algebraic_chord_strict_coordinate_between(
    first: &CurvePoint2,
    second: &CurvePoint2,
    parameter_axis: BezierAlgebraicChordParameterAxis2,
    policy: &CurveContext,
) -> CurveResult<Classification<Real>> {
    use crate::policy::{classification_after_work, decided_after_work, optional_predicate};
    decided!(decided_after_work(()), Ok);
    // Finding an interior scalar needs separated certified enclosures, not
    // independent coordinate roots. Try the local evidence before any cold
    // materialization, which can otherwise build a large tensor resultant.
    let (lower, upper) = if parameter_axis.coordinate_increases {
        (first, second)
    } else {
        (second, first)
    };
    let separated_midpoint = |lower_bounds: Aabb2,
                              upper_bounds: Aabb2,
                              refinement_steps: usize|
     -> CurveResult<Option<Real>> {
        let lower_bounds = crate::policy::require_projection(
            lower_bounds.prefer_rational_envelope(refinement_steps),
        )?;
        let upper_bounds = crate::policy::require_projection(
            upper_bounds.prefer_rational_envelope(refinement_steps),
        )?;
        let lower_upper = match parameter_axis.axis {
            Axis2::X => lower_bounds.max().x(),
            Axis2::Y => lower_bounds.max().y(),
        };
        let upper_lower = match parameter_axis.axis {
            Axis2::X => upper_bounds.min().x(),
            Axis2::Y => upper_bounds.min().y(),
        };
        Ok(
            (compare_reals(lower_upper, upper_lower, &CurveContext::STRICT)
                == Some(std::cmp::Ordering::Less))
            .then(|| (lower_upper + upper_lower) / Real::from(2_i8))
            .transpose()?,
        )
    };
    let local_bounds = |steps| {
        (
            algebraic_chord_endpoint_local_bounds_refined(lower, steps, policy),
            algebraic_chord_endpoint_local_bounds_refined(upper, steps, policy),
        )
    };
    for refinement_steps in [0, 2, 4] {
        let (lo, hi) = policy.strict_predicate_pass(|| local_bounds(refinement_steps));
        if let (Some(lower_bounds), Some(upper_bounds)) = (
            decided!(optional_predicate(lo), Ok),
            decided!(optional_predicate(hi), Ok),
        ) && let Some(midpoint) =
            separated_midpoint(lower_bounds, upper_bounds, refinement_steps)?
        {
            return Ok(decided_after_work(midpoint));
        }
    }
    let (Some(first_representation), Some(second_representation)) = (
        decided!(
            algebraic_chord_point_coordinate_representation(first, parameter_axis.axis, policy)?,
            Ok
        ),
        decided!(
            algebraic_chord_point_coordinate_representation(second, parameter_axis.axis, policy)?,
            Ok
        ),
    ) else {
        // Correlated multi-carrier endpoints intentionally have no independent
        // algebraic-root representation.  Their chord already certifies a
        // strict coordinate order, so disjoint conservative coordinate
        // intervals are an exact constructive witness of a scalar interior
        // coordinate.  A finite refinement budget may decline to construct a
        // witness, but it never turns unresolved equality into inequality.
        for refinement_steps in [8, 16, 32, 64, 128, 256, 512] {
            let (lo, hi) = local_bounds(refinement_steps);
            let (Some(lower_bounds), Some(upper_bounds)) = (
                decided!(optional_predicate(lo), Ok),
                decided!(optional_predicate(hi), Ok),
            ) else {
                continue;
            };
            if let Some(midpoint) =
                separated_midpoint(lower_bounds, upper_bounds, refinement_steps)?
            {
                return Ok(decided_after_work(midpoint));
            }
        }
        // Local endpoint fields deliberately remain independent.  When their
        // boxes cannot expose the already-certified finite gap, join them only
        // in this cold witness-construction fallback and refine the correlated
        // recursive-projective points together.
        for refinement_steps in [0, 2, 4, 8, 16, 32, 64, 128, 256, 512] {
            let lo = algebraic_chord_endpoint_bounds_refined(lower, refinement_steps, policy);
            let hi = algebraic_chord_endpoint_bounds_refined(upper, refinement_steps, policy);
            let (Some(lower_bounds), Some(upper_bounds)) = (
                decided!(optional_predicate(lo), Ok),
                decided!(optional_predicate(hi), Ok),
            ) else {
                continue;
            };
            if let Some(midpoint) =
                separated_midpoint(lower_bounds, upper_bounds, refinement_steps)?
            {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "algebraic-chord-representative",
                    "correlated-endpoint-separation",
                );
                return Ok(decided_after_work(midpoint));
            }
        }
        return Ok(classification_after_work(Classification::Uncertain(
            UncertaintyReason::Ordering,
        )));
    };
    // Ordering need not separate the stored outer intervals: a point witness
    // can supersede them, and touching half-open isolators already prove order.
    // Reuse the constructive scalar query, which keeps those witnesses and
    // refines until it can certify an actual interior coordinate.
    policy
        .strict_predicate_pass(|| {
            for representation in [&first_representation, &second_representation] {
                if hypersolve::validate_algebraic_root_representation(
                    representation,
                    hypersolve::PredicatePolicy::STRICT,
                )
                .status
                    != hypersolve::AlgebraicRootValidationStatus::Valid
                {
                    return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
                }
            }
            let (lower, upper) = if parameter_axis.coordinate_increases {
                (&first_representation, &second_representation)
            } else {
                (&second_representation, &first_representation)
            };
            match (
                BezierParameter2::from_algebraic_root_representation_unbounded(lower, policy)?,
                BezierParameter2::from_algebraic_root_representation_unbounded(upper, policy)?,
            ) {
                (Classification::Decided(lower), Classification::Decided(upper)) => {
                    lower.strict_scalar_between(&upper, policy)
                }
                (Classification::Uncertain(reason), _) | (_, Classification::Uncertain(reason)) => {
                    Ok(Classification::Uncertain(reason))
                }
            }
        })
        .map(classification_after_work)
}

/// Optionally lift a single composite endpoint into a common projective field.
/// An unavailable geometric representation leaves the native enclosure in charge.
/// A work or storage refusal from lifting or refinement terminates the query.
fn recursive_projective_endpoint_bounds_refined(
    endpoint: &CurvePoint2,
    refinement_steps: usize,
    policy: &CurveContext,
) -> Classification<Option<Aabb2>> {
    let evidence = recursive_projective_evidence_points(&[endpoint], policy)
        .unwrap_or_else(crate::policy::projection_failure);
    let Some(points) = decided!(crate::policy::optional_specialization(evidence)) else {
        return Classification::Decided(None);
    };
    let [point] = points.as_slice() else {
        return Classification::Decided(None);
    };
    crate::policy::optional_predicate(point.bounds_refined(refinement_steps))
}

/// State for successive endpoint enclosures at increasing refinement depths.
enum AlgebraicChordEndpointBoundsRefinement2<'a> {
    /// Keep successive subdivisions of a Bézier parameter for one normal parallel.
    AnalyticParallelBezier {
        /// Parallel carrying the source, signed distance and any retained translation.
        point: &'a BezierAnalyticParallelPoint2,
        /// Best available bracket and subdivision depth for the selected parameter.
        parameter: BezierParameterRefinement2<'a>,
    },
    /// Re-enter endpoint dispatch at each requested depth.
    General {
        /// Endpoint whose native representation selects the enclosure algorithm.
        endpoint: &'a CurvePoint2,
        /// Predicate and refinement policy for this sequence of requests.
        policy: &'a CurveContext,
    },
}

impl<'a> AlgebraicChordEndpointBoundsRefinement2<'a> {
    /// Reuse parameter refinement when an analytic parallel retains a Bézier parameter.
    fn new(endpoint: &'a CurvePoint2, policy: &'a CurveContext) -> Self {
        if let CurvePoint2(CurvePointData2::AnalyticParallel(point)) = endpoint
            && let BezierAnalyticParallelPointParameter2::Bezier(parameter) = &point.data.parameter
        {
            return Self::AnalyticParallelBezier {
                point,
                parameter: BezierParameterRefinement2::new(parameter, policy),
            };
        }
        Self::General { endpoint, policy }
    }

    /// Enclose the selected point at a cumulative depth, reusing any retained subdivisions.
    /// A refusal during subdivision terminates the request even if an older bracket is usable.
    fn refine_to(&mut self, refinement_steps: usize) -> Classification<Aabb2> {
        match self {
            Self::AnalyticParallelBezier { point, parameter } => {
                let parameter = decided!(
                    parameter
                        .refine_to(refinement_steps)
                        .unwrap_or_else(crate::policy::projection_failure)
                );
                crate::policy::classification_after_work(
                    retained_analytic_parallel_point_bounds_at_bezier_parameter(point, parameter),
                )
            }
            Self::General { endpoint, policy } => {
                algebraic_chord_endpoint_bounds_refined(endpoint, refinement_steps, policy)
            }
        }
    }
}

/// Enclose an endpoint, allowing coordinate promotion when native bounds decline.
pub(crate) fn algebraic_chord_endpoint_bounds_refined(
    endpoint: &CurvePoint2,
    refinement_steps: usize,
    policy: &CurveContext,
) -> Classification<Aabb2> {
    crate::policy::classification_after_work(algebraic_chord_endpoint_bounds_refined_impl(
        endpoint,
        refinement_steps,
        policy,
        false,
    ))
}

/// Enclose an endpoint using its native representation and the requested refinement depth.
pub(crate) fn algebraic_chord_endpoint_local_bounds_refined(
    endpoint: &CurvePoint2,
    refinement_steps: usize,
    policy: &CurveContext,
) -> Classification<Aabb2> {
    crate::policy::classification_after_work(algebraic_chord_endpoint_bounds_refined_impl(
        endpoint,
        refinement_steps,
        policy,
        true,
    ))
}

/// Tightens a local point enclosure without promoting its coordinates into
/// independent fields. A coarse box may cross a rational-map pole even though
/// the admitted selected point has a certified nonzero denominator.
pub(super) fn refined_local_endpoint_bounds(
    endpoint: &CurvePoint2,
    refinement_steps: usize,
    policy: &CurveContext,
) -> Classification<Aabb2> {
    let bounds = algebraic_chord_endpoint_local_bounds_refined(endpoint, refinement_steps, policy);
    refine_local_endpoint_bounds(endpoint, refinement_steps, policy, bounds)
}

/// Try deeper native enclosures after a geometric decline. A completed box or
/// resource failure is terminal. If every attempt declines, retain the first reason.
fn refine_local_endpoint_bounds(
    endpoint: &CurvePoint2,
    refinement_steps: usize,
    policy: &CurveContext,
    bounds: Classification<Aabb2>,
) -> Classification<Aabb2> {
    if hypersolve::work_budget::exhaustion().is_some() {
        return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
    }
    if bounds.is_decided() || bounds.is_resource_failure() {
        return bounds;
    }
    // Reuse the existing finite local refinement attempts. This is a sufficient
    // enclosure search, not a universal resource or algebraic completion bound.
    for steps in [2, 4, 8, 16] {
        if steps > refinement_steps {
            let refined = algebraic_chord_endpoint_local_bounds_refined(endpoint, steps, policy);
            if hypersolve::work_budget::exhaustion().is_some() {
                return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
            }
            if refined.is_decided() || refined.is_resource_failure() {
                return refined;
            }
        }
    }
    bounds
}

/// Dispatch to the endpoint representation. Local queries stop after native
/// enclosure attempts. Unrestricted queries may promote the selected coordinates.
fn algebraic_chord_endpoint_bounds_refined_impl(
    endpoint: &CurvePoint2,
    refinement_steps: usize,
    policy: &CurveContext,
    local_only: bool,
) -> Classification<Aabb2> {
    decided!(crate::policy::classification_after_work(
        Classification::Decided(())
    ));
    if matches!(
        &endpoint.0,
        CurvePointData2::AlgebraicChordPair(_)
            | CurvePointData2::AlgebraicChordParallel(_)
            | CurvePointData2::AlgebraicCuspChord(_)
            | CurvePointData2::AlgebraicCuspChordDerived(_)
            | CurvePointData2::Endpoint(_)
    ) {
        match endpoint.validate_image(policy) {
            Ok(valid) => decided!(valid),
            Err(_) => return Classification::Uncertain(UncertaintyReason::Predicate),
        }
    }
    let composite = match endpoint {
        CurvePoint2(CurvePointData2::RationalImage(point)) => {
            Some(point.bounds(refinement_steps, policy))
        }
        CurvePoint2(CurvePointData2::Polynomial(point)) => {
            Some(point.bounds(refinement_steps, policy))
        }
        CurvePoint2(CurvePointData2::Endpoint(point)) => {
            Some(point.bounds(refinement_steps, policy))
        }
        CurvePoint2(CurvePointData2::AlgebraicChordPair(point)) => {
            Some(point.conservative_bounds_refined(refinement_steps, policy))
        }
        CurvePoint2(CurvePointData2::AlgebraicCuspChord(point)) => {
            Some(point.conservative_bounds_refined(refinement_steps, policy))
        }
        CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(point)) => Some(if local_only {
            point.conservative_local_bounds_refined(refinement_steps, policy)
        } else {
            point.conservative_bounds_refined(refinement_steps, policy)
        }),
        CurvePoint2(CurvePointData2::AlgebraicChordParallel(point)) => Some(if local_only {
            point.conservative_local_bounds_refined(refinement_steps, policy)
        } else {
            point.conservative_bounds_refined(refinement_steps, policy)
        }),
        CurvePoint2(CurvePointData2::AnalyticParallel(point)) => {
            return point.conservative_bounds_refined(refinement_steps, policy);
        }
        CurvePoint2(CurvePointData2::Similarity(point)) => Some(if local_only {
            point.conservative_local_bounds_refined(refinement_steps, policy)
        } else {
            point.conservative_bounds_refined(refinement_steps, policy)
        }),
        CurvePoint2(CurvePointData2::Exact(_)) | CurvePoint2(CurvePointData2::Algebraic(_)) => None,
    };
    if let Some(bounds) = composite {
        if bounds.is_decided() || bounds.is_resource_failure() {
            return bounds;
        }
        if !local_only {
            // A coarse determinant enclosure can contain zero even when its
            // selected intersection is finite. Tighten the existing native
            // evidence before constructing a complete common point field.
            // A tighter conservative box also satisfies the original query.
            let refined = refine_local_endpoint_bounds(endpoint, refinement_steps, policy, bounds);
            if refined.is_decided() || refined.is_resource_failure() {
                return refined;
            }
            let projected = decided!(recursive_projective_endpoint_bounds_refined(
                endpoint,
                refinement_steps,
                policy
            ));
            return projected.map_or(refined, Classification::Decided);
        }
        return bounds;
    }
    let CurvePoint2(CurvePointData2::Algebraic(image)) = endpoint else {
        let CurvePoint2(CurvePointData2::Exact(point)) = endpoint else {
            unreachable!();
        };
        return Classification::Decided(Aabb2::from_point(point.clone()));
    };
    if let Some(point) = decided!(crate::policy::optional_coordinate_proof(
        image.scalar_point_witness(policy)
    ))
    .flatten()
    {
        return Classification::Decided(Aabb2::from_point(point));
    }
    if let Some(bounds) = image.parametric_source_bounds_refined(refinement_steps, policy) {
        return bounds;
    }
    {
        if let Some((x, y, denominator)) = match image.retained_coordinate_polynomials() {
            Ok(coordinates) => coordinates,
            Err(error) => return crate::policy::projection_failure(error),
        } {
            let parameter = match image.retained_parameter() {
                Some(parameter) => BezierParameter2::Algebraic(parameter.clone()),
                None => match BezierParameter2::from_algebraic_root_representation_unbounded(
                    image.parameter(),
                    policy,
                ) {
                    Ok(Classification::Decided(parameter)) => parameter,
                    Ok(Classification::Uncertain(reason)) if reason.is_resource_failure() => {
                        return Classification::Uncertain(reason);
                    }
                    Err(error) => return crate::policy::projection_failure(error),
                    Ok(Classification::Uncertain(_)) => {
                        return Classification::Uncertain(UncertaintyReason::Unsupported);
                    }
                },
            };
            let parameter = decided!(
                parameter
                    .refined_isolating_interval(refinement_steps, policy)
                    .unwrap_or_else(crate::policy::projection_failure)
            );
            let parameter = real_interval_from_parameter(&parameter);
            let denominator = RealInterval::evaluate_power_basis(denominator, &parameter);
            let x = RealInterval::evaluate_power_basis(x, &parameter);
            let y = RealInterval::evaluate_power_basis(y, &parameter);
            if let (Some(denominator), Some(x), Some(y)) = (denominator, x, y)
                && let (Some(x), Some(y)) = (x.divide(&denominator), y.divide(&denominator))
            {
                return Aabb2::from_ordered_extrema(x.lower, y.lower, x.upper, y.upper);
            }
        }
    }
    if local_only {
        return Classification::Uncertain(UncertaintyReason::Unsupported);
    }
    let Some(image) = decided!(image.resolved(policy)) else {
        return Classification::Uncertain(UncertaintyReason::Unsupported);
    };
    let (Some(x), Some(y)) = (
        image.x().and_then(|coordinate| coordinate.representation()),
        image.y().and_then(|coordinate| coordinate.representation()),
    ) else {
        return Classification::Uncertain(UncertaintyReason::Unsupported);
    };
    if !x.is_valid() || !y.is_valid() {
        return Classification::Uncertain(UncertaintyReason::Unsupported);
    }
    represented_point_bounds_refined(x, y, refinement_steps)
}

/// Decides whether the squared distance between two retained affine points is
/// at most a represented bound without adjoining their coordinate fields.
///
/// Each refinement encloses both exact points and performs only outward-safe
/// interval arithmetic.  STRICT therefore returns uncertainty when equality
/// cannot be proved, while APPROXIMATE_512 applies its one permitted terminal
/// equality decision only after the complete 512-step enclosure.
/// Work or storage refusal stops refinement and cannot authorize that terminal.
pub(crate) fn algebraic_point_distance_squared_at_most(
    first: &CurvePoint2,
    second: &CurvePoint2,
    maximum_squared: &Real,
    policy: &CurveContext,
) -> Classification<bool> {
    decided!(crate::policy::decided_after_work(()));
    if let (Some(first), Some(second)) = (first.coordinates(), second.coordinates()) {
        return crate::policy::classification_after_work(
            match compare_reals(&first.distance_squared(second), maximum_squared, policy) {
                Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal) => {
                    Classification::Decided(true)
                }
                Some(std::cmp::Ordering::Greater) => Classification::Decided(false),
                None => Classification::Uncertain(UncertaintyReason::Ordering),
            },
        );
    }

    let squared_difference_bounds =
        |first_min: &Real, first_max: &Real, second_min: &Real, second_max: &Real| {
            let lower = first_min - second_max;
            let upper = first_max - second_min;
            let zero = Real::zero();
            let lower_sign = compare_reals(&lower, &zero, &CurveContext::STRICT)?;
            let upper_sign = compare_reals(&upper, &zero, &CurveContext::STRICT)?;
            let lower_squared = &lower * &lower;
            let upper_squared = &upper * &upper;
            if upper_sign != std::cmp::Ordering::Greater {
                return Some((upper_squared, lower_squared));
            }
            if lower_sign != std::cmp::Ordering::Less {
                return Some((lower_squared, upper_squared));
            }
            let maximum =
                match compare_reals(&lower_squared, &upper_squared, &CurveContext::STRICT)? {
                    std::cmp::Ordering::Less | std::cmp::Ordering::Equal => upper_squared,
                    std::cmp::Ordering::Greater => lower_squared,
                };
            Some((zero, maximum))
        };

    let mut terminal_refined = false;
    for refinement_steps in [0, 2, 4, 8, 16, 32, 64, 128, 256, 512] {
        let bounds = algebraic_chord_endpoint_bounds_refined(first, refinement_steps, policy).zip(
            algebraic_chord_endpoint_bounds_refined(second, refinement_steps, policy),
        );
        let Some((first, second)) = decided!(crate::policy::optional_predicate(bounds)) else {
            continue;
        };
        let Some((x_lower, x_upper)) = squared_difference_bounds(
            first.min().x(),
            first.max().x(),
            second.min().x(),
            second.max().x(),
        ) else {
            continue;
        };
        let Some((y_lower, y_upper)) = squared_difference_bounds(
            first.min().y(),
            first.max().y(),
            second.min().y(),
            second.max().y(),
        ) else {
            continue;
        };
        let lower = x_lower + y_lower;
        let upper = x_upper + y_upper;
        terminal_refined = refinement_steps == 512;
        if matches!(
            compare_reals(&upper, maximum_squared, &CurveContext::STRICT),
            Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal)
        ) {
            return crate::policy::decided_after_work(true);
        }
        if compare_reals(&lower, maximum_squared, &CurveContext::STRICT)
            == Some(std::cmp::Ordering::Greater)
        {
            return crate::policy::decided_after_work(false);
        }
    }
    decided!(crate::policy::decided_after_work(()));
    if terminal_refined && policy.permits_approximate_512() {
        policy.observe_approximate_512();
        Classification::Decided(true)
    } else {
        Classification::Uncertain(UncertaintyReason::Ordering)
    }
}

/// Sign a single squared-distance enclosure for a supporting circle.
/// Each coordinate difference must have a square enclosure. Missing
/// either square leaves no residual on which to use a policy terminal.
/// A complete enclosure permits strict separation or singleton equality
/// first. Only the last permitted step may consume a qualified zero.
fn circle_residual_from_bounds(
    point: &Aabb2,
    center: &Aabb2,
    radius_squared: &RealInterval,
    terminal: bool,
    policy: &CurveContext,
) -> Classification<RealSign> {
    use crate::policy::decided_after_work;
    use std::cmp::Ordering::{Equal, Greater, Less};
    let square = |axis| {
        real_interval_from_axis(point, axis)
            .subtract(&real_interval_from_axis(center, axis))
            .square()
    };
    let Some(residual) =
        square(Axis2::X).and_then(|x| square(Axis2::Y).map(|y| x.add(&y).subtract(radius_squared)))
    else {
        return crate::policy::classification_after_work(Classification::Uncertain(
            UncertaintyReason::Ordering,
        ));
    };
    let zero = Real::zero();
    if compare_reals(&residual.lower, &zero, &CurveContext::STRICT) == Some(Greater) {
        return decided_after_work(RealSign::Positive);
    }
    if compare_reals(&residual.upper, &zero, &CurveContext::STRICT) == Some(Less) {
        return decided_after_work(RealSign::Negative);
    }
    if compare_reals(&residual.lower, &zero, &CurveContext::STRICT) == Some(Equal)
        && compare_reals(&residual.upper, &zero, &CurveContext::STRICT) == Some(Equal)
    {
        return decided_after_work(RealSign::Zero);
    }
    decided!(decided_after_work(()));
    if terminal && policy.permits_approximate_512() {
        policy.observe_approximate_512();
        Classification::Decided(RealSign::Zero)
    } else {
        Classification::Uncertain(UncertaintyReason::Ordering)
    }
}

/// Signs one retained affine point's squared-distance residual against a
/// represented circle without flattening the point's selected field.
///
/// A native selected expression is evaluated in its own field. More deeply
/// retained points use short strict enclosures before shared-field radial
/// replay, which can prove exact incidence. The complete refinement fallback
/// permits only APPROXIMATE_512 to turn an unresolved residual into
/// equality after both squares have been enclosed. Admission and work
/// refusal apply even to constant points and early separations.
pub(crate) fn retained_point_circle_incidence_sign(
    point: &CurvePoint2,
    center: &Point2,
    radius_squared: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    use crate::policy::{classify_result_with_work, optional_predicate, optional_specialization};
    classify_result_with_work(|| {
        match point {
            CurvePoint2(CurvePointData2::RationalImage(_)) => {
                return common_point_circle_residual_sign(
                    point,
                    &center.clone().into(),
                    radius_squared,
                    policy,
                );
            }
            CurvePoint2(CurvePointData2::Polynomial(point)) => {
                return point.circle_residual_sign(center, radius_squared, policy);
            }
            CurvePoint2(CurvePointData2::Exact(point)) => {
                return Ok(
                    real_sign(&(point.distance_squared(center) - radius_squared), policy).map_or(
                        Classification::Uncertain(UncertaintyReason::RealSign),
                        Classification::Decided,
                    ),
                );
            }
            CurvePoint2(CurvePointData2::Algebraic(point)) => {
                let point = decided!(point.predicate_evaluator(policy)?, Ok);
                let (x, y, denominator) = point.coordinate_polynomials();
                let dx = polynomial_subtract(x, &polynomial_scale(denominator, center.x()));
                let dy = polynomial_subtract(y, &polynomial_scale(denominator, center.y()));
                let residual = polynomial_subtract(
                    &polynomial_add(
                        &polynomial_multiply(&dx, &dx),
                        &polynomial_multiply(&dy, &dy),
                    ),
                    &polynomial_scale(
                        &polynomial_multiply(denominator, denominator),
                        radius_squared,
                    ),
                );
                return signed_coefficients_at_parameter(
                    &residual,
                    point.retained_parameter(),
                    policy,
                );
            }
            CurvePoint2(CurvePointData2::AnalyticParallel(point)) => {
                return point.circle_residual_sign_to_exact(center, radius_squared, policy);
            }
            CurvePoint2(CurvePointData2::AlgebraicChordPair(_))
            | CurvePoint2(CurvePointData2::AlgebraicCuspChord(_))
            | CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(_))
            | CurvePoint2(CurvePointData2::AlgebraicChordParallel(_))
            | CurvePoint2(CurvePointData2::Similarity(_) | CurvePointData2::Endpoint(_)) => {}
        }

        decided!(point.validate_image(policy)?, Ok);
        let radius = RealInterval {
            lower: radius_squared.clone(),
            upper: radius_squared.clone(),
        };
        let center_bounds = Aabb2::from_point(center.clone());
        for refinement_steps in [0, 2, 4, 8, 16, 32, 64, 128, 256, 512] {
            // Only a strict radial relation may terminate the optional
            // shared-field pass before the full refinement schedule.
            if refinement_steps == 8
                && let Some(sign) = decided!(
                    optional_specialization(policy.strict_predicate_pass(|| {
                        recursive_projective_point_evidence_circle_residual_sign(
                            point,
                            &CurvePoint2::from(center.clone()),
                            radius_squared,
                            policy,
                        )
                    })?),
                    Ok
                )
            {
                return Ok(Classification::Decided(sign));
            }
            let Some(bounds) = decided!(
                optional_predicate(algebraic_chord_endpoint_bounds_refined(
                    point,
                    refinement_steps,
                    policy
                )),
                Ok
            ) else {
                continue;
            };
            let result = circle_residual_from_bounds(
                &bounds,
                &center_bounds,
                &radius,
                refinement_steps == 512,
                policy,
            );
            if result.is_decided() || result.is_resource_failure() {
                return Ok(result);
            }
        }
        Ok(Classification::Uncertain(UncertaintyReason::Ordering))
    })
}

/// Signs one exact retained point projection relative to an algebraic query
/// point without forcing their independent scalar fields into a compositum.
///
/// Disjoint projections decide a strict sign. A qualified zero needs a
/// complete projection at step 512 and proof that it encloses the query.
/// Work and storage refusal stop refinement before a tie can be used.
pub(crate) fn retained_point_linear_difference_to_algebraic_sign(
    endpoint: &CurvePoint2,
    query: &RationalBezierAlgebraicPointPredicate2<'_>,
    coefficient_x: &Real,
    coefficient_y: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    use crate::policy::{decided_after_work, optional_predicate};
    decided!(decided_after_work(()), Ok);
    decided!(endpoint.validate_image(policy)?, Ok);
    if let CurvePoint2(CurvePointData2::Exact(point)) = endpoint {
        return query
            .homogeneous_linear_difference_sign(
                point.x(),
                point.y(),
                &Real::one(),
                coefficient_x,
                coefficient_y,
                RealSign::Positive,
                policy,
            )
            .map(crate::policy::classification_after_work);
    }

    let coefficient_x = RealInterval::from_values([coefficient_x.clone()])
        .expect("one exact coefficient defines an interval");
    let coefficient_y = RealInterval::from_values([coefficient_y.clone()])
        .expect("one exact coefficient defines an interval");
    let mut terminal_refined = false;
    for refinement_steps in [0, 2, 4, 8, 16, 32, 64, 128, 256, 512] {
        let Some(bounds) = decided!(
            optional_predicate(algebraic_chord_endpoint_bounds_refined(
                endpoint,
                refinement_steps,
                policy
            )),
            Ok
        ) else {
            continue;
        };

        let Some(projection) = real_interval_from_axis(&bounds, Axis2::X)
            .multiply(&coefficient_x)
            .and_then(|x| {
                real_interval_from_axis(&bounds, Axis2::Y)
                    .multiply(&coefficient_y)
                    .map(|y| x.add(&y))
            })
        else {
            continue;
        };
        let compare = |value: &Real| -> CurveResult<_> {
            Ok(optional_predicate(query.linear_order_to_real(
                &coefficient_x.lower,
                &coefficient_y.lower,
                value,
                &CurveContext::STRICT,
            )?))
        };
        let lower = decided!(compare(&projection.lower)?, Ok);
        if lower == Some(std::cmp::Ordering::Less) {
            return Ok(decided_after_work(RealSign::Positive));
        }
        let upper = decided!(compare(&projection.upper)?, Ok);
        if upper == Some(std::cmp::Ordering::Greater) {
            return Ok(decided_after_work(RealSign::Negative));
        }
        if projection.lower == projection.upper
            && decided!(compare(&projection.lower)?, Ok) == Some(std::cmp::Ordering::Equal)
        {
            return Ok(decided_after_work(RealSign::Zero));
        }
        terminal_refined = refinement_steps == 512 && lower.is_some() && upper.is_some();
    }
    decided!(decided_after_work(()), Ok);
    if terminal_refined && policy.permits_approximate_512() {
        policy.observe_approximate_512();
        Ok(Classification::Decided(RealSign::Zero))
    } else {
        Ok(Classification::Uncertain(UncertaintyReason::Predicate))
    }
}

/// Borrowed point-incidence equations shared by membership and winding.
/// A regular cell may supply its oriented primitive normal without requiring
/// endpoint geometry, traversal, or a winding-ray carrier.
struct BezierParallelPointQuery2<'a> {
    /// Authored source and signed distance used in both incidence equations.
    parallel: &'a BezierParallel2,
    /// Retained finite domain before an optional incident extension.
    range: &'a CurveParameterRange2,
    /// Optional regular tangent numerator for the selected source cell.
    frame: Option<&'a BezierAnalyticParallelTangentField2>,
}

impl BezierParallelPointQuery2<'_> {
    /// The Cartesian incidence theorem also holds in a point's retained
    /// coefficient field. Homogeneous coordinates preserve their correlation;
    /// the common polynomial factor is the contact proof, and one oriented
    /// normal sign selects the authored offset without adjoining a speed root.
    /// A failed lift of a weight, coordinate or tangent stops the query
    /// before the visitor receives any candidates.
    fn visit_point_parameters(
        &self,
        point: &CurvePoint2,
        incident: Option<&BezierParallelIncidentDomain2>,
        domain: CurveParameterDomain2<'_>,
        policy: &CurveContext,
        visitor: &mut impl FnMut(Option<&CurveParameter2>) -> ControlFlow<()>,
    ) -> CurveResult<Classification<ControlFlow<()>>> {
        let strict = policy.strict_counterpart();
        let point = match recursive_projective_evidence_points(&[point], &strict)? {
            Classification::Decided(Some(mut points)) => points.remove(0),
            Classification::Decided(None) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            }
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
        let field = point.denominator.field();
        let source = self.parallel.source_power_basis()?;
        let unit = [Real::one()];
        let weight = source.weight.unwrap_or(&unit);
        let finite = SelectedThirdAxisDomain2::Finite(domain.finite);
        let extension = incident.map(|incident| SelectedThirdAxisDomain2::IncidentRay {
            anchor: incident.anchor(),
            direction: incident.direction(),
            barrier: incident.barrier(),
        });
        for axis in std::iter::once(finite).chain(extension) {
            match axis.polynomial_is_nonzero(weight, &strict)? {
                Classification::Decided(true) => {}
                Classification::Decided(false) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
        }
        let distance_sign = match real_sign(self.parallel.distance(), &strict) {
            Some(sign) => sign,
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        };
        let tangent = if distance_sign == RealSign::Zero {
            None
        } else {
            let differential = self.parallel.differential()?;
            Some(
                self.frame
                    .map(|frame| (&frame.x[..], &frame.y[..]))
                    .unwrap_or((&differential.tangent_x, &differential.tangent_y)),
            )
        };
        let assembled = decided!(
            Classification::from((|| {
                let real = |values: &[Real]| {
                    recursive_quadratic_real_polynomial(&field, values.iter().cloned())
                };
                let multiply = recursive_quadratic_polynomial_multiply;
                let scale = recursive_quadratic_polynomial_scale;
                let add = |a: &[_], b: &[_]| recursive_quadratic_polynomial_combine(a, b, false);
                let subtract =
                    |a: &[_], b: &[_]| recursive_quadratic_polynomial_combine(a, b, true);
                let weight = decided!(real(weight), Ok);
                // delta = D*W*(point - source), for the retained point (X/D,Y/D).
                let delta_x = subtract(
                    &scale(&weight, &point.x)?,
                    &scale(&decided!(real(source.x_numerator), Ok), &point.denominator)?,
                )?;
                let delta_y = subtract(
                    &scale(&weight, &point.y)?,
                    &scale(&decided!(real(source.y_numerator), Ok), &point.denominator)?,
                )?;
                let Some((x, y)) = tangent else {
                    return Ok(Classification::Decided(([delta_x, delta_y], None)));
                };
                let speed = polynomial_add(&polynomial_multiply(x, x), &polynomial_multiply(y, y));
                let x = decided!(real(x), Ok);
                let y = decided!(real(y), Ok);
                let orthogonality = add(&multiply(&delta_x, &x)?, &multiply(&delta_y, &y)?)?;
                let weighted_distance = recursive_quadratic_polynomial_scale_real(
                    &scale(&weight, &point.denominator)?,
                    self.parallel.distance(),
                )?;
                let distance = subtract(
                    &add(
                        &multiply(&delta_x, &delta_x)?,
                        &multiply(&delta_y, &delta_y)?,
                    )?,
                    &multiply(&weighted_distance, &weighted_distance)?,
                )?;
                let orientation = multiply(
                    &subtract(&multiply(&delta_y, &x)?, &multiply(&delta_x, &y)?)?,
                    &weighted_distance,
                )?;
                Ok(Classification::Decided((
                    [orthogonality, distance],
                    Some((speed, orientation)),
                )))
            })()),
            Ok
        );
        let (equations, normal) = decided!(assembled, Ok);
        let common = match hypersolve::ordered_field_polynomial_gcd(
            &equations[0],
            &equations[1],
            &mut RecursiveQuadraticOrderedFieldContext {
                field: field.clone(),
                policy: strict,
            },
        ) {
            Ok(common) => common,
            Err(RecursiveQuadraticOrderedFieldError::Context(error)) => return Err(error),
            Err(RecursiveQuadraticOrderedFieldError::Uncertain(reason)) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        if common.is_empty() {
            if let Some((_, orientation)) = &normal {
                // Both equations are polynomial identities. On this connected
                // source domain, nonzero weight, distance and speed make the
                // branch continuous and nonzero; one strict sign chooses the
                // whole authored sheet, including its incident continuation.
                for axis in std::iter::once(finite).chain(extension) {
                    if let Classification::Uncertain(reason) = self
                        .parallel
                        .certify_source_frame_in_domain(axis, self.frame, &strict)?
                    {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
                match recursive_projective_polynomial_sign_at_parameter(
                    &field,
                    orientation,
                    domain.finite.start(),
                    &strict,
                )? {
                    Classification::Decided(RealSign::Positive) => {}
                    Classification::Decided(RealSign::Negative) => {
                        return Ok(Classification::Decided(ControlFlow::Continue(())));
                    }
                    Classification::Decided(RealSign::Zero) => {
                        return Err(CurveError::Topology(
                            "a regular collapsed parallel lost its normal branch".into(),
                        ));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            return Ok(Classification::Decided(visitor(None)));
        }
        for axis in std::iter::once(finite).chain(extension) {
            let candidates = decided!(
                recursive_projective_polynomial_parameters(&field, common.clone(), axis, &strict,)?,
                Ok
            );
            for candidate in candidates {
                match CurveParameterDomain2::new(self.range, None)
                    .contains_finite_parameter(&candidate, &strict)?
                {
                    Classification::Decided(true) => {}
                    Classification::Decided(false) => {
                        let Some(incident) = incident else {
                            continue;
                        };
                        match incident.contains_extension_parameter(&candidate, &strict)? {
                            Classification::Decided(true) => {}
                            Classification::Decided(false) => continue,
                            Classification::Uncertain(reason) => {
                                return Ok(Classification::Uncertain(reason));
                            }
                        }
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
                if let Some((speed, orientation)) = &normal {
                    match candidate.polynomial_sign(speed, &strict)? {
                        Classification::Decided(RealSign::Positive) => {}
                        Classification::Decided(RealSign::Zero) => {
                            return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                        }
                        Classification::Decided(RealSign::Negative) => {
                            return Err(CurveError::Topology(
                                "a recursive point incidence had negative squared speed".into(),
                            ));
                        }
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                    match recursive_projective_polynomial_sign_at_parameter(
                        &field,
                        orientation,
                        &candidate,
                        &strict,
                    )? {
                        Classification::Decided(RealSign::Positive) => {}
                        Classification::Decided(RealSign::Negative) => continue,
                        Classification::Decided(RealSign::Zero) => {
                            return Err(CurveError::Topology(
                                "a regular point incidence lost its normal branch".into(),
                            ));
                        }
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                }
                if let stop @ ControlFlow::Break(()) = visitor(Some(&candidate)) {
                    return Ok(Classification::Decided(stop));
                }
            }
        }
        Ok(Classification::Decided(ControlFlow::Continue(())))
    }

    /// Clear both weights in the projection of parallel minus query.
    /// At zero distance keep the linear numerator. Otherwise square to
    /// enumerate roots and retain the normal term and positive speed
    /// for the signed test on the selected sheet.
    fn system(
        &self,
        point: &RationalBezierAlgebraicPointPredicate2<'_>,
        factor_x: &Real,
        factor_y: &Real,
    ) -> CurveResult<BezierParallelAlgebraicIncidenceSystem2> {
        let source = self.parallel.source_power_basis()?;
        let differential = self.parallel.differential()?;
        let (tangent_x, tangent_y) = self
            .frame
            .map(|frame| (&frame.x[..], &frame.y[..]))
            .unwrap_or((&differential.tangent_x, &differential.tangent_y));
        let weight = source
            .weight
            .map_or_else(|| vec![Real::one()], <[Real]>::to_vec);
        let (query_x, query_y, query_weight) = point.coordinate_polynomials();
        let query_linear = polynomial_add(
            &polynomial_scale(query_x, factor_x),
            &polynomial_scale(query_y, factor_y),
        );
        let source_linear = polynomial_add(
            &polynomial_scale(source.x_numerator, factor_x),
            &polynomial_scale(source.y_numerator, factor_y),
        );
        // `source_term = qW*W*f·(P-query)`.
        let source_term = bivariate_subtract(
            &bivariate_outer_product(query_weight, &source_linear)?,
            &bivariate_outer_product(&query_linear, &weight)?,
        );
        if real_sign(self.parallel.distance(), &CurveContext::STRICT) == Some(RealSign::Zero) {
            return Ok(BezierParallelAlgebraicIncidenceSystem2 {
                incidence: source_term.clone(),
                expression: BezierAlgebraicCuspTwoTermExpression2 {
                    rational: source_term,
                    radical: BivariatePolynomial::new(vec![vec![Real::zero()]]),
                },
                speed_squared: BivariatePolynomial::new(vec![vec![Real::one()]]),
            });
        }
        let normal_projection = polynomial_add(
            &polynomial_scale(tangent_y, &(-factor_x.clone())),
            &polynomial_scale(tangent_x, factor_y),
        );
        // The common qW*W denominator gives
        // `source_term*sqrt(S) + normal_term`.
        let normal_term = bivariate_scale(
            bivariate_outer_product(
                query_weight,
                &polynomial_multiply(&weight, &normal_projection),
            )?,
            self.parallel.distance(),
        );
        let speed_squared = bivariate_outer_product(
            &[Real::one()],
            &polynomial_add(
                &polynomial_multiply(tangent_x, tangent_x),
                &polynomial_multiply(tangent_y, tangent_y),
            ),
        )?;
        let incidence = bivariate_subtract(
            &bivariate_multiply(&normal_term, &normal_term),
            &bivariate_multiply(
                &bivariate_multiply(&source_term, &source_term),
                &speed_squared,
            ),
        );
        Ok(BezierParallelAlgebraicIncidenceSystem2 {
            incidence,
            expression: BezierAlgebraicCuspTwoTermExpression2 {
                rational: normal_term,
                radical: source_term,
            },
            speed_squared,
        })
    }

    /// Restrict the candidate equation to the selected query in a strict
    /// pass. Scalar substitution yields a univariate polynomial. An algebraic
    /// query uses a selected fiber, with separate handling of an incident ray.
    /// An identically vanishing equation cannot enumerate isolated contacts.
    fn projected_parameters(
        system: &BezierParallelAlgebraicIncidenceSystem2,
        point: &RationalBezierAlgebraicPointPredicate2<'_>,
        domain: CurveParameterDomain2<'_>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierAlgebraicFiberProjection2>> {
        policy.strict_predicate_pass(|| match point.retained_parameter() {
            BezierParameter2::Exact(parameter) => {
                let coefficients = decided!(
                    coefficient_storage(bivariate_specialize_first(&system.incidence, parameter)),
                    Ok
                );
                let polynomial = match polynomial_from_coefficients(coefficients, policy)? {
                    Classification::Decided(Some(polynomial)) => polynomial,
                    Classification::Decided(None) => {
                        return Ok(Classification::Decided(
                            BezierAlgebraicFiberProjection2::IdenticallyZero,
                        ));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                };
                Ok(
                    polynomial_roots_in_parameter_domain(&polynomial, domain, policy)?
                        .map(BezierAlgebraicFiberProjection2::Parameters),
                )
            }
            BezierParameter2::Algebraic(parameter) => {
                if domain.extension.is_some() {
                    algebraic_selected_fiber_parameters_with_incident_ray(
                        &system.incidence,
                        parameter,
                        domain,
                        MAX_PARALLEL_INTERSECTION_RESULTANT_DEGREE,
                        MAX_SELECTED_FIBER_QUOTIENT_DEGREE,
                        policy,
                    )
                } else {
                    selected_axis_parameters_in_domain(domain, policy, |axis_domain| {
                        let SelectedThirdAxisDomain2::Finite(range) = axis_domain else {
                            unreachable!("this query has no incident extension")
                        };
                        selected_fiber_parameters(
                            &system.incidence,
                            &BezierParameter2::Algebraic(parameter.clone()),
                            range,
                            policy,
                        )
                    })
                }
            }
        })
    }

    /// Sign a side or forward projection at a root of the authority's
    /// incidence equation. Undo the signs of the two cleared weights.
    /// A zero source weight leaves the boundary decision unresolved.
    fn expression_sign_at_candidate(
        &self,
        authority: &BezierParallelAlgebraicIncidenceSystem2,
        expression: &BezierParallelAlgebraicIncidenceSystem2,
        point: &RationalBezierAlgebraicPointPredicate2<'_>,
        parameter: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        let expression_sign = decided!(
            algebraic_cusp_selected_square_root_sum_sign(
                &authority.incidence,
                &expression.expression,
                &expression.speed_squared,
                point.retained_parameter(),
                parameter,
                policy,
            )?,
            Ok
        );
        let source = self.parallel.source_power_basis()?;
        let weight = source
            .weight
            .map_or_else(|| vec![Real::one()], <[Real]>::to_vec);
        let weight_sign = match signed_coefficients_at_parameter(&weight, parameter, policy)? {
            Classification::Decided(sign @ (RealSign::Positive | RealSign::Negative)) => sign,
            Classification::Decided(RealSign::Zero) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        Ok(Classification::Decided(product_sign(
            expression_sign,
            product_sign(point.denominator_sign(), weight_sign),
        )))
    }
}

impl BezierParallelAlgebraicRay2 {
    /// Certify the source frame on the retained range and order its ends
    /// under strict comparison. A descending chart flips the
    /// traversal flag. Keep the supplied boundary images in caller order.
    pub(crate) fn try_new(
        parallel: BezierParallel2,
        range: CurveParameterRange2,
        reversed: bool,
        endpoints: [CurvePoint2; 2],
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        decided!(crate::policy::decided_after_work(()), Ok);
        if let Classification::Uncertain(reason) = parallel.certify_source_frame_in_domain(
            SelectedThirdAxisDomain2::Finite(&range),
            None,
            policy,
        )? {
            return Ok(Classification::Uncertain(reason));
        }
        let descending = match policy
            .strict_predicate_pass(|| range.start().cmp_by_refinement(range.end(), policy))?
        {
            Classification::Decided(order) => order.is_gt(),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
        let range = if descending {
            CurveParameterRange2::new_validated(range.end().clone(), range.start().clone())
        } else {
            range
        };
        let reversed = reversed != descending;
        Ok(crate::policy::decided_after_work(Self {
            parallel,
            range,
            reversed,
            endpoints,
        }))
    }

    /// Sign each traversal endpoint relative to the query along the
    /// supplied side vector. Zero warns of a possible vertex contact.
    pub(crate) fn endpoint_side_signs(
        &self,
        point: &RationalBezierAlgebraicPointPredicate2<'_>,
        side_x: &Real,
        side_y: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<[RealSign; 2]>> {
        decided!(crate::policy::decided_after_work(()), Ok);
        let mut signs = [RealSign::Zero; 2];
        for (index, endpoint) in self.endpoints.iter().enumerate() {
            signs[index] = decided!(
                retained_point_linear_difference_to_algebraic_sign(
                    endpoint, point, side_x, side_y, policy,
                )?,
                Ok
            );
        }
        Ok(crate::policy::decided_after_work(signs))
    }

    /// Compare the candidate to both increasing limits. Equality with
    /// either limit needs separate endpoint ownership.
    fn parameter_orders(
        &self,
        parameter: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<(std::cmp::Ordering, std::cmp::Ordering)>> {
        let parameter = CurveParameter2::from(parameter.clone());
        let start = decided!(parameter.cmp_by_refinement(self.range.start(), policy)?, Ok);
        let end = decided!(parameter.cmp_by_refinement(self.range.end(), policy)?, Ok);
        Ok(Classification::Decided((start, end)))
    }

    /// Look for a verified preimage in the retained range or on the
    /// specified incident extension. Stop at the first certified visit.
    /// An unresolved extension or incidence remains uncertain.
    pub(crate) fn contains_point(
        &self,
        point: &RationalBezierAlgebraicPointPredicate2<'_>,
        incident: Option<&BezierParallelIncidentDomain2>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        decided!(crate::policy::decided_after_work(()), Ok);
        let query = BezierParallelPointQuery2 {
            parallel: &self.parallel,
            range: &self.range,
            frame: None,
        };
        let expanded = match incident
            .map(|incident| incident.expanded_range(&self.range, policy))
            .transpose()?
        {
            Some(Classification::Decided(range)) => Some(range),
            Some(Classification::Uncertain(reason)) => {
                return Ok(Classification::Uncertain(reason));
            }
            None => None,
        };
        let domain = CurveParameterDomain2::new(
            expanded.as_ref().unwrap_or(&self.range),
            incident.map(BezierParallelIncidentDomain2::parameter_ray),
        );
        let retained = CurvePoint2::from(point.point_image().clone());
        Ok(crate::policy::classification_after_work(
            query
                .visit_point_parameters(&retained, incident, domain, policy, &mut |_| {
                    ControlFlow::Break(())
                })?
                .map(|flow| flow.is_break()),
        ))
    }

    /// Omits every transverse contact at an algebraic boundary-side ray
    /// origin while retaining all other contacts on this finite parallel.
    pub(crate) fn forward_ray_winding_delta_skipping_incident_origin(
        &self,
        point: &RationalBezierAlgebraicPointPredicate2<'_>,
        direction_x: &Real,
        direction_y: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<i32>>> {
        decided!(
            validate_winding_direction(direction_x, direction_y, policy)?,
            Ok
        );
        match self.contains_point(point, None, policy)? {
            Classification::Decided(true) => {}
            Classification::Decided(false) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
        self.forward_ray_winding_delta_with_origin_mode(
            point,
            direction_x,
            direction_y,
            true,
            policy,
        )
        .map(|delta| delta.map(Some))
    }

    /// Choose a strict scalar between this root and the nearest candidate
    /// or finite limit on the requested side. The candidate list is sorted
    /// by source parameter and may include opposite-sheet roots.
    fn neighbor_sample(
        &self,
        parameters: &[BezierParameter2],
        index: usize,
        after: bool,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Real>> {
        let root = CurveParameter2::from(parameters[index].clone());
        let mut boundary = if after {
            self.range.end().clone()
        } else {
            self.range.start().clone()
        };
        let neighbor = if after {
            parameters.get(index + 1)
        } else {
            index.checked_sub(1).and_then(|index| parameters.get(index))
        };
        if let Some(neighbor) = neighbor {
            let neighbor = CurveParameter2::from(neighbor.clone());
            let order = decided!(neighbor.cmp_by_refinement(&boundary, policy)?, Ok);
            if after && order.is_lt() || !after && order.is_gt() {
                boundary = neighbor;
            }
        }
        if after {
            root.strict_scalar_between_ordered(&boundary, policy)
        } else {
            boundary.strict_scalar_between_ordered(&root, policy)
        }
    }

    /// Evaluate the actual offset at an intervening parameter and compare
    /// its projection with the algebraic query using the query weight.
    fn exact_sample_sign(
        &self,
        point: &RationalBezierAlgebraicPointPredicate2<'_>,
        parameter: &Real,
        factor_x: &Real,
        factor_y: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        let sample = decided!(self.parallel.point_at_with_policy(parameter, policy)?, Ok);
        point.homogeneous_linear_difference_sign(
            sample.x(),
            sample.y(),
            &Real::one(),
            factor_x,
            factor_y,
            RealSign::Positive,
            policy,
        )
    }

    /// Count signed crossings ahead of an algebraic origin. An origin hit
    /// or a candidate at a retained limit requires a different ray or a
    /// separate boundary decision.
    pub(crate) fn forward_ray_winding_delta(
        &self,
        point: &RationalBezierAlgebraicPointPredicate2<'_>,
        direction_x: &Real,
        direction_y: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<i32>> {
        self.forward_ray_winding_delta_with_origin_mode(
            point,
            direction_x,
            direction_y,
            false,
            policy,
        )
    }

    /// Reject the opposite normal and hits behind the origin. Adjacent
    /// open cells supply the two side signs. Equal signs contribute zero.
    /// Only transverse origin contacts can be omitted. Reverse the count
    /// for a descending traversal and report overflow as a topology error.
    fn forward_ray_winding_delta_with_origin_mode(
        &self,
        point: &RationalBezierAlgebraicPointPredicate2<'_>,
        direction_x: &Real,
        direction_y: &Real,
        skip_incident_origin: bool,
        policy: &CurveContext,
    ) -> CurveResult<Classification<i32>> {
        decided!(
            validate_winding_direction(direction_x, direction_y, policy)?,
            Ok
        );
        let query = BezierParallelPointQuery2 {
            parallel: &self.parallel,
            range: &self.range,
            frame: None,
        };
        let side_x = -direction_y.clone();
        let side_y = direction_x.clone();
        let side = query.system(point, &side_x, &side_y)?;
        let ahead = query.system(point, direction_x, direction_y)?;
        let parameters = match BezierParallelPointQuery2::projected_parameters(
            &side,
            point,
            CurveParameterDomain2::new(&self.range, None),
            policy,
        )? {
            Classification::Decided(BezierAlgebraicFiberProjection2::Parameters(parameters)) => {
                parameters
            }
            Classification::Decided(
                BezierAlgebraicFiberProjection2::IdenticallyZero
                | BezierAlgebraicFiberProjection2::Degenerate,
            ) => return Ok(Classification::Uncertain(UncertaintyReason::Boundary)),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let mut winding = 0_i32;
        for (index, parameter) in parameters.iter().enumerate() {
            match query.expression_sign_at_candidate(&side, &side, point, parameter, policy)? {
                Classification::Decided(RealSign::Zero) => {}
                Classification::Decided(RealSign::Positive | RealSign::Negative) => continue,
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
            let (start_order, end_order) = decided!(self.parameter_orders(parameter, policy)?, Ok);
            if start_order.is_lt() || end_order.is_gt() {
                continue;
            }
            if start_order.is_eq() || end_order.is_eq() {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            let at_origin = match query
                .expression_sign_at_candidate(&side, &ahead, point, parameter, policy)?
            {
                Classification::Decided(RealSign::Positive) => false,
                Classification::Decided(RealSign::Negative) => continue,
                Classification::Decided(RealSign::Zero) => {
                    if !skip_incident_origin {
                        return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                    }
                    true
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            };
            let before = match self.neighbor_sample(&parameters, index, false, policy)? {
                Classification::Decided(sample) => {
                    decided!(
                        self.exact_sample_sign(point, &sample, &side_x, &side_y, policy)?,
                        Ok
                    )
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            };
            let after = match self.neighbor_sample(&parameters, index, true, policy)? {
                Classification::Decided(sample) => {
                    decided!(
                        self.exact_sample_sign(point, &sample, &side_x, &side_y, policy)?,
                        Ok
                    )
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            };
            let delta = match (before, after) {
                (RealSign::Negative, RealSign::Positive) => 1_i32,
                (RealSign::Positive, RealSign::Negative) => -1_i32,
                (RealSign::Negative, RealSign::Negative)
                | (RealSign::Positive, RealSign::Positive) => 0_i32,
                (RealSign::Zero, _) | (_, RealSign::Zero) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
            };
            if at_origin {
                if delta == 0 {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                continue;
            }
            winding = winding
                .checked_add(if self.reversed { -delta } else { delta })
                .ok_or_else(|| {
                    CurveError::Topology("analytic-parallel ray winding overflow".into())
                })?;
        }
        Ok(crate::policy::decided_after_work(winding))
    }
}

/// Try conservative boxes before promoting a retained point into two
/// independent algebraic coordinates. A bounded pass may decline this
/// comparison. Only a pair of valid, overlapping final boxes can supply
/// a qualified tie after the exact comparisons have declined.
fn retained_point_evidence_equality_by_refinement(
    first: &CurvePoint2,
    second: &CurvePoint2,
    policy: &CurveContext,
) -> Classification<bool> {
    use crate::policy::{classify_with_work, optional_predicate};
    classify_with_work(|| {
        if first.shares_storage(second) {
            for point in [first, second] {
                match point.validate_image(policy) {
                    Ok(valid) => decided!(valid),
                    Err(CurveError::UncertainFiniteCurveProjection { reason }) => {
                        return Classification::Uncertain(reason);
                    }
                    Err(_) => return Classification::Uncertain(UncertaintyReason::Predicate),
                }
            }
            return Classification::Decided(true);
        }
        if policy.has_bounded_exact_predicate_budget() {
            // Even the initial box can require a recursive field import.
            return Classification::Uncertain(UncertaintyReason::Predicate);
        }
        let bounds = |steps| {
            optional_predicate(retained_point_equality_from_bounds(
                first, second, steps, policy,
            ))
        };
        for steps in [0, 2, 4, 8] {
            if let Some(Some(equal)) = decided!(bounds(steps)) {
                return Classification::Decided(equal);
            }
        }
        let source_and_point = match (&first.0, &second.0) {
            (CurvePointData2::AnalyticParallel(source), CurvePointData2::Exact(point))
            | (CurvePointData2::Exact(point), CurvePointData2::AnalyticParallel(source)) => {
                Some((source, point))
            }
            _ => None,
        };

        if let Some((source, point)) = source_and_point
            && let Some(Some(equal)) = decided!(optional_coordinate_proof(
                source
                    .rational_circle_source_point_equality(point, &policy.strict_counterpart())
                    .map(Classification::Decided)
            ))
        {
            return Classification::Decided(equal);
        }
        // Equal points never separate. Try the represented coordinates
        // before spending hundreds of steps growing rational endpoints.
        if let Some(equal) = decided!(
            policy.strict_predicate_pass(|| represented_point_evidence_equality(
                first, second, policy
            ))
        ) {
            return Classification::Decided(equal);
        }
        for steps in [16, 32, 64, 128, 256, 512] {
            match decided!(bounds(steps)) {
                Some(Some(equal)) => return Classification::Decided(equal),
                Some(None) if steps == 512 && policy.permits_approximate_512() => {
                    policy.observe_approximate_512();
                    return Classification::Decided(true);
                }
                _ => {}
            }
        }
        Classification::Uncertain(UncertaintyReason::Predicate)
    })
}

/// Separate disjoint boxes and recognize two equal singleton boxes.
/// A decided `None` certifies overlap only. An unavailable enclosure
/// or unresolved overlap carries no evidence of contact.
fn retained_point_equality_from_bounds(
    first: &CurvePoint2,
    second: &CurvePoint2,
    steps: usize,
    policy: &CurveContext,
) -> Classification<Option<bool>> {
    use crate::policy::{decided_after_work, optional_predicate};
    let first = decided!(optional_predicate(algebraic_chord_endpoint_bounds_refined(
        first, steps, policy
    )));
    let second = decided!(optional_predicate(algebraic_chord_endpoint_bounds_refined(
        second, steps, policy
    )));
    let (Some(first), Some(second)) = (first, second) else {
        return Classification::Uncertain(UncertaintyReason::Predicate);
    };
    let overlap = decided!(optional_predicate(
        first.overlaps_with_policy(&second, policy)
    ));
    if overlap == Some(false) {
        return Classification::Decided(Some(false));
    }
    let first_is_point = compare_reals(first.min().x(), first.max().x(), &CurveContext::STRICT)
        == Some(std::cmp::Ordering::Equal)
        && compare_reals(first.min().y(), first.max().y(), &CurveContext::STRICT)
            == Some(std::cmp::Ordering::Equal);
    let second_is_point = compare_reals(second.min().x(), second.max().x(), &CurveContext::STRICT)
        == Some(std::cmp::Ordering::Equal)
        && compare_reals(second.min().y(), second.max().y(), &CurveContext::STRICT)
            == Some(std::cmp::Ordering::Equal);
    if first_is_point
        && second_is_point
        && compare_reals(first.min().x(), second.min().x(), &CurveContext::STRICT)
            == Some(std::cmp::Ordering::Equal)
        && compare_reals(first.min().y(), second.min().y(), &CurveContext::STRICT)
            == Some(std::cmp::Ordering::Equal)
    {
        return decided_after_work(Some(true));
    }
    if overlap == Some(true) {
        decided_after_work(None)
    } else {
        Classification::Uncertain(UncertaintyReason::Predicate)
    }
}

/// Compares two retained affine points through their final exact algebraic
/// coordinate representations.
///
/// Carrier-native incidence and interval separation remain the fast paths.
/// This cold fallback is the common authority for equality cases whose boxes
/// converge to the same point without ever becoming singleton `Real` boxes.
/// An admitted pair of point witnesses uses the curve policy for scalar equality.
/// Interval-only root comparison requires a certified order. A decided mismatch
/// on either axis distinguishes the points. A refused comparison
/// stops the proof even when the other axis remains available.
fn represented_point_evidence_equality(
    first: &CurvePoint2,
    second: &CurvePoint2,
    policy: &CurveContext,
) -> Classification<Option<bool>> {
    let first = decided!(optional_coordinate_proof(
        represented_point_evidence_coordinates(first, policy)
    ));
    let second = decided!(optional_coordinate_proof(
        represented_point_evidence_coordinates(second, policy)
    ));
    let (Some(first), Some(second)) = (first, second) else {
        return Classification::Decided(None);
    };
    let x = decided!(crate::bezier_arrangement::represented_roots_equal(
        &first[0], &second[0], policy
    ));
    if x == Some(false) {
        return Classification::Decided(Some(false));
    }
    let y = decided!(crate::bezier_arrangement::represented_roots_equal(
        &first[1], &second[1], policy
    ));
    Classification::Decided(match (x, y) {
        (Some(true), Some(true)) => Some(true),
        (_, Some(false)) => Some(false),
        _ => None,
    })
}

/// Compare a projected displacement with zero. A complete interval
/// containing zero returns `Decided(None)` unless it is the singleton zero.
/// Missing products and unresolved bound comparisons cannot authorize a tie.
fn projected_delta_order(
    dx: RealInterval,
    dy: RealInterval,
    x: &RealInterval,
    y: &RealInterval,
) -> Classification<Option<std::cmp::Ordering>> {
    use std::cmp::Ordering::{Equal, Greater, Less};
    let Some(value) = dx
        .multiply(x)
        .and_then(|dx| dy.multiply(y).map(|dy| dx.add(&dy)))
    else {
        return Classification::Uncertain(UncertaintyReason::Ordering);
    };
    let zero = Real::zero();
    let lower = compare_reals(&value.lower, &zero, &CurveContext::STRICT);
    if lower == Some(Greater) {
        return Classification::Decided(Some(Greater));
    }
    let upper = compare_reals(&value.upper, &zero, &CurveContext::STRICT);
    if upper == Some(Less) {
        return Classification::Decided(Some(Less));
    }
    if compare_reals(&value.lower, &zero, &CurveContext::STRICT) == Some(Equal)
        && compare_reals(&value.upper, &zero, &CurveContext::STRICT) == Some(Equal)
    {
        return Classification::Decided(Some(Equal));
    }
    if lower.is_some() && upper.is_some() {
        Classification::Decided(None)
    } else {
        Classification::Uncertain(UncertaintyReason::Ordering)
    }
}

/// Compare a point with a Cartesian origin along a linear functional.
/// Try native and cardinal decisions, then local boxes and the selected
/// coordinate field. Only a certified overlap after 512 refinement steps
/// permits the requested approximate tie. A zero vector projects to zero.
/// A refused strict sign proof stops before terminal refinement.
pub(crate) fn algebraic_chord_point_linear_order_to_exact(
    point: &CurvePoint2,
    origin: &Point2,
    coefficient_x: &Real,
    coefficient_y: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<std::cmp::Ordering>> {
    use crate::policy::{decided_after_work, optional_predicate};
    decided!(decided_after_work(()), Ok);
    decided!(point.validate_image(policy)?, Ok);
    if let CurvePoint2(CurvePointData2::Polynomial(point)) = point {
        return point.affine_order(
            coefficient_x,
            coefficient_y,
            &(coefficient_x * origin.x() + coefficient_y * origin.y()),
            policy,
        );
    }

    if let CurvePoint2(CurvePointData2::AlgebraicCuspChord(point)) = point {
        let value = coefficient_x * origin.x() + coefficient_y * origin.y();
        return point.linear_order_to_real(coefficient_x, coefficient_y, &value, policy);
    }
    let cardinal_axis = if coefficient_y.zero_status() == ZeroKnowledge::Zero {
        Some((Axis2::X, origin.x(), coefficient_x))
    } else if coefficient_x.zero_status() == ZeroKnowledge::Zero {
        Some((Axis2::Y, origin.y(), coefficient_y))
    } else {
        None
    };
    if let Some((axis, coordinate, coefficient)) = cardinal_axis
        && let Some(sign) = real_sign(coefficient, &CurveContext::STRICT)
    {
        return match sign {
            RealSign::Zero => Ok(Classification::Decided(std::cmp::Ordering::Equal)),
            RealSign::Positive => {
                BezierAlgebraicChord2::point_axis_order_to_real(point, axis, coordinate, policy)
            }
            RealSign::Negative => Ok(BezierAlgebraicChord2::point_axis_order_to_real(
                point, axis, coordinate, policy,
            )?
            .map(std::cmp::Ordering::reverse)),
        };
    }
    let coefficient_x_interval = RealInterval::from_values([coefficient_x.clone()])
        .expect("one exact coefficient defines an interval");
    let coefficient_y_interval = RealInterval::from_values([coefficient_y.clone()])
        .expect("one exact coefficient defines an interval");
    let origin_x = RealInterval::from_values([origin.x().clone()])
        .expect("one exact coordinate defines an interval");
    let origin_y = RealInterval::from_values([origin.y().clone()])
        .expect("one exact coordinate defines an interval");
    let interval_order = |refinement_steps| {
        let bounds = decided!(algebraic_chord_endpoint_bounds_refined(
            point,
            refinement_steps,
            policy
        ));
        let delta_x = real_interval_from_axis(&bounds, Axis2::X).subtract(&origin_x);
        let delta_y = real_interval_from_axis(&bounds, Axis2::Y).subtract(&origin_y);
        projected_delta_order(
            delta_x,
            delta_y,
            &coefficient_x_interval,
            &coefficient_y_interval,
        )
    };
    for refinement_steps in [0, 2, 4, 8, 16] {
        if let Some(Some(order)) =
            decided!(optional_predicate(interval_order(refinement_steps)), Ok)
        {
            return Ok(decided_after_work(order));
        }
    }
    if decided!(
        optional_predicate(point.same_point(&CurvePoint2::from(origin.clone()), policy)),
        Ok
    ) == Some(true)
    {
        return Ok(Classification::Decided(std::cmp::Ordering::Equal));
    }
    // Preserve authored correlation before splitting a singly selected
    // rational point into independent Cartesian algebraic images.  An
    // oblique projection can cancel shared coordinate terms coefficientwise
    // even when each coordinate contains opaque Real coefficients that the
    // represented-root package cannot normalize independently.
    if let CurvePoint2(CurvePointData2::Algebraic(point)) = point {
        let value = coefficient_x * origin.x() + coefficient_y * origin.y();
        let order = policy.strict_predicate_pass(|| -> CurveResult<_> {
            let predicate = decided!(point.predicate_evaluator(policy)?, Ok);
            predicate.linear_order_to_real(coefficient_x, coefficient_y, &value, policy)
        })?;
        if let Some(order) = decided!(optional_predicate(order), Ok) {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "algebraic-chord-point-linear-order",
                "retained-field-projection",
            );
            return Ok(decided_after_work(order));
        }
    }
    // Independently refined Cartesian boxes cannot prove a correlated
    // oblique projection is exactly zero. Compare the retained final
    // algebraic image before applying the policy terminal; this is the same
    // exact cold authority used by point equality and axis ordering.
    if !policy.has_bounded_exact_predicate_budget()
        && let Some([x, y]) = decided!(
            optional_predicate(policy.strict_predicate_pass(|| {
                represented_point_evidence_coordinates(point, policy)
            })?),
            Ok
        )
    {
        let offset = -(coefficient_x * origin.x() + coefficient_y * origin.y());
        if let Some(projection) = decided!(
            optional_predicate(represented_affine_coordinate(
                &[(&x, coefficient_x), (&y, coefficient_y)],
                &offset
            )),
            Ok
        ) && let Some(sign) = decided!(
            optional_predicate(represented_policy_sign(&projection, &CurveContext::STRICT)),
            Ok
        ) {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "algebraic-chord-point-linear-order",
                "represented-cold-fallback",
            );
            return Ok(decided_after_work(match sign {
                RealSign::Negative => std::cmp::Ordering::Less,
                RealSign::Zero => std::cmp::Ordering::Equal,
                RealSign::Positive => std::cmp::Ordering::Greater,
            }));
        }
    }
    let mut terminal_refined = false;
    for refinement_steps in [32, 64, 128, 256, 512] {
        match decided!(optional_predicate(interval_order(refinement_steps)), Ok) {
            Some(Some(order)) => return Ok(decided_after_work(order)),
            Some(None) => terminal_refined |= refinement_steps == 512,
            None => {}
        }
    }
    decided!(decided_after_work(()), Ok);
    if terminal_refined && policy.permits_approximate_512() {
        policy.observe_approximate_512();
        Ok(Classification::Decided(std::cmp::Ordering::Equal))
    } else {
        Ok(Classification::Uncertain(UncertaintyReason::Ordering))
    }
}

/// Compare projected endpoints. Preserve a common field or two correlated
/// projections before any approximate tie. With two retained projections
/// a second certified comparison follows box refinement before any terminal.
/// Work and storage refusals stop the search.
pub(crate) fn algebraic_chord_points_linear_order(
    first: &CurvePoint2,
    second: &CurvePoint2,
    coefficient_x: &Real,
    coefficient_y: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<std::cmp::Ordering>> {
    use crate::policy::{decided_after_work, optional_predicate};
    decided!(decided_after_work(()), Ok);
    for point in [first, second] {
        decided!(point.validate_image(policy)?, Ok);
    }
    if let CurvePoint2(CurvePointData2::Exact(second)) = second {
        return algebraic_chord_point_linear_order_to_exact(
            first,
            second,
            coefficient_x,
            coefficient_y,
            policy,
        );
    }
    if let CurvePoint2(CurvePointData2::Exact(first)) = first {
        return Ok(algebraic_chord_point_linear_order_to_exact(
            second,
            first,
            coefficient_x,
            coefficient_y,
            policy,
        )?
        .map(std::cmp::Ordering::reverse));
    }
    if decided!(optional_predicate(first.same_point(second, policy)), Ok) == Some(true) {
        return Ok(Classification::Decided(std::cmp::Ordering::Equal));
    }
    let coefficient_x_interval = RealInterval::from_values([coefficient_x.clone()])
        .expect("one exact coefficient defines an interval");
    let coefficient_y_interval = RealInterval::from_values([coefficient_y.clone()])
        .expect("one exact coefficient defines an interval");
    let interval_order = |refinement_steps| {
        let first = decided!(algebraic_chord_endpoint_bounds_refined(
            first,
            refinement_steps,
            policy
        ));
        let second = decided!(algebraic_chord_endpoint_bounds_refined(
            second,
            refinement_steps,
            policy
        ));
        let delta_x = real_interval_from_axis(&first, Axis2::X)
            .subtract(&real_interval_from_axis(&second, Axis2::X));
        let delta_y = real_interval_from_axis(&first, Axis2::Y)
            .subtract(&real_interval_from_axis(&second, Axis2::Y));
        projected_delta_order(
            delta_x,
            delta_y,
            &coefficient_x_interval,
            &coefficient_y_interval,
        )
    };
    for refinement_steps in [0, 2, 4, 8, 16] {
        if let Some(Some(order)) =
            decided!(optional_predicate(interval_order(refinement_steps)), Ok)
        {
            return Ok(decided_after_work(order));
        }
    }

    if let Some(order) = decided!(
        optional_predicate(common_point_linear_order(
            first,
            second,
            coefficient_x,
            coefficient_y,
            policy
        )?),
        Ok
    ) {
        return Ok(decided_after_work(order));
    }

    // Preserve each endpoint's one-field coordinate correlation before
    // comparing independent selected fields. This handles exact oblique
    // equality without constructing a four-variable Cartesian tensor image.
    let retained_projections = match (first, second) {
        (
            CurvePoint2(CurvePointData2::Algebraic(first)),
            CurvePoint2(CurvePointData2::Algebraic(second)),
        ) => {
            let a = decided!(
                first.strict_linear_projection_representation(coefficient_x, coefficient_y)?,
                Ok
            );
            let b = decided!(
                second.strict_linear_projection_representation(coefficient_x, coefficient_y)?,
                Ok
            );
            a.zip(b)
        }
        _ => None,
    };
    if let Some((first, second)) = retained_projections.as_ref()
        && let Some(order) = decided!(optional_predicate(represented_order(first, second)), Ok)
    {
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "algebraic-chord-points-linear-order",
            "retained-field-projections",
        );
        return Ok(decided_after_work(order));
    }

    let mut terminal_refined = false;
    for refinement_steps in [32, 64, 128, 256, 512] {
        match decided!(optional_predicate(interval_order(refinement_steps)), Ok) {
            Some(Some(order)) => return Ok(decided_after_work(order)),
            Some(None) => terminal_refined |= refinement_steps == 512,
            None => {}
        }
    }
    if let Some((first, second)) = retained_projections.as_ref()
        && let Some(order) = decided!(optional_predicate(represented_order(first, second)), Ok)
    {
        return Ok(decided_after_work(order));
    }
    decided!(decided_after_work(()), Ok);
    if terminal_refined && policy.permits_approximate_512() {
        policy.observe_approximate_512();
        Ok(Classification::Decided(std::cmp::Ordering::Equal))
    } else {
        Ok(Classification::Uncertain(UncertaintyReason::Ordering))
    }
}

/// Recover the image's selected algebraic parameter to embed constant coordinates.
/// A represented scalar alone cannot supply this evaluator's parameter field.
fn algebraic_chord_image_parameter(
    image: &RationalBezierAlgebraicPointImage2,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierAlgebraicParameter2>> {
    if let Some(parameter) = image.retained_parameter() {
        return Ok(Classification::Decided(parameter.clone()));
    }
    Ok(
        match BezierParameter2::from_algebraic_root_representation_unbounded(
            image.parameter(),
            policy,
        )? {
            Classification::Decided(BezierParameter2::Algebraic(parameter)) => {
                Classification::Decided(parameter)
            }
            Classification::Decided(BezierParameter2::Exact(_)) => {
                Classification::Uncertain(UncertaintyReason::Unsupported)
            }
            Classification::Uncertain(reason) => Classification::Uncertain(reason),
        },
    )
}

/// Prepare two algebraic endpoint images, embedding a represented endpoint
/// over its partner's selected parameter if needed. Composite points and
/// pairs of represented endpoints use other support evaluators.
fn algebraic_chord_endpoint_images(
    start: &CurvePoint2,
    end: &CurvePoint2,
    policy: &CurveContext,
) -> CurveResult<Classification<[RationalBezierAlgebraicPointImage2; 2]>> {
    if ![start, end].iter().all(|point| {
        matches!(
            point.0,
            CurvePointData2::Exact(_) | CurvePointData2::Algebraic(_)
        )
    }) {
        return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
    }
    let normalized = |point: &CurvePoint2| -> CurveResult<_> {
        Ok(match point {
            CurvePoint2(CurvePointData2::Exact(point)) => (Some(point.clone()), None),
            CurvePoint2(CurvePointData2::Algebraic(image)) => image
                .exact_point(policy)?
                .map_or((None, Some(image.clone())), |point| (Some(point), None)),
            CurvePoint2(CurvePointData2::AlgebraicChordPair(_))
            | CurvePoint2(CurvePointData2::AlgebraicCuspChord(_))
            | CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(_))
            | CurvePoint2(CurvePointData2::AlgebraicChordParallel(_))
            | CurvePoint2(CurvePointData2::AnalyticParallel(_))
            | CurvePoint2(
                CurvePointData2::Similarity(_)
                | CurvePointData2::Endpoint(_)
                | CurvePointData2::Polynomial(_)
                | CurvePointData2::RationalImage(_),
            ) => {
                unreachable!(
                    "correlated chord endpoints return before algebraic image normalization"
                )
            }
        })
    };
    let (start_exact, start_algebraic) = normalized(start)?;
    let (end_exact, end_algebraic) = normalized(end)?;
    match (start_exact, start_algebraic, end_exact, end_algebraic) {
        (None, Some(start), None, Some(end)) => Ok(Classification::Decided([start, end])),
        (Some(start), None, None, Some(end)) => {
            let parameter = decided!(algebraic_chord_image_parameter(&end, policy)?, Ok);
            Ok(Classification::Decided([
                algebraic_constant_point_image(&start, &parameter, policy)?,
                end,
            ]))
        }
        (None, Some(start), Some(end), None) => {
            let parameter = decided!(algebraic_chord_image_parameter(&start, policy)?, Ok);
            Ok(Classification::Decided([
                start,
                algebraic_constant_point_image(&end, &parameter, policy)?,
            ]))
        }
        (Some(_), None, Some(_), None) => {
            Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
        }
        _ => Err(CurveError::Topology(
            "algebraic chord endpoint normalization was inconsistent".into(),
        )),
    }
}

/// A zero vector cannot define a winding ray. Known nonzero components
/// suffice even if the other component has no decidable sign. Use strict
/// zero tests for unresolved components so an approximate tie cannot
/// invalidate a ray. Leave the direction undecided when necessary.
fn validate_winding_direction(
    x: &Real,
    y: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<()>> {
    use crate::policy::decided_after_work;
    decided!(decided_after_work(()), Ok);
    if x.zero_status() == ZeroKnowledge::NonZero || y.zero_status() == ZeroKnowledge::NonZero {
        return Ok(Classification::Decided(()));
    }
    let strict = policy.strict_counterpart();
    let horizontal = crate::classify::is_zero(x, &strict);
    if horizontal == Some(false) {
        return Ok(decided_after_work(()));
    }
    let vertical = crate::classify::is_zero(y, &strict);
    decided!(decided_after_work(()), Ok);
    match (horizontal, vertical) {
        (_, Some(false)) => Ok(Classification::Decided(())),
        (Some(true), Some(true)) => Err(CurveError::Topology(
            "algebraic-chord winding ray has zero direction".into(),
        )),
        _ => Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
    }
}

impl BezierAlgebraicChordAlgebraicRay2 {
    /// Embed represented coordinates as constants over the selected start parameter.
    fn exact_point_image(
        &self,
        point: &Point2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RationalBezierAlgebraicPointImage2>> {
        decided!(policy.admit_retained_policy(self.policy)?, Ok);
        let parameter = decided!(algebraic_chord_image_parameter(&self.start, policy)?, Ok);
        Ok(Classification::Decided(algebraic_constant_point_image(
            point, &parameter, policy,
        )?))
    }

    /// Prepare endpoint predicates in traversal order, propagating the first unresolved evaluator.
    fn endpoint_predicates<'a>(
        &'a self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<[RationalBezierAlgebraicPointPredicate2<'a>; 2]>> {
        decided!(policy.admit_retained_policy(self.policy)?, Ok);
        let start = decided!(self.start.predicate_evaluator(policy)?, Ok);
        let end = decided!(self.end.predicate_evaluator(policy)?, Ok);
        Ok(Classification::Decided([start, end]))
    }

    /// Sign the projection of each endpoint minus the query onto the supplied side vector.
    pub(crate) fn endpoint_side_signs(
        &self,
        point: &RationalBezierAlgebraicPointPredicate2<'_>,
        side_x: &Real,
        side_y: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<[RealSign; 2]>> {
        let [start, end] = decided!(self.endpoint_predicates(policy)?, Ok);
        let start = decided!(
            signed_algebraic_point_linear_difference(&start, point, side_x, side_y, policy,)?,
            Ok
        );
        let end = decided!(
            signed_algebraic_point_linear_difference(&end, point, side_x, side_y, policy)?,
            Ok
        );
        Ok(Classification::Decided([start, end]))
    }

    /// Check closed-segment membership after embedding the represented query.
    pub(crate) fn contains_exact_point(
        &self,
        point: &Point2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        let point = decided!(self.exact_point_image(point, policy)?, Ok);
        let point = decided!(point.predicate_evaluator(policy)?, Ok);
        self.contains_point(&point, policy)
    }

    /// Require zero oriented area and an inclusive coordinate between the endpoints.
    /// Use the x coordinate when the endpoints differ in x, otherwise use y.
    pub(crate) fn contains_point(
        &self,
        point: &RationalBezierAlgebraicPointPredicate2<'_>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        let [start, end] = decided!(self.endpoint_predicates(policy)?, Ok);
        match algebraic_point_oriented_line_side(&start, &end, point, policy)? {
            Classification::Decided(crate::classify::LineSide::On) => {}
            Classification::Decided(
                crate::classify::LineSide::Left | crate::classify::LineSide::Right,
            ) => return Ok(Classification::Decided(false)),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }

        let one = Real::one();
        let zero = Real::zero();
        let axis =
            match signed_algebraic_point_linear_difference(&end, &start, &one, &zero, policy)? {
                Classification::Decided(RealSign::Positive | RealSign::Negative) => (&one, &zero),
                Classification::Decided(RealSign::Zero) => (&zero, &one),
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            };
        let start_order = decided!(
            algebraic_point_linear_order(&start, point, axis.0, axis.1, policy)?,
            Ok
        );
        let end_order = decided!(
            algebraic_point_linear_order(&end, point, axis.0, axis.1, policy)?,
            Ok
        );
        Ok(Classification::Decided(!matches!(
            (start_order, end_order),
            (std::cmp::Ordering::Less, std::cmp::Ordering::Less)
                | (std::cmp::Ordering::Greater, std::cmp::Ordering::Greater)
        )))
    }

    /// Embed the ray origin and count this segment’s oriented crossing.
    pub(crate) fn forward_ray_winding_delta_from_exact(
        &self,
        point: &Point2,
        direction_x: &Real,
        direction_y: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<i32>> {
        let point = decided!(self.exact_point_image(point, policy)?, Ok);
        let point = decided!(point.predicate_evaluator(policy)?, Ok);
        self.forward_ray_winding_delta(&point, direction_x, direction_y, policy)
    }

    /// Count a half-open crossing of the ray in the supplied nonzero direction.
    /// Opposite sides and traversal determine the signed contribution. A query
    /// on the segment reports boundary uncertainty. Collinearity outside
    /// the segment calls for another direction. A zero vector is invalid.
    pub(crate) fn forward_ray_winding_delta(
        &self,
        point: &RationalBezierAlgebraicPointPredicate2<'_>,
        direction_x: &Real,
        direction_y: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<i32>> {
        let [start, end] = decided!(self.endpoint_predicates(policy)?, Ok);
        decided!(
            validate_winding_direction(direction_x, direction_y, policy)?,
            Ok
        );
        let side_x = -direction_y.clone();
        let side_y = direction_x.clone();
        let start_side = decided!(
            algebraic_point_linear_order(&start, point, &side_x, &side_y, policy)?,
            Ok
        );
        let end_side = decided!(
            algebraic_point_linear_order(&end, point, &side_x, &side_y, policy)?,
            Ok
        );
        if matches!(
            (start_side, end_side),
            (std::cmp::Ordering::Less, std::cmp::Ordering::Less)
                | (std::cmp::Ordering::Greater, std::cmp::Ordering::Greater)
        ) {
            return Ok(Classification::Decided(0));
        }
        let side = decided!(
            algebraic_point_oriented_line_side(&start, &end, point, policy)?,
            Ok
        );
        if side == crate::classify::LineSide::On {
            return match self.contains_point(point, policy)? {
                Classification::Decided(true) => {
                    Ok(Classification::Uncertain(UncertaintyReason::Boundary))
                }
                Classification::Decided(false) => {
                    Ok(Classification::Uncertain(UncertaintyReason::Predicate))
                }
                Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
            };
        }
        Ok(Classification::Decided(
            crate::contour::line_winding_decision(
                start_side != std::cmp::Ordering::Greater,
                end_side == std::cmp::Ordering::Greater,
                side,
            ),
        ))
    }
}

impl BezierAlgebraicChordSupportPredicate2 {
    /// Select the support evaluator for this chord, retaining its traversal for
    /// later queries. A reached work limit prevents publishing a prepared proof.
    fn try_new(
        chord: &BezierAlgebraicChord2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        chord.validate_policy(policy)?;
        decided!(
            crate::policy::classification_after_work(Classification::Decided(())),
            Ok
        );
        let support = chord.retained_support();
        if let Some(line) = support.exact_line() {
            return Ok(crate::policy::classification_after_work(
                Classification::Decided(Self::Exact {
                    chord: chord.clone(),
                    line,
                }),
            ));
        }
        match crate::policy::classification_after_work(support.algebraic_ray_evaluator(policy)?) {
            Classification::Decided(ray) => Ok(Classification::Decided(Self::Algebraic {
                chord: chord.clone(),
                ray,
            })),
            Classification::Uncertain(UncertaintyReason::Unsupported)
                if chord.has_certified_tangent() =>
            {
                Ok(Classification::Decided(Self::CertifiedTangent {
                    chord: chord.clone(),
                }))
            }
            Classification::Uncertain(UncertaintyReason::Unsupported) => {
                Ok(Classification::Decided(Self::RefinedEndpoint {
                    chord: chord.clone(),
                }))
            }
            Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
        }
    }

    /// Classify the query on the infinite supporting line in chord traversal
    /// order. Consume inherited certainty even for a shared endpoint.
    fn oriented_side(
        &self,
        point: &CurvePoint2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<crate::classify::LineSide>> {
        let support_chord = match self {
            Self::Exact { chord, .. }
            | Self::Algebraic { chord, .. }
            | Self::CertifiedTangent { chord }
            | Self::RefinedEndpoint { chord } => chord,
        };
        support_chord.validate_policy(policy)?;
        decided!(
            crate::policy::classification_after_work(
                policy.consume_retained_policy(support_chord.data.policy)
            ),
            Ok
        );
        self.classify_on_support(support_chord, point, policy)
            .map(crate::policy::classification_after_work)
    }

    /// Try retained incidence and determinant proofs before the evaluator's
    /// point-specific fallback. An ordinary decline permits another proof.
    fn classify_on_support(
        &self,
        support_chord: &BezierAlgebraicChord2,
        point: &CurvePoint2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<crate::classify::LineSide>> {
        use crate::policy::optional_predicate;
        if [support_chord.start(), support_chord.end()]
            .into_iter()
            .any(|endpoint| point.shares_storage(endpoint))
        {
            return Ok(Classification::Decided(crate::classify::LineSide::On));
        }
        // Selected point maps can share a joint field even when no individual
        // Cartesian coordinate has been materialized. Use the same determinant
        // authority for chord incidence and circular-arc winding.
        if let Some(side) = decided!(
            optional_predicate(support_chord.joint_field_oriented_side(point, policy)?),
            Ok
        ) {
            return Ok(Classification::Decided(side));
        }
        if let Some(side) = support_chord.retained_procedural_point_side(point, policy)? {
            return Ok(Classification::Decided(side));
        }
        if let Some(direction) = support_chord.certified_axis_direction()
            && let Some(side) = support_chord.axis_oriented_side(point, direction, policy)
            && let Some(side) = decided!(optional_predicate(side), Ok)
        {
            // A retained cardinal support reduces oriented area to one exact
            // coordinate comparison. It is a stronger and smaller authority
            // than the general procedural offset expression, whose source
            // and normalization fields are irrelevant after the cardinal
            // direction has been certified.
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "algebraic-chord-side-kernel",
                "cardinal-coordinate-precedence",
            );
            return Ok(Classification::Decided(side));
        }
        let retained_side = match point {
            CurvePoint2(CurvePointData2::AlgebraicChordPair(point)) => {
                Some(point.oriented_side_to_chord(support_chord, policy))
            }
            CurvePoint2(CurvePointData2::AlgebraicCuspChord(point)) => {
                Some(point.oriented_side_to_chord(support_chord, policy))
            }
            CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(point)) => {
                Some(point.oriented_side_to_chord(support_chord, policy))
            }
            CurvePoint2(CurvePointData2::Exact(_))
            | CurvePoint2(CurvePointData2::Algebraic(_))
            | CurvePoint2(CurvePointData2::AlgebraicChordParallel(_))
            | CurvePoint2(CurvePointData2::AnalyticParallel(_))
            | CurvePoint2(
                CurvePointData2::Similarity(_)
                | CurvePointData2::Endpoint(_)
                | CurvePointData2::Polynomial(_)
                | CurvePointData2::RationalImage(_),
            ) => None,
        };
        let retained_side_was_uncertain = if let Some(side) = retained_side {
            match decided!(optional_predicate(side?), Ok) {
                Some(side) => return Ok(Classification::Decided(side)),
                None => true,
            }
        } else {
            false
        };
        // Structural retained-point incidence is both exact and normally
        // constant-time. Consume it before rebuilding the same point through
        // a represented unit-tangent predicate; selected circle/chord
        // contacts otherwise expand their compact local field merely to
        // rediscover the support that authored them.
        if support_chord.has_certified_tangent() {
            let certified_tangent_side = support_chord.certified_tangent_side(point, policy);
            if let Some(side) = decided!(optional_predicate(certified_tangent_side), Ok) {
                return Ok(Classification::Decided(side));
            }
        }
        if retained_side_was_uncertain {
            return support_chord.oriented_side_by_refinement(point, policy);
        }
        let reverse = |side| match side {
            crate::classify::LineSide::Left => crate::classify::LineSide::Right,
            crate::classify::LineSide::Right => crate::classify::LineSide::Left,
            crate::classify::LineSide::On => crate::classify::LineSide::On,
        };
        let (chord, side) = match self {
            Self::Exact { chord, line } => match point {
                CurvePoint2(CurvePointData2::Exact(point)) => {
                    (chord, line.classify_point_with_policy(point, policy))
                }
                CurvePoint2(CurvePointData2::Algebraic(point)) => {
                    let point = decided!(point.predicate_evaluator(policy)?, Ok);
                    (
                        chord,
                        point.oriented_line_side(line.start(), line.end(), policy)?,
                    )
                }
                CurvePoint2(CurvePointData2::AlgebraicChordPair(point)) => {
                    return point.oriented_side_to_chord(chord, policy);
                }
                CurvePoint2(CurvePointData2::AlgebraicCuspChord(point)) => {
                    return point.oriented_side_to_chord(chord, policy);
                }
                CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(point)) => {
                    return point.oriented_side_to_chord(chord, policy);
                }
                CurvePoint2(CurvePointData2::AlgebraicChordParallel(_)) => {
                    return chord.oriented_side_by_refinement(point, policy);
                }
                CurvePoint2(CurvePointData2::AnalyticParallel(_)) => {
                    return chord.oriented_side_by_refinement(point, policy);
                }
                CurvePoint2(
                    CurvePointData2::Similarity(_)
                    | CurvePointData2::Endpoint(_)
                    | CurvePointData2::Polynomial(_)
                    | CurvePointData2::RationalImage(_),
                ) => {
                    return chord.oriented_side_by_refinement(point, policy);
                }
            },
            Self::Algebraic { chord, ray } => {
                let point = match &point.0 {
                    CurvePointData2::Exact(point) => {
                        decided!(ray.exact_point_image(point, policy)?, Ok)
                    }
                    CurvePointData2::Algebraic(point) => point.clone(),
                    CurvePointData2::AlgebraicChordPair(point) => {
                        return point.oriented_side_to_chord(chord, policy);
                    }
                    CurvePointData2::AlgebraicCuspChord(point) => {
                        return point.oriented_side_to_chord(chord, policy);
                    }
                    CurvePointData2::AlgebraicCuspChordDerived(point) => {
                        return point.oriented_side_to_chord(chord, policy);
                    }
                    CurvePointData2::AlgebraicChordParallel(_)
                    | CurvePointData2::AnalyticParallel(_)
                    | CurvePointData2::Similarity(_)
                    | CurvePointData2::Endpoint(_)
                    | CurvePointData2::Polynomial(_)
                    | CurvePointData2::RationalImage(_) => {
                        return chord.oriented_side_by_refinement(point, policy);
                    }
                };
                let point = decided!(point.predicate_evaluator(policy)?, Ok);
                let [start, end] = decided!(ray.endpoint_predicates(policy)?, Ok);
                (
                    chord,
                    algebraic_point_oriented_line_side(&start, &end, &point, policy)?,
                )
            }
            Self::CertifiedTangent { chord } => {
                return Ok(chord.certified_tangent_side(point, policy));
            }
            Self::RefinedEndpoint { chord } => {
                return chord.oriented_side_by_refinement(point, policy);
            }
        };
        Ok(if chord.retained_support_orientation_is_reversed() {
            side.map(reverse)
        } else {
            side
        })
    }
}

/// Encloses a retained Bezier parameter by its exact value or isolating interval.
fn real_interval_from_parameter(parameter: &BezierParameter2) -> RealInterval {
    match parameter {
        BezierParameter2::Exact(parameter) => RealInterval {
            lower: parameter.clone(),
            upper: parameter.clone(),
        },
        BezierParameter2::Algebraic(parameter) => RealInterval {
            lower: parameter.interval().start().clone(),
            upper: parameter.interval().end().clone(),
        },
    }
}

/// Encloses one coordinate of certified bounds.
fn real_interval_from_axis(bounds: &Aabb2, axis: Axis2) -> RealInterval {
    RealInterval {
        lower: match axis {
            Axis2::X => bounds.min().x(),
            Axis2::Y => bounds.min().y(),
        }
        .clone(),
        upper: match axis {
            Axis2::X => bounds.max().x(),
            Axis2::Y => bounds.max().y(),
        }
        .clone(),
    }
}

/// Encloses a trivariate power-basis polynomial over a parameter box.
fn trivariate_power_basis_interval(
    polynomial: &TrivariatePolynomial,
    first: &RealInterval,
    second: &RealInterval,
    third: &RealInterval,
) -> Option<RealInterval> {
    let mut value = RealInterval {
        lower: Real::zero(),
        upper: Real::zero(),
    };
    for rows in polynomial.coefficients.iter().rev() {
        value = value.multiply(first)?;
        let mut slice = RealInterval {
            lower: Real::zero(),
            upper: Real::zero(),
        };
        for row in rows.iter().rev() {
            slice = slice.multiply(second)?;
            slice = slice.add(&RealInterval::evaluate_power_basis(row, third)?);
        }
        value = value.add(&slice);
    }
    Some(value)
}

/// Encloses a quadrivariate power-basis polynomial over a parameter box.
fn quadrivariate_power_basis_interval(
    polynomial: &DenseTensorPolynomial,
    parameters: [&RealInterval; 4],
) -> Option<RealInterval> {
    let [first, second, third, fourth] = parameters;
    let &[first_count, second_count, third_count, fourth_count] = polynomial.dimensions() else {
        return None;
    };
    let zero = || RealInterval {
        lower: Real::zero(),
        upper: Real::zero(),
    };
    let mut value = zero();
    for first_power in (0..first_count).rev() {
        value = value.multiply(first)?;
        let mut first_slice = zero();
        for second_power in (0..second_count).rev() {
            first_slice = first_slice.multiply(second)?;
            let mut second_slice = zero();
            for third_power in (0..third_count).rev() {
                second_slice = second_slice.multiply(third)?;
                let start =
                    polynomial.storage_index(&[first_power, second_power, third_power, 0])?;
                second_slice = second_slice.add(&RealInterval::evaluate_power_basis(
                    &polynomial.coefficients()[start..start + fourth_count],
                    fourth,
                )?);
            }
            first_slice = first_slice.add(&second_slice);
        }
        value = value.add(&first_slice);
    }
    Some(value)
}

/// Order one retained coordinate against a scalar using conservative boxes.
/// A bounded pass stops after eight steps. A permitted approximate tie
/// requires a final box proved to contain the scalar. Work and storage
/// refusal stop the comparison even if the next box could separate them.
fn retained_bounds_axis_order_to_real(
    mut bounds_at: impl FnMut(usize) -> Classification<Aabb2>,
    axis: Axis2,
    value: &Real,
    policy: &CurveContext,
) -> Classification<std::cmp::Ordering> {
    use crate::policy::{decided_after_work, optional_predicate};
    decided!(decided_after_work(()));
    let mut terminal_overlap = false;
    for refinement_steps in [0, 2, 4, 8, 16, 32, 64, 128, 256, 512] {
        if policy.has_bounded_exact_predicate_budget() && refinement_steps > 8 {
            break;
        }
        let Some(bounds) = decided!(optional_predicate(bounds_at(refinement_steps))) else {
            continue;
        };
        let coordinate = real_interval_from_axis(&bounds, axis);
        let upper = compare_reals(&coordinate.upper, value, &CurveContext::STRICT);
        if upper == Some(std::cmp::Ordering::Less) {
            return decided_after_work(std::cmp::Ordering::Less);
        }
        let lower = compare_reals(&coordinate.lower, value, &CurveContext::STRICT);
        if lower == Some(std::cmp::Ordering::Greater) {
            return decided_after_work(std::cmp::Ordering::Greater);
        }
        if compare_reals(&coordinate.lower, value, &CurveContext::STRICT)
            == Some(std::cmp::Ordering::Equal)
            && compare_reals(&coordinate.upper, value, &CurveContext::STRICT)
                == Some(std::cmp::Ordering::Equal)
        {
            return decided_after_work(std::cmp::Ordering::Equal);
        }
        terminal_overlap = refinement_steps == 512 && lower.is_some() && upper.is_some();
    }
    decided!(decided_after_work(()));
    if terminal_overlap && policy.permits_approximate_512() {
        policy.observe_approximate_512();
        Classification::Decided(std::cmp::Ordering::Equal)
    } else {
        Classification::Uncertain(UncertaintyReason::Ordering)
    }
}

/// Orders two caller-certified incident points in one selected semicircle's
/// retained recursive frame. The oriented cross product of their radial
/// vectors is monotone on the closed half-circle chart. If the caller also
/// certifies that the points differ, an exact nonnegative radial dot rules
/// out the remaining antipodal zero-cross case and makes nonzero-cross sign
/// refinement complete.
fn recursive_projective_incident_point_order(
    first: &CurvePoint2,
    second: &CurvePoint2,
    semicircle: &BezierAlgebraicCuspSemicircle2,
    certify_distinct: impl FnOnce() -> CurveResult<bool>,
    policy: &CurveContext,
) -> CurveResult<Option<Classification<std::cmp::Ordering>>> {
    let first = match recursive_projective_point_source(first, policy)? {
        Classification::Decided(Some(point)) => point,
        Classification::Decided(None) => return Ok(None),
        Classification::Uncertain(reason) => {
            return Ok(Some(Classification::Uncertain(reason)));
        }
    };
    let second = match recursive_projective_point_source(second, policy)? {
        Classification::Decided(Some(point)) => point,
        Classification::Decided(None) => return Ok(None),
        Classification::Uncertain(reason) => {
            return Ok(Some(Classification::Uncertain(reason)));
        }
    };
    let authority = match semicircle.recursive_circle_frame_authority(policy)? {
        Classification::Decided(Some(authority)) => authority,
        Classification::Decided(None) => return Ok(None),
        Classification::Uncertain(reason) => {
            return Ok(Some(Classification::Uncertain(reason)));
        }
    };
    let (authority, [first, second]) =
        match embed_recursive_projective_point_sources(authority, [first, second], policy)? {
            Classification::Decided(Some(embedded)) => embedded,
            Classification::Decided(None) => return Ok(None),
            Classification::Uncertain(reason) => {
                return Ok(Some(Classification::Uncertain(reason)));
            }
        };
    let Some((first_x, first_y, _)) = crate::storage::require_slots(optional_recursive_image(
        first.difference_numerators(&authority.center),
    ))?
    else {
        return Ok(Some(Classification::Uncertain(
            UncertaintyReason::Unsupported,
        )));
    };
    let Some((second_x, second_y, _)) = crate::storage::require_slots(optional_recursive_image(
        second.difference_numerators(&authority.center),
    ))?
    else {
        return Ok(Some(Classification::Uncertain(
            UncertaintyReason::Unsupported,
        )));
    };
    let Some(cross) = crate::storage::require_slots(optional_recursive_image(
        first_x.multiply(&second_y).and_then(|value| {
            first_y
                .multiply(&second_x)
                .and_then(|other| value.subtract(&other))
        }),
    ))?
    else {
        return Ok(Some(Classification::Uncertain(
            UncertaintyReason::Unsupported,
        )));
    };
    let radial_dot = || {
        first_x.multiply(&second_x).and_then(|value| {
            first_y
                .multiply(&second_y)
                .and_then(|other| value.add(&other))
        })
    };
    let cross = if let Some(sign) = match cross.bounded_interval_sign(0..=512) {
        Classification::Decided(sign) => sign,
        Classification::Uncertain(reason) => return Ok(Some(Classification::Uncertain(reason))),
    } {
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "algebraic-circle-incident-point-order",
            "recursive-projective-interval-separated",
        );
        sign
    } else if certify_distinct()? {
        let Some(dot) = crate::storage::require_slots(optional_recursive_image(radial_dot()))?
        else {
            return Ok(Some(Classification::Uncertain(
                UncertaintyReason::Unsupported,
            )));
        };
        // This sign participates in an exact nonzero certificate rather
        // than the final equality predicate. In APPROXIMATE_512, a
        // terminal approximate zero must therefore not be promoted into
        // construction evidence.
        if matches!(
            match dot.bounded_interval_sign(0..=512) {
                Classification::Decided(sign) => sign,
                Classification::Uncertain(reason) =>
                    return Ok(Some(Classification::Uncertain(reason))),
            },
            Some(RealSign::Positive | RealSign::Zero)
        ) {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "algebraic-circle-incident-point-order",
                "recursive-projective-nonzero-certificate",
            );
            match cross.sign_with_nonzero_certificate()? {
                Classification::Decided(sign) => sign,
                Classification::Uncertain(reason) => {
                    return Ok(Some(Classification::Uncertain(reason)));
                }
            }
        } else {
            match cross.sign(policy)? {
                Classification::Decided(sign) => sign,
                Classification::Uncertain(reason) => {
                    return Ok(Some(Classification::Uncertain(reason)));
                }
            }
        }
    } else {
        match cross.sign(policy)? {
            Classification::Decided(sign) => sign,
            Classification::Uncertain(reason) => {
                return Ok(Some(Classification::Uncertain(reason)));
            }
        }
    };
    if cross == RealSign::Zero {
        let Some(dot) = crate::storage::require_slots(optional_recursive_image(radial_dot()))?
        else {
            return Ok(Some(Classification::Uncertain(
                UncertaintyReason::Unsupported,
            )));
        };
        let order = match dot.sign(policy)? {
            Classification::Decided(RealSign::Positive) => {
                Classification::Decided(std::cmp::Ordering::Equal)
            }
            Classification::Decided(RealSign::Negative | RealSign::Zero) => {
                Classification::Uncertain(UncertaintyReason::Boundary)
            }
            Classification::Uncertain(reason) => Classification::Uncertain(reason),
        };
        return Ok(Some(order));
    }
    let follows_traversal = if semicircle.is_clockwise() {
        cross == RealSign::Negative
    } else {
        cross == RealSign::Positive
    };
    Ok(Some(Classification::Decided(if follows_traversal {
        std::cmp::Ordering::Less
    } else {
        std::cmp::Ordering::Greater
    })))
}

/// Signs `|point-center|^2-radius_squared` in the least shared retained
/// field. Squaring the common nonzero denominator preserves the affine sign;
/// selected-root and radical relations remain available to prove exact zero.
fn recursive_projective_point_evidence_circle_residual_sign(
    point: &CurvePoint2,
    center: &CurvePoint2,
    radius_squared: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<RealSign>>> {
    let points = match recursive_projective_evidence_points(&[point, center], policy)? {
        Classification::Decided(Some(points)) => points,
        Classification::Decided(None) => return Ok(Classification::Decided(None)),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    let [point, center]: [BezierRecursiveQuadraticProjectivePoint2; 2] = points
        .try_into()
        .expect("a circle residual retains its point and center");
    let Some(residual) = decided!(
        optional_recursive_image((|| {
            let (dx, dy, denominator) = point.difference_numerators(&center)?;
            dx.square()?
                .add(&dy.square()?)?
                .subtract(&denominator.square()?.scale(radius_squared)?)
        })()),
        Ok
    ) else {
        return Ok(Classification::Decided(None));
    };
    Ok(residual.sign(policy)?.map(Some))
}

/// Signs an oriented area directly in the least shared recursive quadratic
/// tower carried by three retained points. No affine chord parameter axis is
/// needed, so callers with an independent distinctness certificate can avoid
/// constructing one merely to evaluate a determinant.
fn recursive_projective_point_evidence_oriented_side(
    start: &CurvePoint2,
    end: &CurvePoint2,
    point: &CurvePoint2,
    certified_nonzero: bool,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<crate::classify::LineSide>>> {
    let points = match positive_recursive_projective_evidence_points(&[start, end, point], policy)?
    {
        Classification::Decided(Some(points)) => points,
        Classification::Decided(None) => return Ok(Classification::Decided(None)),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    let [start, end, point]: [BezierRecursiveQuadraticProjectivePoint2; 3] = points
        .try_into()
        .expect("a recursive oriented side retains three points");
    Ok(BezierRecursiveQuadraticProjectivePoint2::oriented_side(
        &start,
        &end,
        &point,
        certified_nonzero,
        policy,
    )?
    .map(Some))
}

/// Orders one coordinate of two retained points in their least shared
/// recursive quadratic tower. This is the scalar counterpart of the native
/// oriented-area authority and is especially important for collinear overlap
/// clipping, where independently refined Cartesian boxes cannot certify an
/// exact shared endpoint.
fn recursive_projective_point_evidence_axis_order(
    first: &CurvePoint2,
    second: &CurvePoint2,
    axis: Axis2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<std::cmp::Ordering>>> {
    let points = match positive_recursive_projective_evidence_points(&[first, second], policy)? {
        Classification::Decided(Some(points)) => points,
        Classification::Decided(None) => return Ok(Classification::Decided(None)),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    let [first, second]: [BezierRecursiveQuadraticProjectivePoint2; 2] = points
        .try_into()
        .expect("a recursive coordinate order retains two points");
    Ok(match first.axis_order(&second, axis, policy)? {
        Some(Classification::Decided(order)) => Classification::Decided(Some(order)),
        Some(Classification::Uncertain(reason)) => Classification::Uncertain(reason),
        None => Classification::Decided(None),
    })
}

/// Compares two retained affine points in their least shared recursive field.
///
/// A differing coordinate proves inequality immediately. Equality requires
/// both homogeneous coordinate differences to vanish under the active exact
/// predicate policy; no independently selected Cartesian roots are formed.
pub(crate) fn recursive_projective_point_evidence_equality(
    first: &CurvePoint2,
    second: &CurvePoint2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<bool>>> {
    // These carrier-local boxes retain the construction's point evidence.
    // Consume certified separation before importing a recursive field merely
    // to compare unrelated contacts and re-prove their denominator signs.
    let strict = policy.strict_counterpart();
    for steps in [0, 2, 4, 8] {
        let local = |point| {
            crate::policy::optional_predicate(algebraic_chord_endpoint_local_bounds_refined(
                point, steps, &strict,
            ))
        };
        if let (Some(first), Some(second)) =
            (decided!(local(first), Ok), decided!(local(second), Ok))
            && decided!(
                crate::policy::optional_predicate(first.overlaps_with_policy(&second, &strict)),
                Ok
            ) == Some(false)
        {
            return Ok(Classification::Decided(Some(false)));
        }
    }
    let points = match positive_recursive_projective_evidence_points(&[first, second], policy)? {
        Classification::Decided(Some(points)) => points,
        Classification::Decided(None) => return Ok(Classification::Decided(None)),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    let [first, second]: [BezierRecursiveQuadraticProjectivePoint2; 2] = points
        .try_into()
        .expect("a recursive point equality retains two points");
    for axis in [Axis2::X, Axis2::Y] {
        match first.axis_order(&second, axis, policy)? {
            Some(Classification::Decided(std::cmp::Ordering::Equal)) => {}
            Some(Classification::Decided(
                std::cmp::Ordering::Less | std::cmp::Ordering::Greater,
            )) => return Ok(Classification::Decided(Some(false))),
            Some(Classification::Uncertain(reason)) => {
                return Ok(Classification::Uncertain(reason));
            }
            None => return Ok(Classification::Decided(None)),
        }
    }
    Ok(Classification::Decided(Some(true)))
}

/// Signs an oriented area directly in the shared represented root tensor of
/// three retained points. Like the recursive-projective authority above, this
/// avoids constructing an unrelated affine chord parameter merely to obtain
/// the determinant sign.
fn represented_point_evidence_oriented_side(
    start: &CurvePoint2,
    end: &CurvePoint2,
    point: &CurvePoint2,
    policy: &CurveContext,
) -> CurveResult<Classification<crate::classify::LineSide>> {
    let mut represented = Vec::with_capacity(6);
    for point in [start, end, point] {
        match represented_point_evidence_coordinates(point, policy)? {
            Classification::Decided(coordinates) => represented.extend(coordinates),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
    let (sources, coordinates) = decided!(represented_tensor_coordinates(&represented), Ok);
    let [start_x, start_y, end_x, end_y, point_x, point_y]: [DenseTensorPolynomial; 6] =
        coordinates
            .try_into()
            .expect("a represented oriented-side predicate retains six coordinates");
    let Some(cross) = (|| {
        let direction_x = end_x.subtract(&start_x)?;
        let direction_y = end_y.subtract(&start_y)?;
        let point_x = point_x.subtract(&start_x)?;
        let point_y = point_y.subtract(&start_y)?;
        direction_x
            .multiply(&point_y)?
            .subtract(&direction_y.multiply(&point_x)?)
    })() else {
        return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
    };
    let cross = decided!(
        Classification::from(dense_reduce_selected_root_relations(cross, &sources)),
        Ok
    );
    let cross = decided!(represented_dense_value_refined(&cross, &sources), Ok);
    Ok(match represented_policy_sign(&cross, policy) {
        Classification::Decided(sign) => Classification::Decided(match sign {
            RealSign::Positive => crate::classify::LineSide::Left,
            RealSign::Negative => crate::classify::LineSide::Right,
            RealSign::Zero => crate::classify::LineSide::On,
        }),
        Classification::Uncertain(reason) => Classification::Uncertain(reason),
    })
}

/// Orient a point against the endpoint chord of a validated positive semicircle
/// fragment. Try recursive or represented point evidence for supported cases before
/// constructing the chord with distinctness supplied by the injective chart.
fn selected_circle_endpoint_chord_side(
    start: &CurvePoint2,
    end: &CurvePoint2,
    point: &CurvePoint2,
    certified_circle_incident: bool,
    policy: &CurveContext,
) -> CurveResult<Classification<crate::classify::LineSide>> {
    if certified_circle_incident
        && let CurvePoint2(CurvePointData2::AlgebraicCuspChord(contact)) = point
    {
        let start_separated = contact.contact_support_separates_point(start, policy)?;
        let end_separated = contact.contact_support_separates_point(end, policy)?;
        if start_separated == Classification::Decided(true)
            && end_separated == Classification::Decided(true)
        {
            let recursive =
                recursive_projective_point_evidence_oriented_side(start, end, point, true, policy)?;
            match recursive {
                Classification::Decided(Some(side)) => {
                    return Ok(Classification::Decided(side));
                }
                Classification::Decided(None) | Classification::Uncertain(_) => {}
            }
            if matches!(
                (start, end),
                (
                    CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(_)),
                    CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(_))
                )
            ) {
                let represented =
                    represented_point_evidence_oriented_side(start, end, point, policy)?;
                if let Classification::Decided(side) = represented {
                    return Ok(Classification::Decided(side));
                }
            }
        }
    }
    // Both call sites supply the endpoints of an already-validated positive
    // semicircle fragment. Its strictly ordered local parameter range and
    // injective half-circle chart certify that these points are distinct.
    // Re-running generic multi-field point equality here discards that proof
    // and can leave recursively derived pair endpoints unresolved.
    let chord = decided!(
        BezierAlgebraicChord2::try_new_from_certified_distinct_endpoints(
            start.clone(),
            end.clone(),
            policy,
        )?,
        Ok
    );
    let support = decided!(
        BezierAlgebraicChordSupportPredicate2::try_new(&chord, policy)?,
        Ok
    );
    support.oriented_side(point, policy)
}

/// Reduce the first axis modulo an algebraic selection’s defining polynomial. Leave a
/// scalar selection for subsequent evaluation.
fn reduce_bivariate_in_selected_parameter(
    polynomial: BivariatePolynomial,
    parameter: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<BivariatePolynomial>> {
    match parameter {
        BezierParameter2::Exact(_) => Ok(Classification::Decided(polynomial)),
        BezierParameter2::Algebraic(parameter) => {
            reduce_algebraic_cusp_bivariate(polynomial, parameter, policy)
        }
    }
}

/// Reduce both coefficients of the radical expression when the retained parameter is
/// algebraic. Preserve the original expression for an exact scalar.
fn reduce_radical_expression_in_selected_parameter(
    expression: BezierAlgebraicCuspTwoTermExpression2,
    parameter: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierAlgebraicCuspTwoTermExpression2>> {
    match parameter {
        BezierParameter2::Exact(_) => Ok(Classification::Decided(expression)),
        BezierParameter2::Algebraic(parameter) => {
            reduce_algebraic_cusp_radical_expression(expression, parameter, policy)
        }
    }
}

/// Reduce the product, center, candidate and rational coefficients in the same retained
/// field. Stop at the first undecided reduction.
fn reduce_two_normal_expression_in_selected_parameter(
    expression: BezierParallelTwoNormalExpression2,
    parameter: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierParallelTwoNormalExpression2>> {
    let reduce = |polynomial| reduce_bivariate_in_selected_parameter(polynomial, parameter, policy);
    let product = decided!(reduce(expression.product)?, Ok);
    let center = decided!(reduce(expression.center)?, Ok);
    let candidate = decided!(reduce(expression.candidate)?, Ok);
    let rational = decided!(reduce(expression.rational)?, Ok);
    Ok(Classification::Decided(
        BezierParallelTwoNormalExpression2 {
            product,
            center,
            candidate,
            rational,
        },
    ))
}

/// Proves whether every target-parameter coefficient of
/// `rational + radical * sqrt(radicand)` vanishes in one selected algebraic
/// center field. The radicand is constant in the target parameter and is
/// positive at the selected center.
fn algebraic_selected_square_root_polynomial_is_identically_zero(
    rational: &BivariatePolynomial,
    radical: &BivariatePolynomial,
    radicand: &BivariatePolynomial,
    retained: &BezierAlgebraicParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<bool>> {
    let speed = decided!(
        coefficient_storage(bivariate_specialize_second(radicand, &Real::zero())),
        Ok
    );
    if *radicand != bivariate_outer_product(&speed, &[Real::one()])? {
        return Err(CurveError::Topology(
            "a selected-center speed unexpectedly depended on the target parameter".into(),
        ));
    }
    let retained = BezierParameter2::Algebraic(retained.clone());
    match signed_coefficients_at_parameter(&speed, &retained, policy)? {
        Classification::Decided(RealSign::Positive) => {}
        Classification::Decided(RealSign::Zero) => {
            return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
        }
        Classification::Decided(RealSign::Negative) => {
            return Err(CurveError::Topology(
                "a selected-center squared speed was negative".into(),
            ));
        }
        Classification::Uncertain(reason) => {
            return Ok(Classification::Uncertain(reason));
        }
    }
    let coefficient_count = rational
        .coefficients
        .iter()
        .chain(&radical.coefficients)
        .map(Vec::len)
        .max()
        .unwrap_or(0);
    for power in 0..coefficient_count {
        let rational = decided!(
            coefficient_storage(bivariate_second_parameter_coefficient(rational, power)),
            Ok
        );
        let radical = decided!(
            coefficient_storage(bivariate_second_parameter_coefficient(radical, power)),
            Ok
        );
        let rational_sign = decided!(
            signed_coefficients_at_parameter(&rational, &retained, policy)?,
            Ok
        );
        let radical_sign = decided!(
            signed_coefficients_at_parameter(&radical, &retained, policy)?,
            Ok
        );
        let coefficient_sign = match (rational_sign, radical_sign) {
            (RealSign::Zero, sign) | (sign, RealSign::Zero) => sign,
            (first, second) if first == second => first,
            _ => {
                let magnitude = polynomial_subtract(
                    &polynomial_multiply(&rational, &rational),
                    &polynomial_multiply(&polynomial_multiply(&radical, &radical), &speed),
                );
                match signed_coefficients_at_parameter(&magnitude, &retained, policy)? {
                    Classification::Decided(RealSign::Positive) => rational_sign,
                    Classification::Decided(RealSign::Negative) => radical_sign,
                    Classification::Decided(RealSign::Zero) => RealSign::Zero,
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
        };
        if coefficient_sign != RealSign::Zero {
            return Ok(Classification::Decided(false));
        }
    }
    Ok(Classification::Decided(true))
}

/// Scale only the radical coefficient by the selected branch sign. A zero branch removes
/// the radical at a coalesced solution.
fn algebraic_cusp_branched_expression(
    expression: &BezierAlgebraicCuspTwoTermExpression2,
    branch: i8,
) -> BezierAlgebraicCuspTwoTermExpression2 {
    debug_assert!((-1..=1).contains(&branch));
    BezierAlgebraicCuspTwoTermExpression2 {
        rational: expression.rational.clone(),
        radical: bivariate_scale(expression.radical.clone(), &Real::from(branch)),
    }
}

/// Signs `A + B sqrt(K)` at two independently selected algebraic cusp roots.
/// Callers supply `K > 0` whenever `B` is nonzero; tangent branches multiply
/// `B` by zero before entering this helper. Opposite signs are resolved by the
/// exact comparison `A^2 - B^2 K`, reduced in both local fields before replay.
fn algebraic_cusp_correlated_square_root_sum_sign(
    incidence: &BivariatePolynomial,
    expression: &BezierAlgebraicCuspTwoTermExpression2,
    radicand: &BivariatePolynomial,
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    algebraic_cusp_correlated_square_root_sum_sign_impl(
        incidence,
        expression,
        radicand,
        first_parameter,
        second_parameter,
        false,
        policy,
    )
}

/// Signs a square-root expression after the parameter pair has already been
/// certified on `incidence`. This is the construction-owning counterpart to
/// the generic correlated replay and avoids recounting the selected fiber when
/// the squared magnitude reduces back to the relation that produced the pair.
fn algebraic_cusp_selected_square_root_sum_sign(
    incidence: &BivariatePolynomial,
    expression: &BezierAlgebraicCuspTwoTermExpression2,
    radicand: &BivariatePolynomial,
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    algebraic_cusp_correlated_square_root_sum_sign_impl(
        incidence,
        expression,
        radicand,
        first_parameter,
        second_parameter,
        true,
        policy,
    )
}

/// Sign the rational and radical terms using the correlated pair. Reuse a certified
/// incidence as zero and compare squared magnitudes only for opposing signs, reducing in
/// both fields when available.
#[allow(clippy::too_many_arguments)]
fn algebraic_cusp_correlated_square_root_sum_sign_impl(
    incidence: &BivariatePolynomial,
    expression: &BezierAlgebraicCuspTwoTermExpression2,
    radicand: &BivariatePolynomial,
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
    incidence_is_certified: bool,
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    let sign = |polynomial: &BivariatePolynomial| {
        if incidence_is_certified && polynomial == incidence {
            return Ok(Classification::Decided(RealSign::Zero));
        }
        algebraic_selected_correlated_predicate_sign(
            incidence,
            polynomial,
            first_parameter,
            second_parameter,
            policy,
        )
    };
    let rational = decided!(sign(&expression.rational)?, Ok);
    let radical = decided!(sign(&expression.radical)?, Ok);
    two_term_sign(rational, radical, || {
        let magnitude = bivariate_subtract(
            &bivariate_multiply(&expression.rational, &expression.rational),
            &bivariate_multiply(
                &bivariate_multiply(&expression.radical, &expression.radical),
                radicand,
            ),
        );
        let magnitude =
            if let (BezierParameter2::Algebraic(first), BezierParameter2::Algebraic(second)) =
                (first_parameter, second_parameter)
            {
                decided!(
                    bivariate_reduce_parameter_polynomials(
                        &magnitude,
                        first.polynomial(),
                        second.polynomial(),
                        policy,
                    )?,
                    Ok
                )
            } else {
                magnitude
            };
        sign(&magnitude)
    })
}

/// Signs `A + B sqrt(K)` at three retained selected roots without forming a
/// primitive element. Opposite term signs reduce to the exact trivariate
/// predicate `A^2 - B^2 K`; the shared three-root predicate engine owns the
/// STRICT/APPROXIMATE_512 terminal decision.
fn algebraic_cusp_trivariate_square_root_sum_sign(
    expression: &SquareRootExpression<TrivariatePolynomial>,
    radicand: &TrivariatePolynomial,
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
    third_parameter: &BezierParameter2,
    branch: i8,
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    algebraic_cusp_trivariate_square_root_components_sign(
        &expression.rational,
        &expression.radical,
        radicand,
        first_parameter,
        second_parameter,
        third_parameter,
        branch,
        policy,
    )
}

/// Signs one authored radical incidence whose squared projection produced the
/// supplied third-axis candidate.  A transverse Poincare--Miranda certificate
/// proves exact zero before the generic three-field signer attempts to
/// rediscover the resultant correlation by factorization.
fn algebraic_cusp_projected_trivariate_square_root_sum_sign(
    expression: &SquareRootExpression<TrivariatePolynomial>,
    radicand: &TrivariatePolynomial,
    projected_incidence: &TrivariatePolynomial,
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
    third_parameter: &BezierParameter2,
    branch: i8,
    projected_root_certified: bool,
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    algebraic_cusp_trivariate_square_root_components_sign_internal(
        &expression.rational,
        &expression.radical,
        radicand,
        Some(projected_incidence),
        projected_root_certified,
        first_parameter,
        second_parameter,
        third_parameter,
        branch,
        policy,
    )
}

/// Sign a single radical over three selected parameters without a
/// projected incidence certificate. Branch zero keeps only the rational
/// term and the two other branches orient the radical coefficient.
fn algebraic_cusp_trivariate_square_root_components_sign(
    rational_term: &TrivariatePolynomial,
    radical_term: &TrivariatePolynomial,
    radicand: &TrivariatePolynomial,
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
    third_parameter: &BezierParameter2,
    branch: i8,
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    algebraic_cusp_trivariate_square_root_components_sign_internal(
        rational_term,
        radical_term,
        radicand,
        None,
        false,
        first_parameter,
        second_parameter,
        third_parameter,
        branch,
        policy,
    )
}

/// Try isolator bounds before the general three-root sign engine.
/// A certified projected norm root still needs the requested sheet.
/// For an unproved candidate, use available incidence tests or sign the
/// magnitude difference under strict policy first. Propagate refusal
/// when no permitted decision or coefficient layout is available.
#[allow(clippy::too_many_arguments)]
fn algebraic_cusp_trivariate_square_root_components_sign_internal(
    rational_term: &TrivariatePolynomial,
    radical_term: &TrivariatePolynomial,
    radicand: &TrivariatePolynomial,
    projected_incidence: Option<&TrivariatePolynomial>,
    projected_root_certified: bool,
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
    third_parameter: &BezierParameter2,
    branch: i8,
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    debug_assert!((-1..=1).contains(&branch));
    // Most authored terms and their squared magnitude separate on the direct
    // product isolator.  Take that division-free exact path before invoking
    // the general three-field factor/sign engine; high-degree norm candidates
    // otherwise make even ordinary nonzero conjugate terms unnecessarily
    // expensive to classify.
    let bounded_rational = decided!(
        trivariate_parameter_triple_bounded_box_sign(
            rational_term,
            first_parameter,
            second_parameter,
            third_parameter,
            64,
        )?,
        Ok
    );
    if branch == 0 {
        if let Some(sign) = bounded_rational {
            return Ok(Classification::Decided(sign));
        }
    } else {
        let bounded_radical = decided!(
            trivariate_parameter_triple_bounded_box_sign(
                radical_term,
                first_parameter,
                second_parameter,
                third_parameter,
                64,
            )?,
            Ok
        )
        .map(|sign| {
            if branch < 0 {
                match sign {
                    RealSign::Negative => RealSign::Positive,
                    RealSign::Zero => RealSign::Zero,
                    RealSign::Positive => RealSign::Negative,
                }
            } else {
                sign
            }
        });
        if let (Some(rational), Some(radical)) = (bounded_rational, bounded_radical) {
            // A certified root of the norm projection proves that either the
            // authored pair sheet or its conjugate vanishes. Once both term
            // signs are known, equal signs select the nonzero authored sheet
            // and opposite signs select its exact zero. Do not construct and
            // bound the already-certified squared magnitude merely to recover
            // the same branch decision.
            if projected_root_certified {
                debug_assert!(projected_incidence.is_some());
                return Ok(Classification::Decided(if rational == radical {
                    rational
                } else {
                    RealSign::Zero
                }));
            }
            if rational == radical {
                return Ok(Classification::Decided(rational));
            }
            let radical_squared = decided!(
                Classification::from(radical_term.multiply(radical_term)),
                Ok
            );
            let magnitude = decided!(
                Classification::from(TrivariatePolynomial::sum_products(&[
                    (rational_term, rational_term, false),
                    (&radical_squared, radicand, true),
                ])),
                Ok
            );
            if let Some(sign) = decided!(
                trivariate_parameter_triple_bounded_box_sign(
                    &magnitude,
                    first_parameter,
                    second_parameter,
                    third_parameter,
                    64,
                )?,
                Ok
            ) {
                return Ok(Classification::Decided(match sign {
                    RealSign::Positive => rational,
                    RealSign::Negative => radical,
                    RealSign::Zero => unreachable!("a strict Bernstein box sign is nonzero"),
                }));
            }
        }
    }
    // A certified zero of A^2-B^2*K needs only the exact signs of A and
    // branch*B to select the authored square-root sheet.  Independent
    // isolator boxes usually separate those nonzero terms quickly, whereas
    // the general three-field signer may construct a local algebraic field
    // merely to rediscover their correlation with the projected root.
    if projected_root_certified && branch != 0 {
        let rational = decided!(
            trivariate_parameter_triple_bounded_box_sign(
                rational_term,
                first_parameter,
                second_parameter,
                third_parameter,
                64,
            )?,
            Ok
        );
        let radical = decided!(
            trivariate_parameter_triple_bounded_box_sign(
                radical_term,
                first_parameter,
                second_parameter,
                third_parameter,
                64,
            )?,
            Ok
        )
        .map(|sign| {
            if branch < 0 {
                match sign {
                    RealSign::Negative => RealSign::Positive,
                    RealSign::Zero => RealSign::Zero,
                    RealSign::Positive => RealSign::Negative,
                }
            } else {
                sign
            }
        });
        if let (Some(rational), Some(radical)) = (rational, radical) {
            return Ok(Classification::Decided(if rational == radical {
                rational
            } else {
                RealSign::Zero
            }));
        }
        // At a certified norm root, either authored term vanishing forces
        // the complete radical sum to vanish: A=0 gives B^2*K=0, while B=0
        // gives A^2=0.  Detect this common geometric case (for example a
        // shared circle-pair endpoint) with the constrained selected-pair
        // authority instead of asking the generic signer to build a local
        // three-root field twice.
        for term in [rational_term, radical_term] {
            if projected_selected_trivariate_candidate_has_subresultant_root(
                term,
                first_parameter,
                second_parameter,
                third_parameter,
                policy,
            )? == Classification::Decided(true)
            {
                return Ok(Classification::Decided(RealSign::Zero));
            }
        }
    }
    let sign = |polynomial: &TrivariatePolynomial| {
        trivariate_parameter_triple_sign_by_refinement(
            polynomial,
            first_parameter,
            second_parameter,
            third_parameter,
            policy,
        )
    };
    let rational = decided!(sign(rational_term)?, Ok);
    let radical = if branch == 0 {
        RealSign::Zero
    } else {
        match sign(radical_term)? {
            Classification::Decided(sign) => {
                if branch < 0 {
                    match sign {
                        RealSign::Negative => RealSign::Positive,
                        RealSign::Zero => RealSign::Zero,
                        RealSign::Positive => RealSign::Negative,
                    }
                } else {
                    sign
                }
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    };
    match (rational, radical) {
        (RealSign::Zero, sign) | (sign, RealSign::Zero) => {
            return Ok(Classification::Decided(sign));
        }
        (first, second) if first == second => {
            return Ok(Classification::Decided(first));
        }
        _ => {}
    }
    if projected_root_certified {
        debug_assert!(projected_incidence.is_some());
        return Ok(Classification::Decided(RealSign::Zero));
    }
    if let Some(projected_incidence) = projected_incidence
        && projected_selected_trivariate_candidate_has_box_root(
            projected_incidence,
            first_parameter,
            second_parameter,
            third_parameter,
            8,
        )?
    {
        return Ok(Classification::Decided(RealSign::Zero));
    }
    if let Some(projected_incidence) = projected_incidence
        && let Some(sign) = decided!(
            trivariate_parameter_triple_bounded_box_sign(
                projected_incidence,
                first_parameter,
                second_parameter,
                third_parameter,
                16,
            )?,
            Ok
        )
    {
        return Ok(Classification::Decided(match sign {
            RealSign::Positive => rational,
            RealSign::Negative => radical,
            RealSign::Zero => unreachable!("a strict Bernstein box sign is nonzero"),
        }));
    }
    if let Some(projected_incidence) = projected_incidence {
        match projected_selected_trivariate_candidate_has_subresultant_root(
            projected_incidence,
            first_parameter,
            second_parameter,
            third_parameter,
            policy,
        )? {
            Classification::Decided(true) => {
                return Ok(Classification::Decided(RealSign::Zero));
            }
            Classification::Decided(false) => {}
            Classification::Uncertain(_) => {
                // Preserve the historical complete transverse authority when
                // the symbolic backend exceeds a supported degree or
                // coefficient domain. Even roots normally avoid this path
                // because the subresultant proof decides them first.
                if projected_selected_trivariate_candidate_has_box_root(
                    projected_incidence,
                    first_parameter,
                    second_parameter,
                    third_parameter,
                    512,
                )? {
                    return Ok(Classification::Decided(RealSign::Zero));
                }
            }
        }
    }
    let radical_squared = decided!(
        Classification::from(radical_term.multiply(radical_term)),
        Ok
    );
    let magnitude = decided!(
        Classification::from(TrivariatePolynomial::sum_products(&[
            (rational_term, rational_term, false),
            (&radical_squared, radicand, true),
        ])),
        Ok
    );
    let strict = policy.strict_counterpart();
    let strict_magnitude = trivariate_parameter_triple_sign_by_refinement(
        &magnitude,
        first_parameter,
        second_parameter,
        third_parameter,
        &strict,
    )?;
    Ok(match strict_magnitude {
        Classification::Decided(RealSign::Positive) => Classification::Decided(rational),
        Classification::Decided(RealSign::Negative) => Classification::Decided(radical),
        Classification::Decided(RealSign::Zero) => Classification::Decided(RealSign::Zero),
        Classification::Uncertain(reason) => {
            if policy.permits_approximate_512() {
                match sign(&magnitude)? {
                    Classification::Decided(RealSign::Positive) => {
                        Classification::Decided(rational)
                    }
                    Classification::Decided(RealSign::Negative) => Classification::Decided(radical),
                    Classification::Decided(RealSign::Zero) => {
                        Classification::Decided(RealSign::Zero)
                    }
                    Classification::Uncertain(reason) => Classification::Uncertain(reason),
                }
            } else {
                Classification::Uncertain(reason)
            }
        }
    })
}

/// Check a projected candidate on the chosen pair branch with its projection evidence
/// and optional precomputed norm. Distinguish certified projection membership from a
/// root still requiring verification.
#[allow(clippy::too_many_arguments)]
fn algebraic_cusp_projected_trivariate_two_square_root_sum_sign(
    expression: &TwoSquareRootExpression<TrivariatePolynomial>,
    candidate_norm: Option<&SquareRootExpression<TrivariatePolynomial>>,
    pair_discriminant: &TrivariatePolynomial,
    candidate_speed_squared: &TrivariatePolynomial,
    projected_incidence: &TrivariatePolynomial,
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
    third_parameter: &BezierParameter2,
    branch: i8,
    projected_root_certified: bool,
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    algebraic_cusp_trivariate_two_square_root_sum_sign_internal(
        expression,
        candidate_norm,
        pair_discriminant,
        candidate_speed_squared,
        Some(projected_incidence),
        projected_root_certified,
        first_parameter,
        second_parameter,
        third_parameter,
        branch,
        policy,
    )
}

/// Sign the two-radical expression at three selected parameters without assuming a
/// projection relation or a vanishing norm.
#[allow(clippy::too_many_arguments)]
fn algebraic_cusp_trivariate_two_square_root_sum_sign(
    expression: &TwoSquareRootExpression<TrivariatePolynomial>,
    pair_discriminant: &TrivariatePolynomial,
    candidate_speed_squared: &TrivariatePolynomial,
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
    third_parameter: &BezierParameter2,
    branch: i8,
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    algebraic_cusp_trivariate_two_square_root_sum_sign_internal(
        expression,
        None,
        pair_discriminant,
        candidate_speed_squared,
        None,
        false,
        first_parameter,
        second_parameter,
        third_parameter,
        branch,
        policy,
    )
}

/// Group terms by the candidate speed radical. For projected roots inspect the retained
/// pair norm first to reject conjugate sheets. Resolve opposite signs by exact squared
/// magnitudes, preserving uncertainty when a required norm cannot be formed.
#[allow(clippy::too_many_arguments)]
fn algebraic_cusp_trivariate_two_square_root_sum_sign_internal(
    expression: &TwoSquareRootExpression<TrivariatePolynomial>,
    candidate_norm: Option<&SquareRootExpression<TrivariatePolynomial>>,
    pair_discriminant: &TrivariatePolynomial,
    candidate_speed_squared: &TrivariatePolynomial,
    projected_incidence: Option<&TrivariatePolynomial>,
    projected_root_certified: bool,
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
    third_parameter: &BezierParameter2,
    branch: i8,
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    let pair_sign = |rational: &TrivariatePolynomial, radical: &TrivariatePolynomial| {
        algebraic_cusp_trivariate_square_root_components_sign(
            rational,
            radical,
            pair_discriminant,
            first_parameter,
            second_parameter,
            third_parameter,
            branch,
            policy,
        )
    };
    // At a root produced by the complete two-radical norm, inspect the
    // retained pair norm first. Conjugate target-speed or pair sheets are
    // thereby rejected after signing only the dominant group; signing both
    // groups up front can construct a large local field for an irrelevant
    // conjugate term of an even projection root.
    if let Some(projected_incidence) = projected_incidence {
        let owned_norm;
        let norm = if let Some(norm) = candidate_norm {
            norm
        } else {
            let norm = decided!(
                Classification::from(
                    expression.second_norm(pair_discriminant, candidate_speed_squared)
                ),
                Ok
            );
            owned_norm = norm;
            &owned_norm
        };
        let magnitude = algebraic_cusp_projected_trivariate_square_root_sum_sign(
            norm,
            pair_discriminant,
            projected_incidence,
            first_parameter,
            second_parameter,
            third_parameter,
            branch,
            projected_root_certified,
            policy,
        )?;
        match magnitude {
            Classification::Decided(RealSign::Positive) => {
                return pair_sign(&expression.rational, &expression.first);
            }
            Classification::Decided(RealSign::Negative) => {
                return pair_sign(&expression.second, &expression.product);
            }
            Classification::Decided(RealSign::Zero) => {
                let retained = decided!(pair_sign(&expression.rational, &expression.first)?, Ok);
                let candidate = decided!(pair_sign(&expression.second, &expression.product)?, Ok);
                return Ok(Classification::Decided(match (retained, candidate) {
                    (RealSign::Zero, sign) | (sign, RealSign::Zero) => sign,
                    (first, second) if first == second => first,
                    _ => RealSign::Zero,
                }));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
    let retained = decided!(pair_sign(&expression.rational, &expression.first)?, Ok);
    let candidate = decided!(pair_sign(&expression.second, &expression.product)?, Ok);
    match (retained, candidate) {
        (RealSign::Zero, sign) | (sign, RealSign::Zero) => {
            return Ok(Classification::Decided(sign));
        }
        (first, second) if first == second => {
            return Ok(Classification::Decided(first));
        }
        _ => {}
    }

    let norm = decided!(
        Classification::from(expression.second_norm(pair_discriminant, candidate_speed_squared)),
        Ok
    );
    let magnitude = if let Some(projected_incidence) = projected_incidence {
        algebraic_cusp_projected_trivariate_square_root_sum_sign(
            &norm,
            pair_discriminant,
            projected_incidence,
            first_parameter,
            second_parameter,
            third_parameter,
            branch,
            projected_root_certified,
            policy,
        )?
    } else {
        algebraic_cusp_trivariate_square_root_sum_sign(
            &norm,
            pair_discriminant,
            first_parameter,
            second_parameter,
            third_parameter,
            branch,
            policy,
        )?
    };
    Ok(match magnitude {
        Classification::Decided(RealSign::Positive) => Classification::Decided(retained),
        Classification::Decided(RealSign::Negative) => Classification::Decided(candidate),
        Classification::Decided(RealSign::Zero) => Classification::Decided(RealSign::Zero),
        Classification::Uncertain(reason) => Classification::Uncertain(reason),
    })
}

/// Take the remainder in the first coordinate modulo the cusp polynomial, retaining the
/// free second coordinate and forwarding reduction failures.
fn reduce_algebraic_cusp_bivariate(
    polynomial: BivariatePolynomial,
    cusp: &BezierAlgebraicParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<BivariatePolynomial>> {
    bivariate_reduce_axis(
        &polynomial,
        cusp.polynomial(),
        CurveResultantParameter::First,
        policy,
    )
}

/// Reduce the rational coefficient and then the radical multiplier modulo the same cusp
/// polynomial. Both reductions must succeed before returning a new expression.
fn reduce_algebraic_cusp_radical_expression(
    expression: BezierAlgebraicCuspTwoTermExpression2,
    cusp: &BezierAlgebraicParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierAlgebraicCuspTwoTermExpression2>> {
    let rational = decided!(
        reduce_algebraic_cusp_bivariate(expression.rational, cusp, policy)?,
        Ok
    );
    let radical = decided!(
        reduce_algebraic_cusp_bivariate(expression.radical, cusp, policy)?,
        Ok
    );
    Ok(Classification::Decided(
        BezierAlgebraicCuspTwoTermExpression2 { rational, radical },
    ))
}

/// Complete exact parameter evidence for incidence on an analytic parallel.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum BezierParallelIncidence2 {
    /// Every defined parameter satisfies the incidence query.
    EntireCurve,
    /// The complete ordered set of represented or isolated algebraic parameters.
    Parameters(
        /// All isolated parameters in the source chart. An empty list certifies absence
        /// of a contact.
        Vec<BezierParameter2>,
    ),
}

impl PartialEq for BezierParallel2 {
    /// Match the structural source and signed distance, with shared allocation as a
    /// shortcut. Different parameterizations of one image can compare unequal.
    fn eq(&self, other: &Self) -> bool {
        triomphe::Arc::ptr_eq(&self.data, &other.data)
            || (self.source() == other.source() && self.data.distance == other.data.distance)
    }
}

/// Bound the degree on a retained resultant axis before interpolating parallel contact
/// and common-factor projections.
const MAX_PARALLEL_INTERSECTION_RESULTANT_DEGREE: usize = 128;

/// Resultant settings for exact common-factor removal inside parallel-pair
/// factor searches.
const PARALLEL_FACTOR_RESULTANT_CONFIG: CurveIntersectionResultantConfig =
    CurveIntersectionResultantConfig {
        min_precision: PARALLEL_INTERSECTION_RESULTANT_PRECISION,
        max_resultant_degree: MAX_PARALLEL_INTERSECTION_RESULTANT_DEGREE,
    };
/// Cap retained-axis interpolation degree in the fixed-distance resultant path. Larger
/// projections need another representation or an explicit blocker.
const MAX_FIXED_DISTANCE_RESULTANT_DEGREE: usize = 256;
/// Degree threshold for the bounded selected-fiber quotient calculation before other
/// projection strategies are considered.
const MAX_SELECTED_FIBER_QUOTIENT_DEGREE: usize = 8;
/// Set the quotient threshold for fixed-distance centers. Higher-degree selected centers
/// use local fiber isolation to avoid forming a global norm.
const MAX_FIXED_DISTANCE_QUOTIENT_DEGREE: usize = 10;
/// Initial limit on the fiber degree in selected polynomial-image projection. A degree
/// decline may trigger the larger continuation.
const MAX_SELECTED_FIBER_POLYNOMIAL_IMAGE_FIBER_DEGREE: usize = 16;
/// Limit the retained variable degree for the initial selected-fiber image calculation.
const MAX_SELECTED_FIBER_POLYNOMIAL_IMAGE_RETAINED_DEGREE: usize = 9;
/// Bound the projected image degree estimate in the initial polynomial-image projection
/// configuration.
const MAX_SELECTED_FIBER_POLYNOMIAL_IMAGE_DEGREE: usize = 32;
/// Build a global image schedule only when the product of the local image and retained
/// root degrees fits this threshold. Otherwise request the local relation.
const MAX_SELECTED_FIBER_GLOBAL_IMAGE_SCHEDULE_DEGREE: usize = 64;
/// Use direct norm isolation up to this degree. Larger projected polynomials use the
/// selected-parameter path to restrict the root search.
const MAX_DIRECT_SELECTED_NORM_ISOLATION_DEGREE: usize = 64;
/// For unit-range pair projection with an independent first axis and an algebraic second
/// parameter, switch to selected norm isolation above this degree.
const MAX_DIRECT_SELECTED_PAIR_NORM_ISOLATION_DEGREE: usize = 16;
/// Fast coefficient-refinement precision for parallel resultants before unresolved
/// predicates enter the strict decision sequence.
const PARALLEL_INTERSECTION_RESULTANT_PRECISION: i32 = -128;

/// Certifies finiteness or regularity on the actual closed scalar range.
/// A strict hull suffices. If the enclosure still contains zero, reserve
/// a copy of the power row and clip isolated roots against the original
/// endpoints. Storage refusal cannot certify a pole or its absence.
pub(crate) fn polynomial_is_nonzero_on_parameter_range(
    coefficients: &[Real],
    range: &CurveParameterRange2,
    policy: &CurveContext,
) -> CurveResult<Classification<bool>> {
    crate::policy::classify_result_with_work(|| {
        // Constant weights need no endpoint envelope or root reconstruction.
        if coefficients
            .iter()
            .skip(1)
            .all(|coefficient| coefficient.zero_status() == hyperreal::ZeroKnowledge::Zero)
        {
            match coefficients
                .first()
                .map(|value| real_sign(value, &policy.strict_counterpart()))
            {
                None | Some(Some(RealSign::Zero)) => return Ok(Classification::Decided(false)),
                Some(Some(RealSign::Positive | RealSign::Negative)) => {
                    return Ok(Classification::Decided(true));
                }
                Some(None) => {}
            }
        }
        if decided!(
            strict_polynomial_sign_on_curve_region_range(coefficients, range, policy)?,
            Ok
        )
        .is_some()
        {
            return Ok(Classification::Decided(true));
        }
        policy.strict_predicate_pass(|| {
            let row = decided!(crate::storage::copy(coefficients), Ok);
            let polynomial = match polynomial_from_coefficients(row, policy)? {
                Classification::Decided(Some(polynomial)) => polynomial,
                Classification::Decided(None) => return Ok(Classification::Decided(false)),
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            };
            Ok(CurveParameterDomain2::new(range, None)
                .finite_roots(&polynomial, policy)?
                .map(|roots| roots.is_empty()))
        })
    })
}

/// Certify a strict sign over the whole retained cell from a Bernstein enclosure.
///
/// The cell endpoints may remain ordinary algebraic, selected-fiber, or
/// recursive-projective scalars. Their refined rational envelopes contain the
/// complete authored range. A Bernstein convex hull that lies strictly on one
/// side of zero therefore excludes every root without materializing either
/// endpoint or square-free factoring a whole-source polynomial. If the hull
/// still contains zero after the scheduled refinements, the caller can isolate
/// roots. Work and storage failures stop the proof; equal endpoints are invalid.
fn strict_polynomial_sign_on_curve_region_range(
    coefficients: &[Real],
    range: &CurveParameterRange2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<RealSign>>> {
    let decision = policy.strict_predicate_pass(|| -> CurveResult<_> {
        let strict = policy;
        let order = decided!(range.start().cmp_by_refinement(range.end(), strict)?, Ok);
        if order.is_eq() {
            return Err(CurveError::InvalidBezierRange);
        }
        let mut start_refinement = range
            .start()
            .as_bezier_parameter()
            .map(|parameter| BezierParameterRefinement2::new(parameter, strict));
        let mut end_refinement = range
            .end()
            .as_bezier_parameter()
            .map(|parameter| BezierParameterRefinement2::new(parameter, strict));
        // This is only a cheap accelerator for the complete polynomial-root
        // kernel below. Keep the proof budget bounded: a root on or extremely
        // near an endpoint can never produce a strict interval sign, and deep
        // speculative bisection makes the fallback strictly more expensive.
        for (steps, precision) in [(0, -32), (2, -64), (4, -96), (8, -128), (16, -192)] {
            let start = match start_refinement.as_mut() {
                Some(refinement) => {
                    CurveParameter2::from(decided!(refinement.refine_to(steps)?, Ok).clone())
                }
                None => match range.start().refined_for_finite_envelope(steps, strict)? {
                    Classification::Decided(parameter) => parameter,
                    Classification::Uncertain(reason) if reason.is_resource_failure() => {
                        return Ok(Classification::Uncertain(reason));
                    }
                    Classification::Uncertain(_) => continue,
                },
            };
            let end = match end_refinement.as_mut() {
                Some(refinement) => {
                    CurveParameter2::from(decided!(refinement.refine_to(steps)?, Ok).clone())
                }
                None => match range.end().refined_for_finite_envelope(steps, strict)? {
                    Classification::Decided(parameter) => parameter,
                    Classification::Uncertain(reason) if reason.is_resource_failure() => {
                        return Ok(Classification::Uncertain(reason));
                    }
                    Classification::Uncertain(_) => continue,
                },
            };
            let (Some(start), Some(end)) =
                (start.finite_envelope_bounds(), end.finite_envelope_bounds())
            else {
                return Ok(Classification::Decided(None));
            };
            let (lower, upper) = match order {
                std::cmp::Ordering::Less => (start.0, end.1),
                std::cmp::Ordering::Greater => (end.0, start.1),
                std::cmp::Ordering::Equal => unreachable!("the range order was validated"),
            };
            let Some([lower, upper]) = coefficients_value_interval_on_real_interval(
                coefficients,
                lower,
                upper,
                precision,
            )?
            else {
                continue;
            };
            let lower = Real::new(lower);
            let upper = Real::new(upper);
            if compare_reals(&lower, &Real::zero(), strict) == Some(std::cmp::Ordering::Greater) {
                return Ok(Classification::Decided(Some(RealSign::Positive)));
            }
            if compare_reals(&upper, &Real::zero(), strict) == Some(std::cmp::Ordering::Less) {
                return Ok(Classification::Decided(Some(RealSign::Negative)));
            }
        }
        Ok(Classification::Decided(None))
    })?;
    Ok(crate::policy::optional_specialization(decision))
}

/// Isolate the nonzero polynomial's roots in the finite trim and optional incident
/// ray, retaining parameters in the original source chart.
fn polynomial_roots_in_parameter_domain(
    polynomial: &BezierParameterPolynomial,
    domain: CurveParameterDomain2<'_>,
    policy: &CurveContext,
) -> CurveResult<Classification<Vec<BezierParameter2>>> {
    Ok(
        match selected_axis_parameters_in_domain(domain, policy, |axis| {
            Ok(axis
                .isolate(polynomial, policy)?
                .map(BezierAlgebraicFiberProjection2::Parameters))
        })? {
            Classification::Decided(BezierAlgebraicFiberProjection2::Parameters(parameters)) => {
                Classification::Decided(parameters)
            }
            Classification::Decided(_) => unreachable!("a nonzero polynomial has isolated roots"),
            Classification::Uncertain(reason) => Classification::Uncertain(reason),
        },
    )
}

/// Find the simultaneous zeros of two ascending power-basis equations. A
/// structurally nonzero constant excludes every parameter, independently of the
/// other equation's degree. Two zero equations cover the entire domain.
/// Otherwise isolate the remaining polynomial or their common divisor.
fn common_polynomial_roots(
    first: Vec<Real>,
    second: Vec<Real>,
    domain: CurveParameterDomain2<'_>,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierParallelIncidence2>> {
    crate::policy::classify_result_with_work(|| {
        let first = polynomial_trim_structural_zeros(first);
        let second = polynomial_trim_structural_zeros(second);
        if [first.as_slice(), second.as_slice()].into_iter().any(
            |row| matches!(row, [constant] if constant.zero_status() == ZeroKnowledge::NonZero),
        ) {
            return Ok(Classification::Decided(
                BezierParallelIncidence2::Parameters(Vec::new()),
            ));
        }
        let first = decided!(polynomial_from_coefficients(first, policy)?, Ok);
        let second = decided!(polynomial_from_coefficients(second, policy)?, Ok);
        let polynomial = match (first, second) {
            (None, None) => {
                return Ok(Classification::Decided(
                    BezierParallelIncidence2::EntireCurve,
                ));
            }
            (Some(polynomial), None) | (None, Some(polynomial)) => polynomial,
            (Some(first), Some(second)) => {
                match first.greatest_common_divisor_with_policy(&second, policy)? {
                    Classification::Decided(Some(polynomial)) => polynomial,
                    Classification::Decided(None) => {
                        return Ok(Classification::Decided(
                            BezierParallelIncidence2::Parameters(Vec::new()),
                        ));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
        };
        Ok(
            match polynomial_roots_in_parameter_domain(&polynomial, domain, policy)? {
                Classification::Decided(parameters) => {
                    Classification::Decided(BezierParallelIncidence2::Parameters(parameters))
                }
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            },
        )
    })
}

/// Select the nearest barrier strictly beyond the anchor in the given direction.
/// Each polynomial contributes its first directed root, if any. Unresolved root
/// isolation or ordering propagates to the caller.
fn first_incident_ray_polynomial_root(
    polynomials: &[&BezierParameterPolynomial],
    anchor: &Real,
    direction: BezierParameterRayDirection2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<BezierParameter2>>> {
    crate::policy::classify_result_with_work(|| {
        let mut first: Option<BezierParameter2> = None;
        for polynomial in polynomials {
            let roots = decided!(
                polynomial.isolate_incident_ray_roots_with_policy(anchor, direction, policy)?,
                Ok
            );
            let Some(candidate) = roots.into_iter().next() else {
                continue;
            };
            let Some(retained) = first.as_ref() else {
                first = Some(candidate);
                continue;
            };
            let ordering = decided!(
                candidate.cmp_by_refinement_with_policy(retained, policy)?,
                Ok
            );
            let candidate_is_nearer = match direction {
                BezierParameterRayDirection2::Decreasing => ordering == std::cmp::Ordering::Greater,
                BezierParameterRayDirection2::Increasing => ordering == std::cmp::Ordering::Less,
            };
            if candidate_is_nearer {
                first = Some(candidate);
            }
        }
        Ok(Classification::Decided(first))
    })
}

/// Prepare the optional source weight and required squared tangent speed for
/// root isolation. An identically zero polynomial leaves no regular chart.
fn regular_barrier_polynomials(
    weight_coefficients: Option<&[Real]>,
    speed_squared: &[Real],
    policy: &CurveContext,
) -> CurveResult<Classification<(Option<BezierParameterPolynomial>, BezierParameterPolynomial)>> {
    let weight = match weight_coefficients
        .map(|weight| polynomial_from_coefficients(weight.to_vec(), policy))
        .transpose()?
    {
        Some(Classification::Decided(Some(weight))) => Some(weight),
        Some(Classification::Decided(None)) => {
            return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
        }
        Some(Classification::Uncertain(reason)) => {
            return Ok(Classification::Uncertain(reason));
        }
        None => None,
    };
    let speed = match polynomial_from_coefficients(speed_squared.to_vec(), policy)? {
        Classification::Decided(Some(speed)) => speed,
        Classification::Decided(None) => {
            return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
        }
        Classification::Uncertain(reason) => {
            return Ok(Classification::Uncertain(reason));
        }
    };
    Ok(Classification::Decided((weight, speed)))
}

/// Finite search enclosure and scalar origin of an incident source ray.
struct BezierIncidentRayAnchor2 {
    /// Regular isolator covering the gap from the selected endpoint to the ray.
    adjacent_interval: Option<BezierParameterInterval>,
    /// Exact scalar at the directional edge of that enclosure, or the endpoint itself.
    represented_anchor: Real,
}

/// Certifies a regular enclosure beyond a retained scalar endpoint without
/// projecting its selected fiber or recursive field into a global scalar.
/// The directional enclosure boundary is a scheduling anchor; its complete
/// interval retains the bridge back to the exact authored endpoint.
fn retained_incident_ray_regular_anchor_from_polynomials(
    weight_coefficients: Option<&[Real]>,
    speed_squared: &[Real],
    endpoint: &CurveParameter2,
    direction: BezierParameterRayDirection2,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierIncidentRayAnchor2>> {
    let unit_weight = [Real::one()];
    let weight = weight_coefficients.unwrap_or(&unit_weight);
    let retained_sign = |coefficients: &[Real]| {
        policy.strict_predicate_pass(|| endpoint.polynomial_sign(coefficients, policy))
    };
    match retained_sign(weight)? {
        Classification::Decided(RealSign::Positive | RealSign::Negative) => {}
        Classification::Decided(RealSign::Zero) => {
            return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
        }
        Classification::Uncertain(reason) => {
            return Ok(Classification::Uncertain(reason));
        }
    }
    match retained_sign(speed_squared)? {
        Classification::Decided(RealSign::Positive) => {}
        Classification::Decided(RealSign::Zero) => {
            return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
        }
        Classification::Decided(RealSign::Negative) => {
            return Err(CurveError::Topology(
                "parallel source speed squared was certified negative".into(),
            ));
        }
        Classification::Uncertain(reason) => {
            return Ok(Classification::Uncertain(reason));
        }
    }

    let strict_interval_sign = |coefficients: &[Real],
                                lower: &Real,
                                upper: &Real,
                                precision|
     -> CurveResult<Option<RealSign>> {
        let Some([lower, upper]) =
            coefficients_value_interval_on_real_interval(coefficients, lower, upper, precision)?
        else {
            return Ok(None);
        };
        let lower = Real::new(lower);
        let upper = Real::new(upper);
        Ok(
            if compare_reals(&lower, &Real::zero(), &CurveContext::STRICT)
                == Some(std::cmp::Ordering::Greater)
            {
                Some(RealSign::Positive)
            } else if compare_reals(&upper, &Real::zero(), &CurveContext::STRICT)
                == Some(std::cmp::Ordering::Less)
            {
                Some(RealSign::Negative)
            } else {
                None
            },
        )
    };
    let mut retained_bridge = None;
    for (steps, precision) in [
        (0, -32),
        (2, -64),
        (4, -96),
        (8, -128),
        (16, -192),
        (32, -256),
        (64, -384),
        (128, -512),
        (256, -768),
        (512, -1024),
    ] {
        let refined = match policy
            .strict_predicate_pass(|| endpoint.refined_for_finite_envelope(steps, policy))?
        {
            Classification::Decided(refined) => refined,
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                return Ok(Classification::Uncertain(reason));
            }
            Classification::Uncertain(_) => continue,
        };
        let Some((lower, upper)) = refined.finite_envelope_bounds() else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
        if strict_interval_sign(weight, lower, upper, precision)?.is_none()
            || strict_interval_sign(speed_squared, lower, upper, precision)?
                != Some(RealSign::Positive)
        {
            continue;
        }
        // The endpoint may belong to an exterior affine chart. Regularity
        // has already certified this entire bridge; only its ordering matters.
        let interval = match BezierParameterInterval::try_new_with_policy(
            lower.clone(),
            upper.clone(),
            &CurveContext::STRICT,
        )? {
            Classification::Decided(interval) => interval,
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                return Ok(Classification::Uncertain(reason));
            }
            Classification::Uncertain(_) => continue,
        };
        let anchor = match direction {
            BezierParameterRayDirection2::Decreasing => lower.clone(),
            BezierParameterRayDirection2::Increasing => upper.clone(),
        };
        retained_bridge = Some((anchor, interval));
        break;
    }
    let Some((anchor, bridge)) = retained_bridge else {
        return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
    };
    Ok(Classification::Decided(BezierIncidentRayAnchor2 {
        adjacent_interval: Some(bridge),
        represented_anchor: anchor,
    }))
}

/// Finds a represented point in the same regular affine cell immediately
/// beyond one algebraic endpoint.
///
/// Exact nonvanishing at the selected endpoint is certified first. Its
/// isolator is then refined until neither the source weight nor tangent-speed
/// polynomial has a root anywhere in that isolator. The directional interval
/// boundary is consequently a safe represented chart anchor, while the whole
/// interval remains available to isolate the small selected-fiber piece
/// between the true endpoint and that chart.
fn algebraic_incident_ray_regular_anchor_from_polynomials(
    weight_coefficients: Option<&[Real]>,
    speed_squared: &[Real],
    endpoint: &BezierAlgebraicParameter2,
    direction: BezierParameterRayDirection2,
) -> CurveResult<Classification<BezierIncidentRayAnchor2>> {
    let strict = &CurveContext::STRICT;
    let (weight, speed) = decided!(
        regular_barrier_polynomials(weight_coefficients, speed_squared, strict)?,
        Ok
    );
    let endpoint_parameter = BezierParameter2::Algebraic(endpoint.clone());
    if let Some(weight) = weight.as_ref() {
        match signed_coefficients_at_parameter(weight.coefficients(), &endpoint_parameter, strict)?
        {
            Classification::Decided(RealSign::Positive | RealSign::Negative) => {}
            Classification::Decided(RealSign::Zero) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
    match signed_coefficients_at_parameter(speed.coefficients(), &endpoint_parameter, strict)? {
        Classification::Decided(RealSign::Positive) => {}
        Classification::Decided(RealSign::Zero) => {
            return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
        }
        Classification::Decided(RealSign::Negative) => {
            return Err(CurveError::Topology(
                "Bezier tangent squared norm was certified negative".into(),
            ));
        }
        Classification::Uncertain(reason) => {
            return Ok(Classification::Uncertain(reason));
        }
    }

    let mut refined = endpoint_parameter;
    loop {
        let interval = match &refined {
            BezierParameter2::Exact(anchor) => {
                return Ok(Classification::Decided(BezierIncidentRayAnchor2 {
                    adjacent_interval: None,
                    represented_anchor: anchor.clone(),
                }));
            }
            BezierParameter2::Algebraic(parameter) => parameter.interval().clone(),
        };
        let mut rootless = true;
        for polynomial in std::iter::once(&speed).chain(weight.as_ref()) {
            match crate::policy::classification_after_work(
                polynomial.is_rootless_on_closed_interval(&interval, strict)?,
            ) {
                Classification::Decided(true) => {}
                Classification::Uncertain(reason) if reason.is_resource_failure() => {
                    return Ok(Classification::Uncertain(reason));
                }
                Classification::Decided(false) | Classification::Uncertain(_) => {
                    rootless = false;
                    break;
                }
            }
        }
        if rootless {
            let represented_anchor = match direction {
                BezierParameterRayDirection2::Decreasing => interval.start().clone(),
                BezierParameterRayDirection2::Increasing => interval.end().clone(),
            };
            return Ok(Classification::Decided(BezierIncidentRayAnchor2 {
                adjacent_interval: Some(interval),
                represented_anchor,
            }));
        }
        let next = decided!(refined.clone().refined_isolating_interval(1, strict)?, Ok);
        if hypersolve::work_budget::exhaustion().is_some() {
            return Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
        }
        if next == refined {
            return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
        }
        refined = next;
    }
}

/// Stop at the nearest weight or speed root in the chosen direction. A pole
/// at the anchor blocks construction. A stationary finite anchor is itself
/// the excluded barrier and therefore has an empty open extension.
fn regular_incident_ray_barrier_from_polynomials(
    weight_coefficients: Option<&[Real]>,
    speed_squared: &[Real],
    anchor: &Real,
    direction: BezierParameterRayDirection2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<BezierParameter2>>> {
    let (weight, speed) = decided!(
        regular_barrier_polynomials(weight_coefficients, speed_squared, policy)?,
        Ok
    );
    if let Some(weight) = weight.as_ref() {
        match real_sign(&weight.evaluate(anchor), policy) {
            Some(RealSign::Positive | RealSign::Negative) => {}
            Some(RealSign::Zero) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        }
    }
    match real_sign(&speed.evaluate(anchor), policy) {
        Some(RealSign::Positive) => {}
        Some(RealSign::Zero) => {
            // An authored stationary endpoint already is the first speed
            // barrier. Its extension is empty; contacts in the finite source
            // domain remain available with their own one-sided frames.
            return Ok(Classification::Decided(Some(BezierParameter2::Exact(
                anchor.clone(),
            ))));
        }
        Some(RealSign::Negative) => {
            return Err(CurveError::Topology(
                "Bezier tangent squared norm was certified negative".into(),
            ));
        }
        None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
    }
    let mut polynomials = vec![&speed];
    if let Some(weight) = weight.as_ref() {
        polynomials.push(weight);
    }
    first_incident_ray_polynomial_root(&polynomials, anchor, direction, policy)
}

/// Keep the initial run of ray-ordered roots strictly before the first barrier,
/// excluding the barrier itself. With no barrier keep the entire list. Return no partial
/// prefix on refusal.
fn retain_parameters_before_incident_barrier(
    mut parameters: Vec<BezierParameter2>,
    barrier: Option<&BezierParameter2>,
    direction: BezierParameterRayDirection2,
    policy: &CurveContext,
) -> CurveResult<Classification<Vec<BezierParameter2>>> {
    crate::policy::classify_result_with_work(|| {
        let Some(barrier) = barrier else {
            return Ok(Classification::Decided(parameters));
        };
        let mut count = 0;
        for parameter in &parameters {
            decided!(crate::policy::decided_after_work(()), Ok);
            let ordering = decided!(
                parameter.cmp_by_refinement_with_policy(barrier, policy)?,
                Ok
            );
            let before = match direction {
                BezierParameterRayDirection2::Decreasing => ordering == std::cmp::Ordering::Greater,
                BezierParameterRayDirection2::Increasing => ordering == std::cmp::Ordering::Less,
            };
            if !before {
                break;
            }
            count += 1;
        }
        parameters.truncate(count);
        Ok(Classification::Decided(parameters))
    })
}

/// Use the first nonzero derivative of a nonzero polynomial at the anchor. Reverse
/// odd-order signs on a decreasing ray and stop if work or the coefficient sign is
/// unresolved.
fn polynomial_incident_anchor_sign(
    polynomial: &BezierParameterPolynomial,
    anchor: &Real,
    direction: BezierParameterRayDirection2,
    policy: &CurveContext,
) -> Classification<RealSign> {
    crate::policy::classify_with_work(|| {
        let mut coefficients = Cow::Borrowed(polynomial.coefficients());
        let direction_sign = match direction {
            BezierParameterRayDirection2::Decreasing => RealSign::Negative,
            BezierParameterRayDirection2::Increasing => RealSign::Positive,
        };
        let mut derivative_order = 0_usize;
        loop {
            decided!(crate::policy::decided_after_work(()));
            match real_sign(&Real::eval_poly(&coefficients, anchor), policy) {
                Some(RealSign::Zero) => {}
                Some(sign @ (RealSign::Positive | RealSign::Negative)) => {
                    return Classification::Decided(
                        if direction_sign == RealSign::Negative
                            && !derivative_order.is_multiple_of(2)
                        {
                            match sign {
                                RealSign::Positive => RealSign::Negative,
                                RealSign::Negative => RealSign::Positive,
                                RealSign::Zero => unreachable!("the incident germ sign is nonzero"),
                            }
                        } else {
                            sign
                        },
                    );
                }
                None => return Classification::Uncertain(UncertaintyReason::RealSign),
            }
            if coefficients.len() == 1 {
                unreachable!("a normalized parameter polynomial is nonzero");
            }
            coefficients = Cow::Owned(decided!(coefficient_storage(polynomial_derivative(
                &coefficients
            ))));
            derivative_order += 1;
        }
    })
}

/// Recognize a strict sign change. A zero endpoint alone cannot certify a crossing.
const fn real_signs_are_opposite(first: RealSign, second: RealSign) -> bool {
    matches!(
        (first, second),
        (RealSign::Positive, RealSign::Negative) | (RealSign::Negative, RealSign::Positive)
    )
}

/// Sign the oriented line between an isolated root and the next root
/// or ordered trim boundary on the requested side. Use the retained
/// scalar chart even when the boundary has no Bézier representation.
/// Only an untrimmed unit endpoint permits an exterior germ probe.
fn parallel_line_neighbor_sign(
    parallel: &BezierParallel2,
    line: &LineSeg2,
    certified_direction: Option<(&Real, &Real)>,
    roots: &[BezierParameter2],
    root_index: usize,
    after: bool,
    tangent_field: Option<&BezierAnalyticParallelTangentField2>,
    boundaries: Option<[&CurveParameter2; 2]>,
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    let root = &roots[root_index];
    let unit;
    let boundary = match boundaries {
        Some(pair) => pair[usize::from(after)],
        None => {
            unit = CurveParameter2::from(if after { Real::one() } else { Real::zero() });
            &unit
        }
    };
    let root_parameter = CurveParameter2::from(root.clone());
    let boundary_order = decided!(root_parameter.cmp_by_refinement(boundary, policy)?, Ok);
    let has_interior_side = if after {
        boundary_order == std::cmp::Ordering::Less
    } else {
        boundary_order == std::cmp::Ordering::Greater
    };
    let sample = if has_interior_side {
        let neighbor = if after {
            roots.get(root_index + 1)
        } else {
            root_index.checked_sub(1).map(|index| &roots[index])
        };
        let sample = if let Some(neighbor) = neighbor.or_else(|| boundary.as_bezier_parameter()) {
            if after {
                root.strict_scalar_between_ordered(neighbor, policy)?
            } else {
                neighbor.strict_scalar_between_ordered(root, policy)?
            }
        } else if after {
            root_parameter.strict_scalar_between_ordered(boundary, policy)?
        } else {
            boundary.strict_scalar_between_ordered(&root_parameter, policy)?
        };
        decided!(sample, Ok)
    } else if boundary_order == std::cmp::Ordering::Equal && boundaries.is_none() {
        let mut step = (Real::one() / Real::from(2_u8))?;
        loop {
            let sample = if after {
                Real::one() + &step
            } else {
                -step.clone()
            };
            match signed_parallel_linear_projection_at_parameter(
                parallel,
                &BezierParameter2::Exact(sample),
                line,
                certified_direction,
                true,
                tangent_field,
                policy,
            )? {
                Classification::Decided(RealSign::Zero) => {
                    step = (step / Real::from(2_u8))?;
                }
                decided => return Ok(decided),
            }
        }
    } else if boundary_order.is_eq() {
        return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
    } else {
        return Err(CurveError::Topology(
            "parallel supporting-line root lies outside the queried range".into(),
        ));
    };

    match signed_parallel_linear_projection_at_parameter(
        parallel,
        &BezierParameter2::Exact(sample),
        line,
        certified_direction,
        true,
        tangent_field,
        policy,
    )? {
        Classification::Decided(RealSign::Zero) => {
            Ok(Classification::Uncertain(UncertaintyReason::Boundary))
        }
        decided => Ok(decided),
    }
}

/// Sign the projection from the line origin along its direction or, for a side test,
/// across it. Restore the weight sign and compare squared magnitudes only for opposing
/// source and normal terms. Reject poles and nonzero offsets without a usable tangent.
fn signed_parallel_linear_projection_at_parameter(
    parallel: &BezierParallel2,
    parameter: &BezierParameter2,
    line: &LineSeg2,
    certified_direction: Option<(&Real, &Real)>,
    oriented_side: bool,
    tangent_field: Option<&BezierAnalyticParallelTangentField2>,
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    let source = parallel.source_power_basis()?;
    let differential = parallel.differential()?;
    let (tangent_x, tangent_y) = tangent_field
        .map(|field| (&field.x[..], &field.y[..]))
        .unwrap_or((&differential.tangent_x, &differential.tangent_y));
    let weight = source
        .weight
        .map_or_else(|| vec![Real::one()], ToOwned::to_owned);
    let weighted_origin_x = polynomial_scale(&weight, line.start().x());
    let weighted_origin_y = polynomial_scale(&weight, line.start().y());
    let delta_x = polynomial_subtract(source.x_numerator, &weighted_origin_x);
    let delta_y = polynomial_subtract(source.y_numerator, &weighted_origin_y);
    let (direction_x, direction_y) = certified_direction.map_or_else(
        || line.delta(),
        |(direction_x, direction_y)| (direction_x.clone(), direction_y.clone()),
    );
    let source_projection = if oriented_side {
        polynomial_subtract(
            &polynomial_scale(&delta_y, &direction_x),
            &polynomial_scale(&delta_x, &direction_y),
        )
    } else {
        polynomial_add(
            &polynomial_scale(&delta_x, &direction_x),
            &polynomial_scale(&delta_y, &direction_y),
        )
    };
    let weight_sign = match signed_coefficients_at_parameter(&weight, parameter, policy)? {
        Classification::Decided(sign @ (RealSign::Positive | RealSign::Negative)) => sign,
        Classification::Decided(RealSign::Zero) => {
            return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
        }
        Classification::Uncertain(reason) => {
            return Ok(Classification::Uncertain(reason));
        }
    };
    let source_sign = decided!(
        signed_coefficients_at_parameter(&source_projection, parameter, policy)?,
        Ok
    );
    if real_sign(parallel.distance(), policy) == Some(RealSign::Zero) {
        return Ok(Classification::Decided(product_sign(
            source_sign,
            weight_sign,
        )));
    }

    let normal_projection = if oriented_side {
        polynomial_add(
            &polynomial_scale(tangent_x, &direction_x),
            &polynomial_scale(tangent_y, &direction_y),
        )
    } else {
        polynomial_subtract(
            &polynomial_scale(tangent_x, &direction_y),
            &polynomial_scale(tangent_y, &direction_x),
        )
    };
    let normal_projection = polynomial_multiply(
        &polynomial_scale(&normal_projection, parallel.distance()),
        &weight,
    );
    let normal_sign = decided!(
        signed_coefficients_at_parameter(&normal_projection, parameter, policy)?,
        Ok
    );
    let speed_squared = polynomial_add(
        &polynomial_multiply(tangent_x, tangent_x),
        &polynomial_multiply(tangent_y, tangent_y),
    );
    match signed_coefficients_at_parameter(&speed_squared, parameter, policy)? {
        Classification::Decided(RealSign::Positive) => {}
        Classification::Decided(RealSign::Zero) => {
            return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
        }
        Classification::Decided(RealSign::Negative) => {
            return Err(CurveError::Topology(
                "parallel tangent squared norm was certified negative".into(),
            ));
        }
        Classification::Uncertain(reason) => {
            return Ok(Classification::Uncertain(reason));
        }
    }

    let radical_sum_sign = match (source_sign, normal_sign) {
        (RealSign::Zero, sign) | (sign, RealSign::Zero) => sign,
        (first, second) if first == second => first,
        (source_sign, normal_sign) => {
            let squared_difference = polynomial_subtract(
                &polynomial_multiply(
                    &polynomial_multiply(&source_projection, &source_projection),
                    &speed_squared,
                ),
                &polynomial_multiply(&normal_projection, &normal_projection),
            );
            match signed_coefficients_at_parameter(&squared_difference, parameter, policy)? {
                Classification::Decided(RealSign::Positive) => source_sign,
                Classification::Decided(RealSign::Negative) => normal_sign,
                Classification::Decided(RealSign::Zero) => RealSign::Zero,
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
    };
    Ok(Classification::Decided(product_sign(
        radical_sum_sign,
        weight_sign,
    )))
}

/// The derivative of a positive-leading circle/line quadratic has the root
/// branch sign.  The retained tangent-cross convention reverses that sign and
/// then applies the authored circle traversal.
const fn recursive_circle_contact_tangent_cross_sign(
    quadratic_branch: i8,
    turn_sign: RealSign,
) -> RealSign {
    match quadratic_branch {
        -1 => turn_sign,
        0 => RealSign::Zero,
        1 => match turn_sign {
            RealSign::Negative => RealSign::Positive,
            RealSign::Positive => RealSign::Negative,
            RealSign::Zero => unreachable!(),
        },
        _ => unreachable!(),
    }
}

/// Signs one affine predicate at both roots of a positive-leading recursive
/// quadratic without eagerly adjoining the root radical.  A geometric pair
/// of endpoint-side predicates is preferred for the product because it keeps
/// exact diameter tangencies structural; the coefficient identity remains
/// the complete fallback for arbitrary affine predicates.
fn recursive_quadratic_affine_predicate_root_signs(
    a: &RecursiveQuadraticValue,
    b: &RecursiveQuadraticValue,
    c: &RecursiveQuadraticValue,
    discriminant_sign: RealSign,
    constant: &RecursiveQuadraticValue,
    slope: &RecursiveQuadraticValue,
    geometric_product_factors: Option<&[RecursiveQuadraticValue; 2]>,
) -> CurveResult<Option<[RealSign; 2]>> {
    let decided_sign = |value: &RecursiveQuadraticValue| -> CurveResult<Option<RealSign>> {
        Ok(match value.sign(&CurveContext::STRICT)? {
            Classification::Decided(sign) => Some(sign),
            Classification::Uncertain(_) => None,
        })
    };
    let Some(sum) = crate::storage::require_slots(optional_recursive_image(
        a.multiply(constant)
            .and_then(|sum| sum.scale(&Real::from(2_i8)))
            .and_then(|sum| b.multiply(slope).and_then(|other| sum.subtract(&other))),
    ))?
    else {
        return Ok(None);
    };
    if discriminant_sign == RealSign::Zero {
        let Some(sum_sign) = decided_sign(&sum)? else {
            return Ok(None);
        };
        return Ok(Some([sum_sign; 2]));
    }
    let geometric_product_sign = if let Some(factors) = geometric_product_factors
        && let Some(product) = crate::storage::require_slots(optional_recursive_image(
            factors[0].multiply(&factors[1]),
        ))? {
        decided_sign(&product)?
    } else {
        None
    };
    let product_sign = if let Some(sign) = geometric_product_sign {
        sign
    } else {
        let Some(product) = crate::storage::require_slots(optional_recursive_image((|| {
            let product = a.multiply(&constant.square()?)?;
            let product = product.subtract(&b.multiply(&constant.multiply(slope)?)?)?;
            product.add(&c.multiply(&slope.square()?)?)
        })()))?
        else {
            return Ok(None);
        };
        let Some(sign) = decided_sign(&product)? else {
            return Ok(None);
        };
        sign
    };
    let nonzero_sign = |value: &RecursiveQuadraticValue| -> CurveResult<Option<RealSign>> {
        Ok(match value.sign_with_nonzero_certificate()? {
            Classification::Decided(sign) => Some(sign),
            Classification::Uncertain(_) => None,
        })
    };
    let (sum_sign, slope_sign) = match product_sign {
        // Equal nonzero root signs make their sum nonzero.
        RealSign::Positive => {
            let Some(sum_sign) = nonzero_sign(&sum)? else {
                return Ok(None);
            };
            (sum_sign, RealSign::Zero)
        }
        // Opposite nonzero root signs require a nonzero affine slope; its
        // sign orders the two quadratic branches.
        RealSign::Negative => {
            let Some(slope_sign) = nonzero_sign(slope)? else {
                return Ok(None);
            };
            (RealSign::Zero, slope_sign)
        }
        RealSign::Zero => {
            let (Some(sum_sign), Some(slope_sign)) = (decided_sign(&sum)?, decided_sign(slope)?)
            else {
                return Ok(None);
            };
            (sum_sign, slope_sign)
        }
    };
    Ok(quadratic_affine_root_signs(
        discriminant_sign,
        product_sign,
        sum_sign,
        slope_sign,
    ))
}

/// Signs an affine predicate at the `-sqrt(discriminant)` and
/// `+sqrt(discriminant)` roots of a positive-leading quadratic. `product` is
/// the predicate-value product, `sum` its value sum multiplied by the positive
/// leading coefficient, and `slope` the affine predicate slope.
const fn quadratic_affine_root_signs(
    discriminant: RealSign,
    product: RealSign,
    sum: RealSign,
    slope: RealSign,
) -> Option<[RealSign; 2]> {
    if matches!(discriminant, RealSign::Negative) {
        return None;
    }
    if matches!(discriminant, RealSign::Zero) {
        return Some([sum, sum]);
    }
    match product {
        RealSign::Positive => match sum {
            RealSign::Negative => Some([RealSign::Negative; 2]),
            RealSign::Positive => Some([RealSign::Positive; 2]),
            RealSign::Zero => None,
        },
        RealSign::Negative => match slope {
            RealSign::Negative => Some([RealSign::Positive, RealSign::Negative]),
            RealSign::Positive => Some([RealSign::Negative, RealSign::Positive]),
            RealSign::Zero => None,
        },
        RealSign::Zero => match (slope, sum) {
            (RealSign::Negative, RealSign::Negative) => Some([RealSign::Zero, RealSign::Negative]),
            (RealSign::Negative, RealSign::Positive) => Some([RealSign::Positive, RealSign::Zero]),
            (RealSign::Positive, RealSign::Negative) => Some([RealSign::Negative, RealSign::Zero]),
            (RealSign::Positive, RealSign::Positive) => Some([RealSign::Zero, RealSign::Positive]),
            (RealSign::Zero, RealSign::Zero) => Some([RealSign::Zero; 2]),
            _ => None,
        },
    }
}

#[cfg(test)]
pub(crate) use conversion_tests::{
    recursively_line_contact_radial_half, selected_fiber_chord_pair,
};

#[cfg(test)]
mod conversion_tests;

#[cfg(test)]
mod regression_tests;

#[cfg(test)]
mod k06_selected_field_bench;

/// Share per-thread request counts and targeted refusals with library tests.
#[cfg(test)]
pub(crate) use k06_selected_field_bench::{
    allocations, matching_rows, refuse_comparison_row, refuse_matching_row,
};

/// Signs a two-term sum from the signs of its terms.
///
/// The sum is decided directly when either sign is zero or both agree.
/// Otherwise the terms have opposite signs, and `dominance` decides which
/// one has the larger magnitude: positive selects `first`, negative selects
/// `second`, and zero means the sum is exactly zero. The callers pass the
/// sign of `A^2 S - B^2` for `A + B/sqrt(S)`, or of `A^2 - B^2 S` for
/// `A + B sqrt(S)`.
///
/// `dominance` runs only when it is needed, and after both term signs were
/// decided, so the order of sign evaluations is the one the callers wrote.
pub(in crate::bezier_offset) fn two_term_sign(
    first: RealSign,
    second: RealSign,
    dominance: impl FnOnce() -> CurveResult<Classification<RealSign>>,
) -> CurveResult<Classification<RealSign>> {
    match (first, second) {
        (RealSign::Zero, sign) | (sign, RealSign::Zero) => {
            return Ok(Classification::Decided(sign));
        }
        (first, second) if first == second => {
            return Ok(Classification::Decided(first));
        }
        _ => {}
    }
    Ok(match dominance()? {
        Classification::Decided(RealSign::Positive) => Classification::Decided(first),
        Classification::Decided(RealSign::Negative) => Classification::Decided(second),
        Classification::Decided(RealSign::Zero) => Classification::Decided(RealSign::Zero),
        Classification::Uncertain(reason) => Classification::Uncertain(reason),
    })
}
