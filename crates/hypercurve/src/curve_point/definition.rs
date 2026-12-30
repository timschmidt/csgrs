//! Replayable source definitions, without serialized certainty claims.

use super::*;
use crate::{
    BezierParallel2, BezierParameter2, CurveFamily2, CurveOperation2, CurveParameter2,
    ExactCurveError, ExactCurveResult, RationalBezier2, Similarity2,
};

/// Source definition of an exact point. Selected parameters retain their
/// original authority. Unsupported constructions have no such view yet.
#[derive(Clone, Debug)]
pub enum CurvePointDefinition2 {
    /// Authored exact coordinates.
    Coordinates(
        /// Both exact coordinates in the point's current frame.
        Point2,
    ),
    /// A singleton of `equation(parameter, y) = 0`, retaining the selected
    /// first parameter and the exact second-coordinate isolator together.
    /// The parameter may retain a rational query over selected point fields;
    /// its source relations and denominator guards remain authoritative.
    /// For an interval selector, both ends must be nonroots and exactly
    /// one distinct root must lie between them. An exact witness must
    /// satisfy the nonzero specialization and equal both bounds.
    /// A native Bézier base requires a declared count of one and verifies
    /// the selection independently. A retained query base recomputes the
    /// count and records one on success.
    PolynomialFiber {
        /// Bivariate equation in ascending powers of the base parameter and the ordinate.
        equation: hypersolve::BivariatePolynomial,
        /// Selected base of the ordinate fiber.
        parameter: CurveParameter2,
        /// Selector for one distinct real ordinate of the specialized equation.
        root: hypersolve::IsolatedRootInterval,
    },
    /// The point `(root, 0)` for a polynomial with ascending coefficients
    /// supplied as retained rational point queries. Independent coefficient
    /// fields are joined without projecting coordinates. Every original source
    /// and denominator remains authoritative, including zero coefficients.
    /// An interval selector requires two nonroot bounds in increasing order
    /// and exactly one distinct interior root. An exact root must equal both
    /// bounds and satisfy a nonzero equation. Replay ignores the supplied
    /// root count and records one on success.
    SelectedPolynomialRoot {
        /// Ascending coefficients, each retaining the point on which its value depends.
        coefficients: Vec<crate::CurvePointRationalForm2>,
        /// Selector for the root used as the first coordinate.
        root: hypersolve::IsolatedRootInterval,
    },
    /// Two rational queries, each retaining its original point and pole guard.
    /// Replay joins their selected fields; it never projects independent coordinates.
    RationalQueryPair {
        /// Input points for the horizontal and vertical queries, respectively.
        sources: [CurvePoint2; 2],
        /// Coordinate numerators evaluated on the corresponding source points.
        numerators: [hypersolve::BivariatePolynomial; 2],
        /// Original coordinate denominators checked on those same sources.
        denominators: [hypersolve::BivariatePolynomial; 2],
    },
    /// A rational plane image with its original denominator guard.
    RationalImage {
        /// Point supplying both inputs of the rational plane map.
        source: CurvePoint2,
        /// Coordinate numerators and common denominator, including its pole guard.
        map: crate::RationalMap2,
    },
    /// A rational curve evaluated at a retained parameter.
    Rational {
        /// Rational Bézier support whose original weight guards evaluation.
        source: RationalBezier2,
        /// Source parameter shared by the two evaluated coordinates.
        parameter: CurveParameter2,
    },
    /// Correlated rational coordinates in one retained selected parameter.
    /// A scalar parameter yields [coordinates](Self::Coordinates). An
    /// isolated parameter keeps both numerators and their common weight
    /// together for later predicates and replay.
    /// Replay rejects empty coefficient lists as invalid parameters. A denominator
    /// proved zero gives [`crate::CurveError::ZeroRationalPointDenominator`],
    /// including when both numerators have the same vanishing factor.
    RationalExpression {
        /// Original selected parameter, shared by both coordinates.
        parameter: BezierParameter2,
        /// Ascending power coefficients of the x numerator.
        x_numerator: Vec<crate::Real>,
        /// Ascending power coefficients of the y numerator.
        y_numerator: Vec<crate::Real>,
        /// Shared ascending power denominator; replay proves it nonzero.
        denominator: Vec<crate::Real>,
    },
    /// A Bézier parallel evaluated at a retained parameter. A proved zero distance
    /// also admits stationary source points with a defined rational weight.
    Parallel {
        /// Retained Bézier source and signed left-normal distance.
        source: BezierParallel2,
        /// Parameter on the source chart, also used to evaluate its normal when needed.
        parameter: CurveParameter2,
    },
    /// An exact similarity of a retained point.
    Similarity {
        /// Point to be transformed after its strict source definition is checked.
        source: CurvePoint2,
        /// Similarity taking source coordinates into the output frame.
        transform: Similarity2,
    },
    /// The unique intersection of two infinite supporting lines. Each pair
    /// supplies distinct exact endpoints; the point may lie outside either
    /// finite chord. Replay certifies nonparallelism without trusting stored
    /// side classifications or materializing independent selected fields.
    SupportingLineIntersection {
        /// Two distinct points defining the first infinite line.
        first: [CurvePoint2; 2],
        /// Two distinct points defining the second infinite line.
        second: [CurvePoint2; 2],
    },
    /// A signed unit-direction displacement, retaining its selected straight
    /// source. `source` must be a native line or retained chord. With `origin: None`,
    /// `at_end` selects that chord's start or end; an explicit origin may be
    /// anywhere. `left_normal` selects the source's left normal when true and
    /// its forward unit tangent otherwise. Exact translation is applied after
    /// the displacement. No independent normalized scalar fields are required.
    ChordDisplacement {
        /// Directed native line or retained chord providing the unit frame.
        source: crate::Curve2,
        /// Explicit displacement origin, or the selected chord endpoint when absent.
        origin: Option<CurvePoint2>,
        /// Choose the end instead of the start when the origin is omitted.
        at_end: bool,
        /// Signed displacement along the chosen unit direction.
        distance: crate::Real,
        /// Exact world-coordinate displacement applied after the directed step.
        translation: [crate::Real; 2],
        /// Choose the left normal when true or the forward tangent when false.
        left_normal: bool,
    },
}

impl CurvePoint2 {
    /// Retains the endpoint's existing carrier, including its selected domain
    /// and traversal. Native interchange can record this incidence directly.
    /// A refused owner blocks evaluation before the source can enter the graph.
    #[cfg(feature = "svg")]
    pub(crate) fn endpoint_source(&self) -> ExactCurveResult<Option<(crate::Curve2, bool)>> {
        let CurvePointData2::Endpoint(endpoint) = &self.0 else {
            return Ok(None);
        };
        let source = crate::Curve2::from_shared_retained_fragment(endpoint.carrier().clone_arc())
            .map_err(|cause| {
            ExactCurveError::invalid(
                CurveOperation2::Evaluation,
                crate::Curve2::retained_family(endpoint.fragment()),
                cause,
            )
        })?;
        Ok(Some((source, endpoint.is_start())))
    }

    /// Encoder- and replay-local memoization of owned immutable definitions.
    /// The caller must retain a clone for every key; this is not mathematical
    /// equality.
    pub(crate) fn replay_storage_key(&self) -> Option<(u8, *const ())> {
        match &self.0 {
            CurvePointData2::Exact(point) => Some((0, std::ptr::from_ref(point.x()).cast())),
            CurvePointData2::Algebraic(point) => Some((1, point.replay_storage_key())),
            CurvePointData2::AnalyticParallel(point) => Some((2, point.replay_storage_key())),
            CurvePointData2::Endpoint(point) => {
                Some((3, std::ptr::from_ref(point.projection()).cast()))
            }
            CurvePointData2::Polynomial(point) => Some(point.replay_storage_key()),
            CurvePointData2::RationalImage(point) => {
                Some((10, std::sync::Arc::as_ptr(point).cast()))
            }
            CurvePointData2::Similarity(point) => Some((5, point.replay_storage_key())),
            CurvePointData2::AlgebraicChordPair(point) => Some((6, point.replay_storage_key())),
            CurvePointData2::AlgebraicChordParallel(point) => {
                let (at_end, key) = point.replay_storage_key();
                Some((8 + u8::from(at_end), key))
            }
            _ => None,
        }
    }

    /// Export the retained construction and its selectors for strict replay.
    /// Algebraic coordinates keep their common parameter. A point with no
    /// supported definition or with incompatible construction evidence can
    /// return a blocker. A refused coefficient list or row in a rational
    /// expression, map, polynomial fiber, query pair or selected polynomial
    /// root reports [`UncertaintyReason::StorageUnavailable`]. The original
    /// point remains available for retry. The same blocker covers the
    /// source view of a mapped polynomial point or chord displacement. Scalar internals and
    /// other shared owners can allocate separately.
    /// [`CurvePointDefinition2::into_point`] checks
    /// the guards and selectors when reconstructing the point. Chord
    /// intersections and displacements propagate exhausted work as
    /// [`UncertaintyReason::BudgetExhausted`].
    pub fn definition(&self) -> ExactCurveResult<CurvePointDefinition2> {
        let blocked = || {
            let family = match &self.0 {
                CurvePointData2::Algebraic(_) => CurveFamily2::RationalBezier,
                CurvePointData2::AnalyticParallel(_) => CurveFamily2::AnalyticParallel,
                CurvePointData2::AlgebraicChordPair(_)
                | CurvePointData2::AlgebraicChordParallel(_) => CurveFamily2::Line,
                CurvePointData2::Endpoint(endpoint) => {
                    crate::Curve2::retained_family(endpoint.fragment())
                }
                _ => {
                    return ExactCurveError::blocked_unattributed(
                        CurveOperation2::Evaluation,
                        UncertaintyReason::Unsupported,
                    );
                }
            };
            ExactCurveError::blocked(
                CurveOperation2::Evaluation,
                family,
                UncertaintyReason::Unsupported,
            )
        };
        match &self.0 {
            CurvePointData2::Exact(point) => Ok(CurvePointDefinition2::Coordinates(point.clone())),
            CurvePointData2::Polynomial(point) => point.definition(),
            CurvePointData2::RationalImage(point) => {
                ExactCurveError::decided(
                    CurveOperation2::Evaluation,
                    point.validate(&CurveContext::STRICT).map_err(|cause| {
                        ExactCurveError::invalid_unattributed(CurveOperation2::Evaluation, cause)
                    })?,
                )?;
                Ok(CurvePointDefinition2::RationalImage {
                    source: point.source.clone(),
                    map: ExactCurveError::decided(
                        CurveOperation2::Evaluation,
                        point.map.copy_definition(),
                    )?,
                })
            }
            CurvePointData2::Algebraic(point) => {
                if let Some((source, parameter)) = point.native_curve_evaluation() {
                    return Ok(CurvePointDefinition2::Rational {
                        source: source.clone(),
                        parameter: BezierParameter2::Algebraic(parameter.clone()).into(),
                    });
                }
                let parameter = ExactCurveError::decided(
                    CurveOperation2::Evaluation,
                    point
                        .source_parameter(&CurveContext::STRICT)
                        .map_err(|cause| {
                            ExactCurveError::invalid_unattributed(
                                CurveOperation2::Evaluation,
                                cause,
                            )
                        })?,
                )?;
                let (x, y, w) = point
                    .retained_coordinate_polynomials()
                    .map_err(|cause| {
                        ExactCurveError::invalid_unattributed(CurveOperation2::Evaluation, cause)
                    })?
                    .ok_or_else(blocked)?;
                let exact = matches!(parameter, BezierParameter2::Exact(_));
                let copy = |values: &[crate::Real]| {
                    ExactCurveError::decided(
                        CurveOperation2::Evaluation,
                        crate::storage::copy(values),
                    )
                };
                let definition = CurvePointDefinition2::RationalExpression {
                    parameter,
                    x_numerator: copy(x)?,
                    y_numerator: copy(y)?,
                    denominator: copy(w)?,
                };
                if exact {
                    // Scalar source parameters replay as authored coordinates;
                    // publish that same canonical form on the first export.
                    definition.into_point()?.definition()
                } else {
                    Ok(definition)
                }
            }
            CurvePointData2::AnalyticParallel(point) => {
                let (source, parameter) = point.native_parallel_evaluation().ok_or_else(blocked)?;
                Ok(CurvePointDefinition2::Parallel {
                    source: source.clone(),
                    parameter,
                })
            }
            CurvePointData2::Similarity(point) => {
                let (source, transform) = point.strict_definition().ok_or_else(blocked)?;
                Ok(CurvePointDefinition2::Similarity {
                    source: source.clone(),
                    transform: transform.clone(),
                })
            }
            CurvePointData2::AlgebraicChordPair(point) => {
                let [first, second] = point
                    .strict_support_endpoints()
                    .map_err(|cause| {
                        ExactCurveError::invalid(
                            CurveOperation2::Evaluation,
                            CurveFamily2::Line,
                            cause,
                        )
                    })?
                    .ok_or_else(blocked)?;
                Ok(CurvePointDefinition2::SupportingLineIntersection { first, second })
            }
            CurvePointData2::AlgebraicChordParallel(point) => point
                .strict_definition()
                .map_err(|cause| {
                    ExactCurveError::invalid(CurveOperation2::Evaluation, CurveFamily2::Line, cause)
                })?
                .ok_or_else(blocked),
            CurvePointData2::Endpoint(endpoint) => {
                let point = ExactCurveError::decided(
                    CurveOperation2::Evaluation,
                    endpoint.resolve(&CurveContext::STRICT).map_err(|cause| {
                        ExactCurveError::invalid_unattributed(CurveOperation2::Evaluation, cause)
                    })?,
                )?
                .ok_or_else(blocked)?;
                point.definition()
            }
            _ => Err(blocked()),
        }
    }
}

impl CurvePointDefinition2 {
    /// Reconstruct the point under strict predicates. Replay checks the
    /// original denominator and root selectors, requires a regular tangent
    /// for a nonzero normal displacement, and tests uniqueness for a line
    /// intersection. Stored root counts cannot supply those proofs.
    /// A refused coordinate pair or shared algebraic point image during
    /// [rational expression](Self::RationalExpression) evaluation blocks
    /// the operation with [`UncertaintyReason::StorageUnavailable`].
    /// Refusing a source table, isolated parameter equation, selected
    /// coefficient row, polynomial point owner, joint recipe owner,
    /// similarity image, supporting-line intersection record,
    /// chord displacement record, explicit displacement origin
    /// or query fiber output list blocks reconstruction
    /// with [`UncertaintyReason::StorageUnavailable`]. Interrupted parameter
    /// transfer reports [`UncertaintyReason::BudgetExhausted`]. Retain a
    /// copy of the definition to retry. These checks do not bound scalar
    /// internals or allocations within the underlying solver.
    pub fn into_point(self) -> ExactCurveResult<CurvePoint2> {
        self.replay(false)
    }

    /// Replays one graph node whose source point records have already passed
    /// strict replay. The native decoder owns those immutable checked records;
    /// no serialized certainty flag may satisfy this precondition.
    ///
    /// Reusing their validation prevents a shared dependency graph from being
    /// recursively rebuilt as a tree. The current construction's denominator,
    /// selector, similarity and unique-incidence checks still run normally.
    #[cfg(feature = "svg")]
    pub(crate) fn into_point_with_checked_sources(self) -> ExactCurveResult<CurvePoint2> {
        self.replay(true)
    }

    /// Start a strict replay with an empty memo for this traversal.
    fn replay(self, sources_checked: bool) -> ExactCurveResult<CurvePoint2> {
        self.replay_with(sources_checked, &mut Vec::new())
    }

    /// Validate this node using its original guards and selectors. When the decoder
    /// has already checked predecessor nodes, reuse them during construction.
    fn replay_with(
        self,
        sources_checked: bool,
        replayed: &mut ReplayedSources,
    ) -> ExactCurveResult<CurvePoint2> {
        crate::policy::resolve_certified_operation(&CurveContext::STRICT, |policy| match self {
            Self::Coordinates(point) => Ok(point.into()),
            Self::SelectedPolynomialRoot { coefficients, root } => {
                crate::polynomial_point::PolynomialPoint2::from_selected_root(
                    coefficients,
                    root,
                    policy,
                )
            }
            Self::RationalQueryPair {
                sources: [x, y],
                numerators: [nx, ny],
                denominators: [dx, dy],
            } => {
                let mut query = |source, numerator, denominator| -> ExactCurveResult<_> {
                    let source = if sources_checked {
                        source
                    } else {
                        replay_source(&source, replayed)?
                    };
                    Ok(crate::bezier_offset::PointFormSource2::new(
                        source,
                        numerator,
                        denominator,
                    ))
                };
                ExactCurveError::decided(
                    CurveOperation2::Construction,
                    crate::polynomial_point::PolynomialPoint2::from_queries(
                        [&query(x, nx, dx)?, &query(y, ny, dy)?],
                        policy,
                    )
                    .map_err(|cause| {
                        ExactCurveError::invalid_unattributed(CurveOperation2::Construction, cause)
                    })?,
                )
            }
            Self::RationalImage { source, map } => source.rational_image_with_policy(&map, policy),
            Self::PolynomialFiber {
                equation,
                parameter,
                root,
            } => {
                let mut points = crate::polynomial_point::PolynomialPoint2::from_parameter_fiber(
                    equation,
                    parameter,
                    &[root],
                    policy,
                )?;
                points.pop().ok_or_else(|| {
                    ExactCurveError::invalid_unattributed(
                        CurveOperation2::Construction,
                        crate::CurveError::InvalidCurveParameter,
                    )
                })
            }
            Self::Rational { source, parameter } => crate::curve::curve_evaluation::rational_point(
                &source,
                &parameter,
                CurveFamily2::RationalBezier,
                policy,
            ),
            Self::RationalExpression {
                parameter,
                x_numerator,
                y_numerator,
                denominator,
            } => {
                let invalid = |cause| {
                    ExactCurveError::invalid(
                        CurveOperation2::Evaluation,
                        CurveFamily2::RationalBezier,
                        cause,
                    )
                };
                if x_numerator.is_empty() || y_numerator.is_empty() || denominator.is_empty() {
                    return Err(invalid(crate::CurveError::InvalidCurveParameter));
                }
                let sign = ExactCurveError::decided(
                    CurveOperation2::Evaluation,
                    crate::bezier_parameter::signed_coefficients_at_parameter(
                        &denominator,
                        &parameter,
                        policy,
                    )
                    .map_err(invalid)?,
                )?;
                if sign == hyperreal::RealSign::Zero {
                    return Err(invalid(crate::CurveError::ZeroRationalPointDenominator));
                }
                match parameter {
                    BezierParameter2::Exact(t) => {
                        let evaluate = |coefficients: &[crate::Real]| {
                            coefficients
                                .iter()
                                .rev()
                                .fold(crate::Real::zero(), |sum, c| sum * &t + c)
                        };
                        let w = evaluate(&denominator);
                        let x = (evaluate(&x_numerator) / &w).map_err(|e| invalid(e.into()))?;
                        let y = (evaluate(&y_numerator) / &w).map_err(|e| invalid(e.into()))?;
                        crate::policy::curve_result_with_work(|| Point2::try_new(x, y))
                            .map(CurvePoint2::from)
                            .map_err(invalid)
                    }
                    BezierParameter2::Algebraic(parameter) => Ok(
                        RationalBezierAlgebraicPointImage2::from_retained_expression(
                            parameter.clone(),
                            crate::bezier_algebraic_image::parameter_representation(
                                &parameter, policy,
                            )
                            .map_err(invalid)?,
                            x_numerator,
                            y_numerator,
                            denominator,
                            "replayed a non-pole correlated rational point definition",
                        )
                        .map_err(invalid)?
                        .into(),
                    ),
                }
            }
            Self::Parallel { source, parameter } => source.checked_native_point(&parameter, policy),
            Self::ChordDisplacement {
                source,
                origin,
                at_end,
                distance,
                translation,
                left_normal,
            } => {
                if !sources_checked {
                    replay_source(&source.start(), replayed)?;
                    replay_source(&source.end(), replayed)?;
                    if let Some(origin) = &origin {
                        replay_source(origin, replayed)?;
                    }
                }
                let point = crate::BezierAlgebraicChordParallelPoint2::from_replay_definition(
                    source,
                    origin,
                    at_end,
                    distance,
                    translation,
                    left_normal,
                    policy,
                )
                .map_err(|cause| {
                    ExactCurveError::invalid(
                        CurveOperation2::Construction,
                        CurveFamily2::Line,
                        cause,
                    )
                })?;
                ExactCurveError::decided(
                    CurveOperation2::Construction,
                    point.map(CurvePoint2::from),
                )
            }
            Self::Similarity { source, transform } => {
                // Replaying the definition establishes its source under the
                // same strict policy; an arbitrary incompatible source cannot
                // acquire a stronger claim merely by being wrapped.
                if !sources_checked {
                    replay_source(&source, replayed)?;
                }
                Ok(
                    crate::BezierSimilarityPoint2::new(source, transform, policy)
                        .map_err(|cause| {
                            ExactCurveError::invalid_unattributed(
                                CurveOperation2::Construction,
                                cause,
                            )
                        })?
                        .into(),
                )
            }
            Self::SupportingLineIntersection { first, second } => {
                let invalid = |cause| {
                    ExactCurveError::invalid(CurveOperation2::Evaluation, CurveFamily2::Line, cause)
                };
                let mut line = |[start, end]: [CurvePoint2; 2]| {
                    // Retain source identity after proving every recursive
                    // definition admissible under the strict replay policy.
                    if !sources_checked {
                        replay_source(&start, replayed)?;
                        replay_source(&end, replayed)?;
                    }
                    ExactCurveError::decided(
                        CurveOperation2::Evaluation,
                        crate::BezierAlgebraicChord2::try_new(start, end, policy)
                            .map_err(invalid)?,
                    )
                };
                let first = line(first)?;
                let second = line(second)?;
                ExactCurveError::decided(
                    CurveOperation2::Evaluation,
                    first
                        .supporting_line_intersection(&second, policy)
                        .map_err(invalid)?,
                )?
                .ok_or_else(|| invalid(crate::CurveError::ParallelLineSupports))
            }
        })
        .map(crate::CurveOutcome::into_value)
    }
}

/// Sources already replayed within one top-level replay, by allocation
/// identity. Each entry keeps its input alive, so an address cannot be reused
/// by a different point while the memo exists.
type ReplayedSources = Vec<((u8, *const ()), CurvePoint2, CurvePoint2)>;

/// Replays a source point's definition once per top-level replay. A source
/// shared through a construction DAG, such as both endpoints of one chord
/// under nested displacements, is validated once instead of once per path.
fn replay_source(
    point: &CurvePoint2,
    replayed: &mut ReplayedSources,
) -> ExactCurveResult<CurvePoint2> {
    let key = point.replay_storage_key();
    if let Some(key) = key
        && let Some((_, _, point)) = replayed.iter().find(|(entry, _, _)| *entry == key)
    {
        return Ok(point.clone());
    }
    let result = point.definition()?.replay_with(false, replayed)?;
    if let Some(key) = key {
        ExactCurveError::decided(
            CurveOperation2::Construction,
            crate::storage::push(replayed, (key, point.clone(), result.clone())),
        )?;
    }
    Ok(result)
}

#[cfg(test)]
mod tests {
    //! Retained point replay, including unavailable definitions and memo storage.
    use super::*;

    /// Refuse a definition buffer without altering the original point.
    /// Retrying must recover the selected coordinates and their relation.
    fn refuse_definition(point: &CurvePoint2, count: usize, skip: usize) {
        let error = crate::storage::with_refused_workspace(count, skip, || point.definition());
        assert!(matches!(error, Err(ExactCurveError::Blocked(b))
            if b.reason() == UncertaintyReason::StorageUnavailable));
        let restored = point.definition().unwrap().into_point().unwrap();
        assert!(restored.coincides_with(point).unwrap());
    }

    /// The ordinate solves y³ = 1/2. Preserve the original fiber and both
    /// guards in the joint point (y, y) even when their sources coincide.
    #[test]
    fn fiber_and_query_definition_storage() {
        use crate::test_support::{bivariate as p, cube_root_half_point};
        let source = cube_root_half_point();
        for count in [2, 4, 1] {
            refuse_definition(&source, count, 0);
        }
        let point = CurvePointDefinition2::RationalQueryPair {
            sources: [source.clone(), source],
            numerators: [p(&[&[0, 1]]), p(&[&[0, 1]])],
            denominators: [p(&[&[1]]), p(&[&[1]])],
        }
        .into_point()
        .unwrap();
        for skip in 0..6 {
            refuse_definition(&point, 1, skip);
        }
        for skip in 0..2 {
            refuse_definition(&point, 2, skip);
        }
        let CurvePointDefinition2::RationalQueryPair {
            numerators,
            denominators,
            ..
        } = point.definition().unwrap()
        else {
            panic!("joint point required")
        };
        assert_eq!(numerators, [p(&[&[0, 1]]), p(&[&[0, 1]])]);
        assert_eq!(denominators, [p(&[&[1]]), p(&[&[1]])]);
    }

    /// Preserve the ragged rows and common guard of a translated fiber.
    #[test]
    fn mapped_definition_storage() {
        use crate::test_support::{bivariate as p, cube_root_half_point};
        let source = cube_root_half_point();
        let map = crate::RationalMap2::new([p(&[&[1], &[1]]), p(&[&[0, 1]])], p(&[&[1]]));
        let point = source.rational_image(&map).unwrap();
        for skip in 0..5 {
            refuse_definition(&point, 1, skip);
        }
        for skip in 0..2 {
            refuse_definition(&point, 2, skip);
        }
        let CurvePointDefinition2::RationalImage {
            source: original,
            map: retained,
        } = point.definition().unwrap()
        else {
            panic!("map required")
        };
        assert_eq!(map, retained);
        assert!(source.coincides_with(&original).unwrap());
    }

    /// Select the positive sixth root of 1/2. Require room for every
    /// coefficient query, including the zero linear term and its guard.
    #[test]
    fn selected_root_definition_storage() {
        use crate::test_support::{bivariate as p, cube_root_half_point};
        let source = cube_root_half_point();
        let coefficients = [p(&[&[0, -1]]), p(&[&[0]]), p(&[&[1]])]
            .into_iter()
            .map(|q| source.rational_form(q, p(&[&[1]])).unwrap())
            .collect();
        let point = CurvePointDefinition2::SelectedPolynomialRoot {
            coefficients,
            root: hypersolve::IsolatedRootInterval {
                lower: 0.into(),
                upper: 1.into(),
                exact_root: None,
                distinct_root_count: 1,
            },
        }
        .into_point()
        .unwrap();
        refuse_definition(&point, 3, 0);
        for skip in 0..11 {
            refuse_definition(&point, 1, skip);
        }
        let CurvePointDefinition2::SelectedPolynomialRoot { coefficients, .. } =
            point.definition().unwrap()
        else {
            panic!("coefficient queries required")
        };
        assert_eq!(coefficients.len(), 3);
        assert_eq!(coefficients[1].numerator(), &p(&[&[0]]));
        assert_eq!(coefficients[1].denominator(), &p(&[&[1]]));
    }

    /// Deny the copy of each polynomial in (7−2t, 3+t²)/1. A later
    /// replay must preserve both coordinates and the same positive root.
    #[test]
    fn point_expression_storage() {
        use crate::test_support::sqrt_half_parameter;
        let t = BezierParameter2::Algebraic(sqrt_half_parameter());
        let source = CurvePointDefinition2::RationalExpression {
            parameter: t.clone(),
            x_numerator: vec![r!(7), r!(-2)],
            y_numerator: vec![r!(3), r!(0), r!(1)],
            denominator: vec![r!(1)],
        }
        .into_point()
        .unwrap();
        for n in [2, 3, 1] {
            let attempt = crate::storage::with_refused_workspace(n, 0, || source.definition());
            assert!(matches!(attempt, Err(ExactCurveError::Blocked(b))
                if b.reason() == UncertaintyReason::StorageUnavailable
                    && b.operation() == CurveOperation2::Evaluation));
        }
        let definition = source.definition().unwrap();
        let CurvePointDefinition2::RationalExpression {
            parameter,
            x_numerator,
            y_numerator,
            denominator,
        } = &definition
        else {
            panic!("retained expression required");
        };
        assert_eq!(parameter, &t);
        assert_eq!(x_numerator, &[r!(7), r!(-2)]);
        assert_eq!(y_numerator, &[r!(3), r!(0), r!(1)]);
        assert_eq!(denominator, &[r!(1)]);
        let replay = source.definition().unwrap();
        let stopped =
            crate::storage::refuse_workspace_for::<crate::Real, _>(3, || replay.into_point());
        assert!(matches!(stopped, Err(ExactCurveError::Blocked(b))
            if b.reason() == UncertaintyReason::StorageUnavailable
                && b.operation() == CurveOperation2::Evaluation
                && b.family() == Some(CurveFamily2::RationalBezier)));
        let restored = definition.into_point().unwrap();
        assert!(
            restored
                .affine_form(r!(0), r!(1), r!(0))
                .compare_to_real(&r!(7 / 2))
                .unwrap()
                .is_eq()
        );
        assert!(restored.coincides_with(&source).unwrap());
    }

    /// Public replay must keep the cause of a failed source memo entry.
    /// After restoring capacity the same displacement recovers (4,7).
    #[test]
    fn point_replay_memo_refusal() {
        use crate::test_support::{assert_same_point, displaced_point, point};
        let expected = point(4, 7);
        let image = displaced_point(&expected, &CurveContext::STRICT);
        let definition = image.definition().unwrap();
        let attempt =
            crate::storage::with_refused_workspace(1, 0, || definition.clone().into_point());
        assert!(matches!(attempt, Err(ExactCurveError::Blocked(b))
            if b.reason() == UncertaintyReason::StorageUnavailable
                && b.operation() == CurveOperation2::Construction));
        assert_same_point(
            &definition.into_point().unwrap(),
            &expected.into(),
            &CurveContext::STRICT,
        );
    }

    /// The Parallel definition has no tangent-displacement field. The obstruction
    /// belongs to the displaced parallel even when its source happens to be straight.
    #[test]
    fn tangent_displaced_parallel_reports_its_own_family() {
        let p = Point2::from_values;
        let parallel = crate::QuadraticBezier2::new(p(0, 0), p(1, 0), p(2, 0))
            .parallel_left(crate::Real::one())
            .unwrap();
        let point = CurvePoint2::from(
            crate::BezierAnalyticParallelPoint2::new_with_region_parameter_and_tangent_distance(
                parallel,
                &crate::Real::zero().into(),
                crate::Real::one(),
                &CurveContext::STRICT,
            )
            .unwrap(),
        );
        assert!(point.coincides_with(&p(1, 1).into()).unwrap());
        let error = point.definition().unwrap_err();
        assert!(
            matches!(error, ExactCurveError::Blocked(blocker)
            if blocker.reason() == UncertaintyReason::Unsupported && blocker.family() == Some(CurveFamily2::AnalyticParallel)),
            "{error:?}"
        );
    }
}
