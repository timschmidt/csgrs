//! Parallel-pair candidate systems, parameter components and implicit cells.

use super::*;
use crate::policy::optional_predicate;

/// Check that failed component and parameter-box proofs preserve the shared work receipt.
#[cfg(test)]
mod budget_tests;

/// Retain the replay equations for projected candidates. For a degenerate resultant,
/// try removing axis factors proved rootless on the closed unit square and project
/// the reduced system again. An inconclusive saturation propagates its reason.
pub(super) fn parallel_intersection_candidate_system(
    equations: [BivariatePolynomial; 2],
    candidates: CurveIntersectionCandidates2,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierParallelIntersectionCandidateSystem2>> {
    if matches!(
        candidates,
        CurveIntersectionCandidates2::DegenerateResultant
    ) {
        let reduced = match hypersolve::saturate_rootless_bivariate_axis_factors(
            &equations,
            [[&Real::zero(), &Real::one()]; 2],
        ) {
            Classification::Decided(Some(reduced)) => reduced,
            Classification::Decided(None) => {
                return Ok(Classification::Decided(parallel_candidate_system(
                    candidates, equations,
                )));
            }
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
        let candidates = decided!(
            project_parallel_intersection_system(
                &reduced[0],
                &reduced[1],
                [CurveParameterDomain2::new(&CurveParameterRange2::unit(), None); 2],
                policy,
            )?,
            Ok
        );
        return Ok(Classification::Decided(parallel_candidate_system(
            candidates, reduced,
        )));
    }
    Ok(Classification::Decided(parallel_candidate_system(
        candidates, equations,
    )))
}

/// Package independent parameter projections with the equations needed to test pairs.
/// A proved empty projection needs no replay equations.
pub(super) fn parallel_candidate_system(
    candidates: CurveIntersectionCandidates2,
    equations: [BivariatePolynomial; 2],
) -> BezierParallelIntersectionCandidateSystem2 {
    let replay_equations =
        (!matches!(&candidates, CurveIntersectionCandidates2::NoIntersection)).then_some(equations);
    BezierParallelIntersectionCandidateSystem2::projected(candidates, replay_equations)
}

/// Project the pair of power-basis equations onto the two parameter domains. A strictly
/// nonzero constant or an empty first projection settles emptiness immediately. A
/// degenerate first projection requires component analysis. When both lists are finite,
/// their entries still require pairing and verification against the equations.
pub(super) fn project_parallel_intersection_system(
    first_equation: &BivariatePolynomial,
    second_equation: &BivariatePolynomial,
    domains: [CurveParameterDomain2<'_>; 2],
    policy: &CurveContext,
) -> CurveResult<Classification<CurveIntersectionCandidates2>> {
    if hypersolve::work_budget::exhaustion().is_some() {
        return Ok(Classification::Uncertain(
            UncertaintyReason::BudgetExhausted,
        ));
    }
    // Exact saturation can leave (c,0). Its nonzero constant equation
    // proves the whole domain empty even though its resultant is zero.
    for equation in [first_equation, second_equation] {
        if let [row] = equation.coefficients.as_slice()
            && let [constant] = row.as_slice()
            && matches!(
                real_sign(constant, &policy.strict_counterpart()),
                Some(RealSign::Positive | RealSign::Negative)
            )
        {
            return Ok(Classification::Decided(
                CurveIntersectionCandidates2::NoIntersection,
            ));
        }
    }
    let config = CurveIntersectionResultantConfig {
        min_precision: PARALLEL_INTERSECTION_RESULTANT_PRECISION,
        max_resultant_degree: MAX_PARALLEL_INTERSECTION_RESULTANT_DEGREE,
    };
    let parallel_report = resultant_bivariate_polynomial_system_complete(
        first_equation,
        second_equation,
        CurveResultantParameter::First,
        config,
    );
    let parallel = decided!(
        resultant_parameter_projection(parallel_report, domains[0], policy)?,
        Ok
    );
    match parallel {
        ResultantParameterProjection::Empty => {
            // One empty projection proves the complete pair domain empty.
            // Avoid constructing or refining the other resultant.
            return Ok(Classification::Decided(
                CurveIntersectionCandidates2::NoIntersection,
            ));
        }
        ResultantParameterProjection::Degenerate => {
            return Ok(Classification::Decided(
                CurveIntersectionCandidates2::DegenerateResultant,
            ));
        }
        ResultantParameterProjection::Parameters(_)
        | ResultantParameterProjection::SelectedParameters(_) => {}
    }
    let other_report = resultant_bivariate_polynomial_system_complete(
        first_equation,
        second_equation,
        CurveResultantParameter::Second,
        config,
    );
    let other = decided!(
        resultant_parameter_projection(other_report, domains[1], policy)?,
        Ok
    );
    Ok(Classification::Decided(match (parallel, other) {
        (ResultantParameterProjection::Empty, _) | (_, ResultantParameterProjection::Empty) => {
            CurveIntersectionCandidates2::NoIntersection
        }
        (ResultantParameterProjection::Degenerate, _)
        | (_, ResultantParameterProjection::Degenerate) => {
            CurveIntersectionCandidates2::DegenerateResultant
        }
        (
            ResultantParameterProjection::Parameters(parallel_parameters)
            | ResultantParameterProjection::SelectedParameters(parallel_parameters),
            ResultantParameterProjection::Parameters(other_parameters)
            | ResultantParameterProjection::SelectedParameters(other_parameters),
        ) => CurveIntersectionCandidates2::Candidates {
            first_parameters: parallel_parameters,
            second_parameters: other_parameters,
        },
    }))
}

/// Decide whether the three sample fibers justify trying component extraction early.
/// A shared factor can specialize to a unit, so a negative answer cannot exclude
/// an overlap. An inconclusive GCD or a pair of zero fibers keeps the search open.
/// Work denial and storage refusal stop the probe at any stage, including
/// the exact fallback for coefficients outside the modular filter.
pub(super) fn sampled_fibers_suggest_component(
    [first_equation, second_equation]: [&BivariatePolynomial; 2],
) -> Classification<bool> {
    use hypersolve::UnivariateSubresultantChainError;
    for retained_value in [Real::from(2_i8), Real::from(3_i8), Real::from(5_i8)] {
        decided!(crate::policy::poll_work());
        let first = decided!(coefficient_storage(bivariate_specialize_first(
            first_equation,
            &retained_value
        )));
        let second = decided!(coefficient_storage(bivariate_specialize_first(
            second_equation,
            &retained_value
        )));
        // A modular gcd certifies coprimality cheaply. When it instead finds
        // a likely common factor, this conservative filter may answer "may
        // have a component" without the exact chain, whose rational
        // coefficients can grow far past the inputs; callers certify any
        // component independently.
        match hypersolve::univariate_polynomials_modular_coprimality(&first, &second) {
            hypersolve::ModularCoprimality::Coprime => {
                return crate::policy::decided_after_work(false);
            }
            hypersolve::ModularCoprimality::CommonFactorLikely => continue,
            hypersolve::ModularCoprimality::Inconclusive => {}
            hypersolve::ModularCoprimality::StorageUnavailable => {
                return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
            }
        }
        let report = match subresultant_chain_univariate_polynomials(
            &first,
            &second,
            PARALLEL_INTERSECTION_RESULTANT_PRECISION,
        ) {
            Ok(report) => report,
            Err(UnivariateSubresultantChainError::StorageUnavailable) => {
                return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
            }
            Err(UnivariateSubresultantChainError::WorkDenied(_)) => {
                return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
            }
            Err(_) => continue,
        };
        if !report.has_nonconstant_common_factor {
            return crate::policy::decided_after_work(false);
        }
    }
    crate::policy::decided_after_work(true)
}

/// Collected component evidence and the equations left for isolated-intersection replay.
pub(super) struct ParameterComponentSystem2 {
    /// All extracted cells and isolated events in their original axis order.
    pub(super) evidence: ParameterComponentEvidence2,
    /// The two equations after removing certified components, in the original axis order.
    pub(super) residual_equations: [BivariatePolynomial; 2],
}

/// Exact cell selector for a positive-dimensional parameter component.
///
/// The ordinary analytic-parallel/rational system selects `branch > 0`.  A
/// pair of analytic parallels instead has a piecewise radical predicate: two
/// projection signs select the transverse case, while a tangent-parallel
/// point uses the norm and normal-side signs.  Keeping that distinction in one
/// small selector lets both systems reuse the same rational-map and implicit
/// cylindrical decomposition without flattening either predicate to samples.
pub(super) enum ParameterComponentSelector2<'a> {
    /// Select the strictly positive side of a polynomial after any derivative-scale checks.
    Positive(
        /// Branch polynomial in first- then second-parameter power order.
        &'a BivariatePolynomial,
        /// Optional derivative-scale conditions for the two source parallels.
        Option<&'a [BezierParallelDerivativePolynomials2; 2]>,
    ),
    /// Select the physical branch of the squared parallel-pair equations.
    ParallelPair {
        /// Support and side equations used to distinguish transverse and parallel tangents.
        system: &'a BezierParallelPairEquationSystem2,
        /// Optional additional polynomial required to be strictly positive.
        parameter_filter: Option<&'a BivariatePolynomial>,
        /// Optional derivative-scale conditions checked before the filter and pair equations.
        normal_constraints: Option<&'a [BezierParallelDerivativePolynomials2; 2]>,
    },
}

impl ParameterComponentSelector2<'_> {
    /// Borrow the derivative-scale conditions attached to this selector.
    pub(super) fn normal_constraints(&self) -> Option<&[BezierParallelDerivativePolynomials2; 2]> {
        match self {
            Self::Positive(_, constraints) => *constraints,
            Self::ParallelPair {
                normal_constraints, ..
            } => *normal_constraints,
        }
    }

    /// Collect the polynomials whose zeros can change branch selection. Include filter and
    /// derivative boundaries so subdivision can isolate changes before classifying a cell.
    /// A refused copy or list growth discards the complete partition input.
    pub(super) fn boundary_polynomials(&self) -> Classification<Vec<BivariatePolynomial>> {
        use crate::storage::{copy_bivariate, push};
        let mut boundaries = match self {
            Self::Positive(branch, _) => {
                decided!(crate::storage::singleton(decided!(copy_bivariate(branch))))
            }
            Self::ParallelPair {
                system,
                parameter_filter,
                ..
            } => {
                let terms = [
                    &system.weight_product,
                    &system.tangent_cross,
                    &system.first_projection,
                    &system.second_projection,
                    &system.tangent_dot,
                    &system.norm_residual,
                    &system.first_normal_projection,
                ];
                let mut rows = decided!(crate::storage::workspace(
                    terms.len() + usize::from(parameter_filter.is_some())
                ));
                for boundary in terms.into_iter().chain(*parameter_filter) {
                    decided!(push(&mut rows, decided!(copy_bivariate(boundary))));
                }
                rows
            }
        };
        if let Some(constraints) = self.normal_constraints() {
            for boundary in constraints
                .iter()
                .flat_map(|constraint| constraint.boundary_polynomials())
            {
                decided!(push(&mut boundaries, decided!(copy_bivariate(boundary))));
            }
        }
        Classification::Decided(boundaries)
    }

    /// Restore the original axis order, apply derivative constraints, then test the branch
    /// at the selected pair. Propagate an uncertain sign or a kernel error to the caller.
    pub(super) fn selected_at(
        &self,
        retained_parameter: CurveResultantParameter,
        retained: &BezierParameter2,
        lifted: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        let (first, second) = match retained_parameter {
            CurveResultantParameter::First => (retained, lifted),
            CurveResultantParameter::Second => (lifted, retained),
        };
        if let Some(constraints) = self.normal_constraints() {
            for constraint in constraints {
                match constraint.selected_at(first, second, policy)? {
                    Classification::Decided(true) => {}
                    other => return Ok(other),
                }
            }
        }
        match self {
            Self::Positive(branch, _) => Ok(
                match signed_bivariate_at_parameter_pair(branch, first, second, policy)? {
                    Classification::Decided(RealSign::Positive) => Classification::Decided(true),
                    Classification::Decided(RealSign::Negative | RealSign::Zero) => {
                        Classification::Decided(false)
                    }
                    Classification::Uncertain(reason) => Classification::Uncertain(reason),
                },
            ),
            Self::ParallelPair {
                system,
                parameter_filter,
                ..
            } => {
                if let Some(filter) = parameter_filter {
                    match signed_bivariate_at_parameter_pair(filter, first, second, policy)? {
                        Classification::Decided(RealSign::Positive) => {}
                        Classification::Decided(RealSign::Zero | RealSign::Negative) => {
                            return Ok(Classification::Decided(false));
                        }
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                }
                parallel_pair_component_selected_at(system, first, second, policy)
            }
        }
    }
}

/// A monotone parameter correspondence with the support and branch selection needed
/// to recover one curve parameter from the other.
#[derive(Clone, Debug)]
pub(crate) struct BezierParameterComponentOverlap2 {
    /// Ranges and endpoint ownership in the chart where the cell was certified.
    pub(in crate::bezier_offset) overlap: RationalBezierIntersectionOverlap2,
    /// Shared bivariate equation relating both parameters in the certification chart.
    pub(in crate::bezier_offset) support: triomphe::Arc<BivariatePolynomial>,
    /// Lifted root index for each choice of retained axis, or the deferred-rank sentinel.
    pub(in crate::bezier_offset) fiber_root_ranks: [usize; 2],
    /// A pair on the selected branch used to replay a deferred fiber rank.
    pub(in crate::bezier_offset) witness: BezierParallelIntersectionParameterPair2,
    /// Affine transport to the published source ranges when the component was proved locally.
    pub(in crate::bezier_offset) parameter_charts:
        Option<triomphe::Arc<ParameterComponentAffineCharts2>>,
}

/// Bidirectional orientation-preserving affine maps between local and source parameters.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct ParameterComponentAffineCharts2 {
    /// Maps from each certified local coordinate to its original source parameter.
    pub(super) to_source: [ParameterComponentAffineMap2; 2],
    /// Inverse maps for evaluating a source query in the certified component chart.
    pub(super) to_local: [ParameterComponentAffineMap2; 2],
    /// Transported ranges with their original traversal relation and endpoint inclusion.
    pub(super) overlap: RationalBezierIntersectionOverlap2,
}

/// Defer a fiber index until the support and witness can establish the branch rank.
pub(super) const UNKNOWN_PARAMETER_COMPONENT_FIBER_ROOT_RANK: usize = usize::MAX;

impl PartialEq for BezierParameterComponentOverlap2 {
    /// Compare ranges, support, branch ranks, witness and chart data structurally.
    fn eq(&self, other: &Self) -> bool {
        self.overlap == other.overlap
            && self.support == other.support
            && self.fiber_root_ranks == other.fiber_root_ranks
            && self.witness == other.witness
            && self.parameter_charts == other.parameter_charts
    }
}

impl BezierParameterComponentOverlap2 {
    /// Return the published ranges in source coordinates, using the local record for identity transport.
    pub(crate) fn overlap(&self) -> &RationalBezierIntersectionOverlap2 {
        self.parameter_charts
            .as_ref()
            .map_or(&self.overlap, |charts| &charts.overlap)
    }

    /// Publishes the original parameters of a component certified in a finite
    /// affine chart. Its support, fiber ranks and witness remain in the chart
    /// where they were proved. Repeated transport composes two affine maps.
    /// Identity reuses the existing chart. Each composed scale must be
    /// strictly positive. A failed sign proof, endpoint transport or chart
    /// allocation leaves the caller without a transported correspondence.
    pub(super) fn in_parameter_charts(
        mut self,
        mut maps: [ParameterComponentAffineMap2; 2],
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        if maps
            .iter()
            .all(|map| map.scale == Real::one() && map.offset == Real::zero())
        {
            return Ok(Classification::Decided(self));
        }
        if let Some(charts) = &self.parameter_charts {
            for (map, inner) in maps.iter_mut().zip(&charts.to_source) {
                map.offset = &map.scale * &inner.offset + &map.offset;
                map.scale = &map.scale * &inner.scale;
            }
        }
        for map in &maps {
            match real_sign(&map.scale, &policy.strict_counterpart()) {
                Some(RealSign::Positive) => {}
                Some(_) => return Err(CurveError::InvalidBezierRange),
                None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
            }
        }
        let inverse = |map: &ParameterComponentAffineMap2| -> CurveResult<_> {
            let scale = (Real::one() / &map.scale)?;
            Ok(ParameterComponentAffineMap2 {
                offset: -(&map.offset * &scale),
                scale,
            })
        };
        let to_local = [inverse(&maps[0])?, inverse(&maps[1])?];
        let mut endpoints: [[Option<BezierParameter2>; 2]; 2] =
            std::array::from_fn(|_| std::array::from_fn(|_| None));
        for ((range, map), endpoints) in [self.overlap.first_range(), self.overlap.second_range()]
            .into_iter()
            .zip(&maps)
            .zip(&mut endpoints)
        {
            for (parameter, endpoint) in [range.start(), range.end()].into_iter().zip(endpoints) {
                match parameter.affine_image_unbounded(&map.scale, &map.offset, policy)? {
                    Classification::Decided(parameter) => *endpoint = Some(parameter),
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
        }
        let [[first_start, first_end], [second_start, second_end]] = endpoints.map(|pair| {
            pair.map(|parameter| parameter.expect("every component endpoint was transported"))
        });
        self.parameter_charts = Some(
            match crate::storage::share(ParameterComponentAffineCharts2 {
                to_source: maps,
                to_local,
                overlap: RationalBezierIntersectionOverlap2::from_certified_parameters(
                    first_start,
                    first_end,
                    second_start,
                    second_end,
                    self.overlap.orientation(),
                    [self.overlap.includes_start(), self.overlap.includes_end()],
                ),
            }) {
                Ok(charts) => charts,
                Err(error) => return Ok(crate::policy::projection_failure(error)),
            },
        );
        Ok(crate::policy::decided_after_work(self))
    }

    /// Retains closed rectangle-boundary contacts when the selected component
    /// has no positive span in that rectangle. The monotone correspondence
    /// and endpoint inclusion already certify incidence and branch selection.
    /// Its exact parameter images need not be standalone polynomial roots.
    pub(super) fn closed_boundary_contacts(
        &self,
        first: &CurveParameterRange2,
        second: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<BezierParallelPairIntersectionContact2>>> {
        let mut contacts = Vec::new();
        for (axis, range) in [
            (CurveResultantParameter::First, first),
            (CurveResultantParameter::Second, second),
        ] {
            for parameter in [range.start(), range.end()] {
                let mapped = match self.map_curve_parameter(axis, parameter, policy)? {
                    Classification::Decided(Some(mapped)) => mapped,
                    Classification::Decided(None) => continue,
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                };
                let (first_parameter, second_parameter) = match axis {
                    CurveResultantParameter::First => (parameter.clone(), mapped),
                    CurveResultantParameter::Second => (mapped, parameter.clone()),
                };
                let mut included = true;
                for (parameter, range) in [(&first_parameter, first), (&second_parameter, second)] {
                    match CurveParameterDomain2::new(range, None)
                        .contains_finite_parameter(parameter, policy)?
                    {
                        Classification::Decided(true) => {}
                        Classification::Decided(false) => {
                            included = false;
                            break;
                        }
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                }
                if !included {
                    continue;
                }
                for (boundary, owns_boundary) in [
                    (
                        self.overlap().first_range().start(),
                        self.overlap().includes_start(),
                    ),
                    (
                        self.overlap().first_range().end(),
                        self.overlap().includes_end(),
                    ),
                ] {
                    if !owns_boundary {
                        match first_parameter.same_value(&boundary.clone().into(), policy)? {
                            Classification::Decided(true) => included = false,
                            Classification::Decided(false) => {}
                            Classification::Uncertain(reason) => {
                                return Ok(Classification::Uncertain(reason));
                            }
                        }
                    }
                }
                if !included {
                    continue;
                }
                match parallel_pair_contact_parameters_are_retained(
                    &contacts,
                    &first_parameter,
                    &second_parameter,
                    policy,
                )? {
                    Classification::Decided(true) => continue,
                    Classification::Decided(false) => {}
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
                contacts.push(BezierParallelPairIntersectionContact2 {
                    first_parameter,
                    second_parameter,
                    certified_transverse: false,
                    tangent_cross_sign: None,
                    tangent_dot_sign: None,
                });
            }
        }
        Ok(Classification::Decided(contacts))
    }

    /// Map a source parameter to the other source on this correspondence. Endpoints
    /// map to their paired limits, including open limits. For transported cells,
    /// map through the local proof chart and restore the other source coordinate.
    pub(crate) fn map_curve_parameter(
        &self,
        retained_parameter: CurveResultantParameter,
        parameter: &CurveParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<CurveParameter2>>> {
        let Some(charts) = &self.parameter_charts else {
            return self.map_local_curve_parameter(retained_parameter, parameter, policy);
        };
        let axis = match retained_parameter {
            CurveResultantParameter::First => 0,
            CurveResultantParameter::Second => 1,
        };
        let ranges = [charts.overlap.first_range(), charts.overlap.second_range()];
        for (retained, lifted) in [
            (ranges[axis].start(), ranges[1 - axis].start()),
            (ranges[axis].end(), ranges[1 - axis].end()),
        ] {
            let compare = || parameter.same_value(&retained.clone().into(), policy);
            let equal = if let Some(root) = parameter.as_selected_fiber() {
                selected_fiber::strict_fiber_comparison(Some(root), None, policy, compare)
            } else {
                compare()
            };
            if decided!(crate::policy::optional_predicate(equal?), Ok) == Some(true) {
                return Ok(Classification::Decided(Some(lifted.clone().into())));
            }
        }
        let map = &charts.to_local[axis];
        let parameter = decided!(
            parameter.affine_image_unbounded(&map.scale, &map.offset, policy)?,
            Ok
        );
        let parameter =
            match self.map_local_curve_parameter(retained_parameter, &parameter, policy)? {
                Classification::Decided(Some(parameter)) => parameter,
                other => return Ok(other),
            };
        let map = &charts.to_source[1 - axis];
        Ok(parameter
            .affine_image_unbounded(&map.scale, &map.offset, policy)?
            .map(Some))
    }

    /// Dispatch a local parameter to its retained representation. Selected-fiber and
    /// recursive projective images require a strict predicate pass. Other representations
    /// without a supported replay return uncertainty.
    pub(super) fn map_local_curve_parameter(
        &self,
        retained_parameter: CurveResultantParameter,
        parameter: &CurveParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<CurveParameter2>>> {
        let parameter = if let Some(parameter) = parameter.as_bezier_parameter() {
            parameter.clone()
        } else if let Some(parameter) = parameter.as_selected_fiber() {
            return self.map_selected_fiber_parameter(retained_parameter, parameter, policy);
        } else if let Some(parameter) = parameter.as_recursive_projective() {
            return policy.strict_predicate_pass(|| {
                self.map_recursive_projective_parameter(retained_parameter, parameter, policy)
            });
        } else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
        Ok(self
            .map_parameter(retained_parameter, &parameter, policy)?
            .map(|parameter| parameter.map(CurveParameter2::from)))
    }

    /// Maps one compact selected-fiber scalar through this exact component.
    ///
    /// If the retained coordinate is selected by `F(alpha, u) = 0`, the
    /// component support `S(u, v) = 0` is projected only as far as a local
    /// image relation `H(alpha, v) = 0`.  Every isolated image root is replayed
    /// against `S` at the authored `(u, v)` tuple before the component's
    /// certified fiber rank selects the branch. Admit the input and projected
    /// roots separately. Endpoint comparisons, isolation, incidence replay
    /// and rank selection all use strict predicates.
    pub(super) fn map_selected_fiber_parameter(
        &self,
        retained_parameter: CurveResultantParameter,
        parameter: &BezierAlgebraicSelectedFiberParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<CurveParameter2>>> {
        parameter.validate_policy(policy)?;
        let (retained_range, lifted_range) = match retained_parameter {
            CurveResultantParameter::First => {
                (self.overlap.first_range(), self.overlap.second_range())
            }
            CurveResultantParameter::Second => {
                (self.overlap.second_range(), self.overlap.first_range())
            }
        };
        for (retained_endpoint, lifted_endpoint) in [
            (retained_range.start(), lifted_range.start()),
            (retained_range.end(), lifted_range.end()),
        ] {
            match selected_fiber::strict_fiber_comparison(Some(parameter), None, policy, || {
                parameter.cmp_bezier_parameter(retained_endpoint, policy)
            })? {
                Classification::Decided(std::cmp::Ordering::Equal) => {
                    return Ok(Classification::Decided(Some(CurveParameter2::from(
                        lifted_endpoint.clone(),
                    ))));
                }
                Classification::Decided(_) => {}
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
        match selected_fiber::strict_fiber_comparison(Some(parameter), None, policy, || {
            overlap_parameter_is_in_range(
                &CurveParameter2::from_selected_fiber(parameter.clone()),
                retained_range,
                false,
                policy,
            )
        })? {
            Classification::Decided(true) => {}
            Classification::Decided(false) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }

        let swapped_support;
        let support = match retained_parameter {
            CurveResultantParameter::First => self.support.as_ref(),
            CurveResultantParameter::Second => {
                swapped_support = decided!(
                    coefficient_storage(bivariate_swap_parameters(&self.support)),
                    Ok
                );
                &swapped_support
            }
        };
        // The stored fiber rank counts every root on the normalized chart.
        // Clip to lifted_range only after selecting that ranked branch.
        let support_roots = match selected_fiber_polynomial_relation_parameters(
            parameter,
            support,
            &CurveParameterRange2::unit(),
            policy,
        )? {
            Classification::Decided(Some(candidates)) => candidates,
            Classification::Decided(None) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        // All roots of this projection share the first root's authority.
        selected_fiber::strict_fiber_comparison(support_roots.first(), None, policy, || {
            for pair in support_roots.windows(2) {
                match pair[0].cmp_by_refinement(&pair[1], policy)? {
                    Classification::Decided(std::cmp::Ordering::Less) => {}
                    Classification::Decided(std::cmp::Ordering::Equal) => {
                        return Err(CurveError::Topology(
                            "a selected component image isolated one root twice".into(),
                        ));
                    }
                    Classification::Decided(std::cmp::Ordering::Greater) => {
                        return Err(CurveError::Topology(
                            "selected component image roots were not ordered".into(),
                        ));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            let rank = decided!(
                self.resolved_fiber_root_rank(retained_parameter, policy)?,
                Ok
            );
            let Some(mapped) = support_roots.get(rank) else {
                return Ok(Classification::Decided(None));
            };
            match overlap_parameter_is_in_range(
                &CurveParameter2::from_selected_fiber(mapped.clone()),
                lifted_range,
                true,
                policy,
            )? {
                Classification::Decided(true) => {}
                Classification::Decided(false) => return Ok(Classification::Decided(None)),
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "parameter-component-map",
                "selected-fiber-local-image",
            );
            Ok(Classification::Decided(Some(
                mapped.represented_value().map_or_else(
                    || CurveParameter2::from_selected_fiber(mapped.clone()),
                    |value| CurveParameter2::from(BezierParameter2::Exact(value.clone())),
                ),
            )))
        })
    }

    /// Maps one recursively retained scalar through the authored component
    /// without first constructing its global univariate image. The component
    /// is specialized directly in the recursive coefficient tower; its
    /// linear/quadratic image stays there, while higher degree uses the shared
    /// dense projection only for candidate enumeration and exact sheet replay.
    pub(super) fn map_recursive_projective_parameter(
        &self,
        retained_parameter: CurveResultantParameter,
        parameter: &BezierRecursiveProjectiveParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<CurveParameter2>>> {
        parameter.validate_policy(policy)?;
        let (retained_range, lifted_range) = match retained_parameter {
            CurveResultantParameter::First => {
                (self.overlap.first_range(), self.overlap.second_range())
            }
            CurveResultantParameter::Second => {
                (self.overlap.second_range(), self.overlap.first_range())
            }
        };
        for (retained_endpoint, lifted_endpoint) in [
            (retained_range.start(), lifted_range.start()),
            (retained_range.end(), lifted_range.end()),
        ] {
            match parameter.cmp_bezier_parameter(retained_endpoint, policy)? {
                Classification::Decided(std::cmp::Ordering::Equal) => {
                    return Ok(Classification::Decided(Some(CurveParameter2::from(
                        lifted_endpoint.clone(),
                    ))));
                }
                Classification::Decided(_) => {}
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
        match overlap_parameter_is_in_range(
            &CurveParameter2::from_recursive_projective(parameter.clone()),
            retained_range,
            false,
            policy,
        )? {
            Classification::Decided(true) => {}
            Classification::Decided(false) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }

        let swapped_support;
        let support = match retained_parameter {
            CurveResultantParameter::First => self.support.as_ref(),
            CurveResultantParameter::Second => {
                swapped_support = decided!(
                    coefficient_storage(bivariate_swap_parameters(&self.support)),
                    Ok
                );
                &swapped_support
            }
        };
        let Some(equation) = decided!(
            optional_recursive_image(recursive_projective_bivariate_first_parameter_polynomial(
                support,
                parameter,
                bivariate_first_active_degree(support),
            )),
            Ok
        ) else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
        let Some(scalar) = parameter.projective_scalar() else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
        let candidates = decided!(
            recursive_projective_polynomial_parameters(
                &scalar.numerator.field(),
                equation,
                SelectedThirdAxisDomain2::Finite(&CurveParameterRange2::unit()),
                policy,
            )?,
            Ok
        );
        let rank = decided!(
            self.resolved_fiber_root_rank(retained_parameter, policy)?,
            Ok
        );
        let Some(mapped) = candidates.into_iter().nth(rank) else {
            return Ok(Classification::Decided(None));
        };
        match overlap_parameter_is_in_range(&mapped, lifted_range, true, policy)? {
            Classification::Decided(true) => {}
            Classification::Decided(false) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "parameter-component-map",
            "recursive-projective-local-image",
        );
        Ok(Classification::Decided(Some(mapped)))
    }

    /// Return the stored lifted-root index for the retained axis, or recompute it at
    /// the branch witness in the original proof chart.
    pub(super) fn resolved_fiber_root_rank(
        &self,
        retained_parameter: CurveResultantParameter,
        policy: &CurveContext,
    ) -> CurveResult<Classification<usize>> {
        let stored = self.fiber_root_ranks[match retained_parameter {
            CurveResultantParameter::First => 0,
            CurveResultantParameter::Second => 1,
        }];
        if stored != UNKNOWN_PARAMETER_COMPONENT_FIBER_ROOT_RANK {
            return Ok(Classification::Decided(stored));
        }
        parameter_component_fiber_root_rank(
            &self.support,
            &self.witness,
            retained_parameter,
            policy,
        )
    }

    /// Map a local Bézier parameter along this cell. Known endpoints map directly.
    /// For interior points, specialize the support at a represented value or intersect
    /// it with the selected root equation. Filter by lifted range and fiber rank. An
    /// empty candidate set gives no image, and unresolved branch multiplicity is typed.
    pub(super) fn map_parameter(
        &self,
        retained_parameter: CurveResultantParameter,
        parameter: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<BezierParameter2>>> {
        let (retained_range, lifted_range) = match retained_parameter {
            CurveResultantParameter::First => {
                (self.overlap.first_range(), self.overlap.second_range())
            }
            CurveResultantParameter::Second => {
                (self.overlap.second_range(), self.overlap.first_range())
            }
        };
        for (retained_endpoint, lifted_endpoint) in [
            (retained_range.start(), lifted_range.start()),
            (retained_range.end(), lifted_range.end()),
        ] {
            match parameter.same_value(retained_endpoint, policy)? {
                Classification::Decided(true) => {
                    return Ok(Classification::Decided(Some(lifted_endpoint.clone())));
                }
                Classification::Decided(false) => {}
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
        match overlap_parameter_is_in_range(
            &parameter.clone().into(),
            retained_range,
            false,
            policy,
        )? {
            Classification::Decided(true) => {}
            Classification::Decided(false) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }

        let rank = self.fiber_root_ranks[match retained_parameter {
            CurveResultantParameter::First => 0,
            CurveResultantParameter::Second => 1,
        }];
        if let BezierParameter2::Exact(parameter) = parameter {
            let coefficients = match retained_parameter {
                CurveResultantParameter::First => {
                    decided!(
                        coefficient_storage(bivariate_specialize_first(&self.support, parameter)),
                        Ok
                    )
                }
                CurveResultantParameter::Second => {
                    decided!(
                        coefficient_storage(bivariate_specialize_second(&self.support, parameter)),
                        Ok
                    )
                }
            };
            let roots = match polynomial_unit_interval_roots(&coefficients, policy)? {
                Classification::Decided(Some(roots)) => roots,
                Classification::Decided(None) => return Ok(Classification::Decided(None)),
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            };
            if rank != UNKNOWN_PARAMETER_COMPONENT_FIBER_ROOT_RANK {
                let Some(mapped) = roots.get(rank).cloned() else {
                    return Ok(Classification::Decided(None));
                };
                return match overlap_parameter_is_in_range(
                    &mapped.clone().into(),
                    lifted_range,
                    true,
                    policy,
                )? {
                    Classification::Decided(true) => Ok(Classification::Decided(Some(mapped))),
                    Classification::Decided(false) => Ok(Classification::Decided(None)),
                    Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
                };
            }
            let mut candidates = Vec::new();
            for (root_rank, root) in roots.into_iter().enumerate() {
                match overlap_parameter_is_in_range(
                    &root.clone().into(),
                    lifted_range,
                    true,
                    policy,
                )? {
                    Classification::Decided(true) => candidates.push((root_rank, root)),
                    Classification::Decided(false) => {}
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            if candidates.len() <= 1 {
                return Ok(Classification::Decided(
                    candidates.pop().map(|(_, root)| root),
                ));
            }
            let desired_rank = decided!(
                self.resolved_fiber_root_rank(retained_parameter, policy)?,
                Ok
            );
            return Ok(Classification::Decided(
                candidates
                    .into_iter()
                    .find_map(|(rank, root)| (rank == desired_rank).then_some(root)),
            ));
        }

        let BezierParameter2::Algebraic(algebraic) = parameter else {
            unreachable!("Bezier parameters are exact or algebraic")
        };
        let defining = algebraic.polynomial().coefficients();
        let axis_equation = match retained_parameter {
            CurveResultantParameter::First => bivariate_outer_product(defining, &[Real::one()])?,
            CurveResultantParameter::Second => bivariate_outer_product(&[Real::one()], defining)?,
        };
        let config = CurveIntersectionResultantConfig {
            min_precision: PARALLEL_INTERSECTION_RESULTANT_PRECISION,
            max_resultant_degree: MAX_PARALLEL_INTERSECTION_RESULTANT_DEGREE,
        };
        let pairs = decided!(
            bivariate_system_unit_square_solution_pairs(
                &self.support,
                &axis_equation,
                policy,
                config,
            )?,
            Ok
        );
        let mut candidate_pairs = Vec::new();
        for pair in pairs {
            let (candidate_retained, candidate_lifted) = match retained_parameter {
                CurveResultantParameter::First => (&pair.parallel_parameter, &pair.other_parameter),
                CurveResultantParameter::Second => {
                    (&pair.other_parameter, &pair.parallel_parameter)
                }
            };
            match candidate_retained.same_value(parameter, policy)? {
                Classification::Decided(true) => {}
                Classification::Decided(false) => continue,
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
            match overlap_parameter_is_in_range(
                &candidate_lifted.clone().into(),
                lifted_range,
                true,
                policy,
            )? {
                Classification::Decided(true) => {}
                Classification::Decided(false) => continue,
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
            if rank != UNKNOWN_PARAMETER_COMPONENT_FIBER_ROOT_RANK {
                let candidate_rank = decided!(
                    parameter_component_fiber_root_rank(
                        &self.support,
                        &pair,
                        retained_parameter,
                        policy,
                    )?,
                    Ok
                );
                if candidate_rank != rank {
                    continue;
                }
            }
            let candidate_lifted = candidate_lifted.clone();
            candidate_pairs.push((pair, candidate_lifted));
        }
        if candidate_pairs.len() <= 1 {
            return Ok(Classification::Decided(
                candidate_pairs.pop().map(|(_, parameter)| parameter),
            ));
        }
        if rank == UNKNOWN_PARAMETER_COMPONENT_FIBER_ROOT_RANK {
            let desired_rank = decided!(
                self.resolved_fiber_root_rank(retained_parameter, policy)?,
                Ok
            );
            let mut mapped = None;
            for (pair, parameter) in candidate_pairs {
                let candidate_rank = decided!(
                    parameter_component_fiber_root_rank(
                        &self.support,
                        &pair,
                        retained_parameter,
                        policy,
                    )?,
                    Ok
                );
                if candidate_rank == desired_rank && mapped.replace(parameter).is_some() {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
            }
            return Ok(Classification::Decided(mapped));
        }
        Ok(Classification::Uncertain(UncertaintyReason::Boundary))
    }

    /// Intersect both published parameter ranges with the two fragments, transporting
    /// any new cuts through the same correspondence to preserve paired endpoints.
    pub(crate) fn clipped_ranges(
        &self,
        first_fragment: &CurveParameterRange2,
        second_fragment: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<(CurveParameterRange2, CurveParameterRange2)>>> {
        let first_overlap =
            CurveParameterRange2::from_bezier_range(self.overlap().first_range().clone());
        let second_overlap =
            CurveParameterRange2::from_bezier_range(self.overlap().second_range().clone());
        crate::bezier_split::clip_corresponding_parameter_ranges(
            &first_overlap,
            &second_overlap,
            first_fragment,
            second_fragment,
            policy,
            |parameter| self.map_curve_parameter(CurveResultantParameter::First, parameter, policy),
            |parameter| {
                self.map_curve_parameter(CurveResultantParameter::Second, parameter, policy)
            },
        )
    }

    /// Decides component existence without constructing inverse cuts.
    pub(crate) fn has_positive_overlap(
        &self,
        first_fragment: &CurveParameterRange2,
        second_fragment: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        let first_overlap =
            CurveParameterRange2::from_bezier_range(self.overlap().first_range().clone());
        let second_overlap =
            CurveParameterRange2::from_bezier_range(self.overlap().second_range().clone());
        crate::bezier_split::corresponding_parameter_ranges_are_positive(
            &first_overlap,
            &second_overlap,
            first_fragment,
            second_fragment,
            policy,
            |parameter| self.map_curve_parameter(CurveResultantParameter::First, parameter, policy),
        )
    }
}

/// Certify the unit-square graph of `u = t²` for mapping and clipping fixtures.
/// The test setup requires exactly one supported overlap.
#[cfg(test)]
pub(crate) fn nonlinear_parameter_component_overlap_for_test(
    policy: &CurveContext,
) -> BezierParameterComponentOverlap2 {
    // u=t^2 is monotone on the authored square but is not an affine or
    // projective parameter correspondence.
    let support = BivariatePolynomial::new(vec![
        vec![Real::zero(), Real::one()],
        vec![Real::zero()],
        vec![Real::from(-1_i8)],
    ]);
    let branch = BivariatePolynomial::new(vec![vec![Real::one()]]);
    let config = CurveIntersectionResultantConfig {
        min_precision: PARALLEL_INTERSECTION_RESULTANT_PRECISION,
        max_resultant_degree: MAX_PARALLEL_INTERSECTION_RESULTANT_DEGREE,
    };
    let Classification::Decided(Some(component)) =
        parameter_component_system(&[support.clone(), support], &branch, policy, config).unwrap()
    else {
        panic!("the nonlinear parameter component was not certified");
    };
    let [overlap] = component.evidence.component_overlaps.as_slice() else {
        panic!("the nonlinear component omitted its exact support evidence");
    };
    overlap.clone()
}

/// A certified overlap range paired with a branch witness before attaching its shared support.
pub(super) struct ParameterComponentOverlapDraft2 {
    /// Endpoint ranges, orientation and inclusion of this overlap.
    pub(super) overlap: RationalBezierIntersectionOverlap2,
    /// A selected pair on this branch for replaying its two fiber ranks.
    pub(super) witness: BezierParallelIntersectionParameterPair2,
}

/// Carry extracted overlaps and isolated pairs into the residual projection. A
/// strict Bernstein sign on either residual proves there are no further pairs on
/// the unit square. Otherwise project and retain the equations for replay.
/// Reserve the final range owner once and transfer both pair partitions
/// without concatenating them. A refusal withholds the whole projection.
pub(super) fn parallel_candidate_system_from_parameter_components(
    component: ParameterComponentSystem2,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierParallelIntersectionCandidateSystem2>> {
    let ParameterComponentSystem2 {
        evidence,
        residual_equations,
    } = component;
    let mut projected = 'projection: {
        for equation in &residual_equations {
            if bivariate_unit_square_has_strict_bernstein_sign(equation, policy)? {
                break 'projection BezierParallelIntersectionCandidateSystem2::projected(
                    CurveIntersectionCandidates2::NoIntersection,
                    None,
                );
            }
        }
        let candidates = decided!(
            project_parallel_intersection_system(
                &residual_equations[0],
                &residual_equations[1],
                [CurveParameterDomain2::new(&CurveParameterRange2::unit(), None); 2],
                policy,
            )?,
            Ok
        );
        decided!(
            parallel_intersection_candidate_system(residual_equations, candidates, policy)?,
            Ok
        )
    };
    projected.overlaps = decided!(shared_events(evidence.overlaps), Ok);
    projected.component_overlaps = evidence.component_overlaps;
    projected.selected_pairs = evidence.selected_pairs;
    projected.excluded_pairs = evidence.excluded_pairs;
    Ok(crate::policy::decided_after_work(projected))
}

/// Proves one bivariate polynomial nonzero throughout the authored parameter square.
///
/// Tensor-product Bernstein basis functions are nonnegative and sum to one on
/// `[0, 1]^2`, so controls with one strict sign certify that the polynomial has
/// that sign everywhere. A mixed, zero, or undecidable control merely declines
/// this acceleration and leaves the complete resultant path authoritative.
/// Inspect only already-retained scalar facts here: walking or refining a large
/// lazy expression graph would make this optional shortcut unbounded.
/// A refused control table or column stops the query before fallback.
pub(super) fn bivariate_unit_square_strict_bernstein_sign(
    polynomial: &BivariatePolynomial,
    _policy: &CurveContext,
) -> CurveResult<Option<RealSign>> {
    let first_degree = polynomial.coefficients.len().saturating_sub(1);
    let second_degree = polynomial
        .coefficients
        .iter()
        .map(Vec::len)
        .max()
        .unwrap_or_default()
        .saturating_sub(1);
    if polynomial.coefficients.is_empty() || polynomial.coefficients.iter().all(Vec::is_empty) {
        return Ok(None);
    }

    use crate::storage::{collect_exact, require_slots, workspace};
    let second_controls = require_slots(collect_exact(
        polynomial
            .coefficients
            .iter()
            .map(|row| power_to_bernstein_coefficients(row, second_degree)),
    )?)?;
    let mut first_power = require_slots(workspace(second_controls.len()))?;
    let mut strict_sign = None;
    for second_index in 0..=second_degree {
        first_power.clear();
        first_power.extend(second_controls.iter().map(|row| row[second_index].clone()));
        for control in power_to_bernstein_coefficients(&first_power, first_degree)? {
            let Some(sign @ (RealSign::Positive | RealSign::Negative)) = control.immediate_sign()
            else {
                return Ok(None);
            };
            match strict_sign {
                Some(previous) if previous != sign => return Ok(None),
                Some(_) => {}
                None => strict_sign = Some(sign),
            }
        }
    }
    Ok(strict_sign)
}

/// Return whether the tensor Bernstein controls prove the polynomial nonzero on the closed unit square.
pub(super) fn bivariate_unit_square_has_strict_bernstein_sign(
    polynomial: &BivariatePolynomial,
    policy: &CurveContext,
) -> CurveResult<bool> {
    Ok(bivariate_unit_square_strict_bernstein_sign(polynomial, policy)?.is_some())
}

/// Pull the polynomial back to the unit square by the two affine interval charts.
/// A represented point has zero chart scale and specializes its axis exactly.
/// A refused pullback is a storage error even if a later box might separate.
pub(super) fn bivariate_restrict_to_parameter_box(
    polynomial: &BivariatePolynomial,
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
) -> CurveResult<BivariatePolynomial> {
    let first = real_interval_from_parameter(first_parameter);
    let second = real_interval_from_parameter(second_parameter);
    polynomial
        .substitute_affine(
            &(&first.upper - &first.lower),
            &first.lower,
            &(&second.upper - &second.lower),
            &second.lower,
        )
        .map_err(|_| CurveError::StorageUnavailable)
}

/// Seek a nonzero sign over the entire closed fiber range at a selected first
/// coordinate. Try the enclosing rectangle, then Bernstein controls reduced at
/// that coordinate and bounded midpoint subdivision. A zero at either endpoint
/// precludes the certificate. False leaves the fiber for exact projection,
/// including when every control evaluates to zero. Resource failures propagate.
/// Charge one refinement for each attempted fiber split, including those
/// in unsuccessful enclosure passes and the exact fallback. A fallback
/// node still unresolved at depth eight or after at least 64 visits
/// declines exclusion without claiming a root.
pub(crate) fn bivariate_fiber_has_strict_sign_certificate(
    polynomial: &BivariatePolynomial,
    retained: &BezierAlgebraicParameter2,
    fiber_range: &CurveParameterRange2,
    policy: &CurveContext,
) -> CurveResult<Classification<bool>> {
    use crate::storage::{collect_exact, copy, push, singleton, workspace};
    use Classification::{Decided, Uncertain};
    if hypersolve::work_budget::exhaustion().is_some() {
        return Ok(Uncertain(UncertaintyReason::BudgetExhausted));
    }
    let certificate = policy.bounded_exact_predicate_pass(|| -> CurveResult<_> {
        let retained_parameter = BezierParameter2::Algebraic(retained.clone());
        let envelope = |range: &CurveParameterRange2| {
            CurveParameterDomain2::new(range, None)
                .finite_envelope(policy)
                .map(|bounds| bounds.map(|(_, [lower, upper])| [lower.clone(), upper.clone()]))
        };
        let [fiber_lower, fiber_upper] = decided!(envelope(fiber_range)?, Ok);
        let restricted = decided!(
            coefficient_storage(polynomial.substitute_affine(
                &(retained.interval().end() - retained.interval().start()),
                retained.interval().start(),
                &(&fiber_upper - &fiber_lower),
                &fiber_lower,
            )),
            Ok
        );
        if bivariate_unit_square_has_strict_bernstein_sign(&restricted, policy)? {
            return Ok(Decided(true));
        }
        // Refine only scheduling bounds. The selected endpoint authorities remain
        // unchanged, and construction decisions retain the caller's policy.
        let mut endpoints = decided!(workspace(2), Ok);
        for endpoint in [fiber_range.start(), fiber_range.end()] {
            endpoints.push(decided!(
                endpoint.refined_for_finite_envelope(16, policy)?,
                Ok
            ));
        }
        let refined = CurveParameterRange2::new_validated(endpoints.remove(0), endpoints.remove(0));
        let [fiber_lower, fiber_upper] = decided!(envelope(&refined)?, Ok);
        let restricted = decided!(
            coefficient_storage(polynomial.substitute_affine(
                &Real::one(),
                &Real::zero(),
                &(&fiber_upper - &fiber_lower),
                &fiber_lower,
            )),
            Ok
        );
        let fiber_degree = restricted
            .coefficients
            .iter()
            .map(Vec::len)
            .max()
            .unwrap_or_default()
            .saturating_sub(1);
        let controls_by_retained_power = decided!(
            collect_exact(
                restricted
                    .coefficients
                    .iter()
                    .map(|row| power_to_bernstein_coefficients(row, fiber_degree))
            )?,
            Ok
        );
        let mut controls = decided!(workspace(fiber_degree + 1), Ok);
        for fiber_index in 0..=fiber_degree {
            let mut coefficient = decided!(workspace(controls_by_retained_power.len()), Ok);
            coefficient.extend(
                controls_by_retained_power
                    .iter()
                    .map(|row| row[fiber_index].clone()),
            );
            let coefficient = decided!(
                retained
                    .polynomial()
                    .reduce_power_basis(coefficient, policy)?,
                Ok
            );
            controls.push(coefficient);
        }

        // Enclose all selected-center control values once, then perform target
        // subdivision using rational interval averages only. Tightening both the
        // center bracket and scalar precision preserves a fully exact proof while
        // avoiding one nested algebraic sign/GCD calculation per child control.
        let strict = policy.strict_counterpart();
        let mut interval_refinement = BezierParameterRefinement2::new(&retained_parameter, &strict);
        'refine: for (target_steps, precision) in
            [(8, -64), (16, -128), (32, -256), (64, -512), (128, -1024)]
        {
            let parameter = decided!(interval_refinement.refine_to(target_steps)?, Ok);
            if hypersolve::work_budget::exhaustion().is_some() {
                return Ok(Uncertain(UncertaintyReason::BudgetExhausted));
            }
            let mut intervals = decided!(workspace(controls.len()), Ok);
            for control in &controls {
                let Some(bounds) = coefficients_value_interval_on_parameter_interval(
                    control, parameter, precision,
                )?
                else {
                    continue 'refine;
                };
                intervals.push(bounds);
            }
            match rational_interval_bernstein_strict_sign(intervals) {
                Ok(Some(_)) => return Ok(Decided(true)),
                Ok(None) => {}
                Err(error) => return Ok(Uncertain(error.reason())),
            }
        }

        // All target-Bernstein controls share the same selected center. Refine
        // that isolator once for the complete batch before invoking any
        // polynomial GCD. This proves the overwhelmingly common strict-sign case
        // without rebuilding the same high-degree center Sturm sequence for each
        // control independently.
        let mut refinement = BezierParameterRefinement2::new(&retained_parameter, &strict);
        for target_steps in [0, 1, 2, 4, 8, 16, 32, 64] {
            let parameter = decided!(refinement.refine_to(target_steps)?, Ok);
            if hypersolve::work_budget::exhaustion().is_some() {
                return Ok(Uncertain(UncertaintyReason::BudgetExhausted));
            }
            let mut common_sign = None;
            let mut all_decided = true;
            let mut mixed = false;
            for control in &controls {
                let Some(sign) =
                    strict_coefficients_sign_on_parameter_interval(control, parameter, &strict)?
                else {
                    all_decided = false;
                    break;
                };
                if common_sign.is_some_and(|common| common != sign) {
                    mixed = true;
                } else if common_sign.is_none() {
                    common_sign = Some(sign);
                }
            }
            if all_decided {
                if !mixed {
                    return Ok(Decided(matches!(
                        common_sign,
                        Some(RealSign::Positive | RealSign::Negative)
                    )));
                }
                break;
            }
        }

        // Mixed controls can still bound a one-sign polynomial. Repeated
        // de Casteljau subdivision converges to the exact fiber image; each
        // accepted child requires weakly one-sign controls and strict endpoint
        // controls, which also excludes a root on the closed child boundary.
        // Bound the certificate work so genuinely intersecting fibers promptly
        // return to the authoritative projection path.
        let refined_retained_parameter = decided!(refinement.refine_to(64)?, Ok).clone();
        let mut pending = decided!(singleton((controls, 0_u8)), Ok);
        let mut certified_sign = None;
        let mut visited = 0_usize;
        while let Some((controls, depth)) = pending.pop() {
            if hypersolve::work_budget::exhaustion().is_some() {
                return Ok(Uncertain(UncertaintyReason::BudgetExhausted));
            }
            visited += 1;
            let mut signs = decided!(workspace(controls.len()), Ok);
            for control in &controls {
                let sign = if let Some(sign) = strict_coefficients_sign_on_parameter_interval(
                    control,
                    &refined_retained_parameter,
                    &strict,
                )? {
                    sign
                } else {
                    decided!(
                        signed_coefficients_at_parameter(control, &retained_parameter, policy)?,
                        Ok
                    )
                };
                signs.push(sign);
            }
            let endpoints_are_positive = signs.first() == Some(&RealSign::Positive)
                && signs.last() == Some(&RealSign::Positive);
            let endpoints_are_negative = signs.first() == Some(&RealSign::Negative)
                && signs.last() == Some(&RealSign::Negative);
            if signs.first() == Some(&RealSign::Zero)
                || signs.last() == Some(&RealSign::Zero)
                || matches!(
                    (signs.first(), signs.last()),
                    (Some(RealSign::Positive), Some(RealSign::Negative))
                        | (Some(RealSign::Negative), Some(RealSign::Positive))
                )
            {
                // A zero endpoint or opposite strict endpoint signs certify an
                // actual root on this closed child, so further subdivision cannot
                // prove the fiber root-free.
                return Ok(Decided(false));
            }
            let segment_sign = if endpoints_are_positive
                && signs.iter().all(|sign| *sign != RealSign::Negative)
            {
                Some(RealSign::Positive)
            } else if endpoints_are_negative && signs.iter().all(|sign| *sign != RealSign::Positive)
            {
                Some(RealSign::Negative)
            } else {
                None
            };
            if let Some(segment_sign) = segment_sign {
                match certified_sign {
                    Some(previous) if previous != segment_sign => return Ok(Decided(false)),
                    Some(_) => {}
                    None => certified_sign = Some(segment_sign),
                }
                continue;
            }
            if depth == 8 || visited >= 64 {
                return Ok(Decided(false));
            }

            if hypersolve::work_budget::consume(crate::WorkKind::RootRefinement, 1).is_err() {
                return Ok(Uncertain(UncertaintyReason::BudgetExhausted));
            }
            let mut work = controls;
            let degree = work.len().saturating_sub(1);
            let mut left = decided!(workspace(work.len()), Ok);
            let mut right = decided!(workspace(work.len()), Ok);
            left.push(decided!(copy(&work[0]), Ok));
            right.push(decided!(copy(&work[degree]), Ok));
            let half = (Real::one() / Real::from(2_i8))?;
            for level in 1..=degree {
                for index in 0..=degree - level {
                    work[index] = decided!(
                        coefficient_storage(
                            hypersolve::bivariate_arithmetic::scale_polynomial_sum(
                                &work[index],
                                &work[index + 1],
                                &half,
                            )
                        ),
                        Ok
                    );
                }
                left.push(decided!(copy(&work[0]), Ok));
                right.push(decided!(copy(&work[degree - level]), Ok));
            }
            right.reverse();
            decided!(push(&mut pending, (right, depth + 1)), Ok);
            decided!(push(&mut pending, (left, depth + 1)), Ok);
        }
        Ok(Decided(certified_sign.is_some()))
    })?;
    Ok(
        match crate::policy::classification_after_work(certificate) {
            Uncertain(reason) if !reason.is_resource_failure() => Decided(false),
            other => other,
        },
    )
}

/// Try a strict nonzero Horner enclosure on the two parameter bounds before
/// converting the affine pullback to tensor Bernstein controls. Both routes
/// can decline even when the value at the selected pair is nonzero.
pub(super) fn bivariate_parameter_box_strict_sign(
    polynomial: &BivariatePolynomial,
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Option<RealSign>> {
    // Horner enclosures need only linear work in the coefficient grid. Try
    // them before expanding a fresh polynomial in the isolator's affine chart.
    // An unresolved enclosure leaves Bernstein and algebraic replay intact.
    if let Some(sign) = policy.bounded_exact_predicate_pass(|| {
        RealInterval::evaluate_bivariate_power_basis(
            polynomial,
            &real_interval_from_parameter(first_parameter),
            &real_interval_from_parameter(second_parameter),
        )
        .and_then(|interval| interval.strict_nonzero_sign())
    }) {
        return Ok(Some(sign));
    }
    bivariate_unit_square_strict_bernstein_sign(
        &bivariate_restrict_to_parameter_box(polynomial, first_parameter, second_parameter)?,
        policy,
    )
}

/// Certifies a common zero on `[0, 1]^2` by the two-dimensional
/// Poincare-Miranda theorem.
///
/// Strict Bernstein signs prove the first equation has opposite signs on the
/// two vertical faces and the second has opposite signs on the horizontal
/// faces. Swapping the equations is equivalent. This is only an existence
/// certificate; its caller is responsible for associating the zero with an
/// isolated pair of resultant roots. A refused face row returns a
/// storage error before trying the other orientation.
pub(super) fn bivariate_unit_square_has_poincare_miranda_root(
    first: &BivariatePolynomial,
    second: &BivariatePolynomial,
    policy: &CurveContext,
) -> CurveResult<bool> {
    let zero = Real::zero();
    let one = Real::one();
    for (vertical, horizontal) in [(first, second), (second, first)] {
        let left = univariate_unit_interval_strict_bernstein_sign(
            &bivariate_specialize_first(vertical, &zero)?,
            policy,
        )?;
        let right = univariate_unit_interval_strict_bernstein_sign(
            &bivariate_specialize_first(vertical, &one)?,
            policy,
        )?;
        if !strict_signs_are_opposite(left, right) {
            continue;
        }
        let bottom = univariate_unit_interval_strict_bernstein_sign(
            &bivariate_specialize_second(horizontal, &zero)?,
            policy,
        )?;
        let top = univariate_unit_interval_strict_bernstein_sign(
            &bivariate_specialize_second(horizontal, &one)?,
            policy,
        )?;
        if strict_signs_are_opposite(bottom, top) {
            return Ok(true);
        }
    }
    Ok(false)
}

/// Applies an exact midpoint-Jacobian row preconditioner before the
/// Poincare-Miranda test. The adjugate of the midpoint Jacobian makes the
/// transformed midpoint Jacobian a scalar multiple of the identity. A nonzero
/// determinant preserves the common-zero set. Success still requires opposing
/// strict face signs. Finite refinement need not produce such a box.
/// A refused derivative grid or midpoint row aborts the certificate.
pub(super) fn bivariate_unit_square_has_preconditioned_poincare_miranda_root(
    first: &BivariatePolynomial,
    second: &BivariatePolynomial,
    policy: &CurveContext,
) -> CurveResult<bool> {
    if bivariate_unit_square_has_poincare_miranda_root(first, second, policy)? {
        return Ok(true);
    }
    let half = (Real::one() / Real::from(2_i8))?;
    let evaluate_midpoint = |polynomial: &BivariatePolynomial, axis| -> CurveResult<Real> {
        let derivative = polynomial.partial_derivative(axis)?;
        Ok(Real::eval_poly(
            &bivariate_specialize_first(&derivative, &half)?,
            &half,
        ))
    };
    let first_first = evaluate_midpoint(first, CurveResultantParameter::First)?;
    let first_second = evaluate_midpoint(first, CurveResultantParameter::Second)?;
    let second_first = evaluate_midpoint(second, CurveResultantParameter::First)?;
    let second_second = evaluate_midpoint(second, CurveResultantParameter::Second)?;
    let determinant = &first_first * &second_second - &first_second * &second_first;
    if !matches!(
        real_sign(&determinant, policy),
        Some(RealSign::Positive | RealSign::Negative)
    ) {
        return Ok(false);
    }
    let preconditioned_first = bivariate_subtract(
        &bivariate_scale(first.clone(), &second_second),
        &bivariate_scale(second.clone(), &first_second),
    );
    let preconditioned_second = bivariate_subtract(
        &bivariate_scale(second.clone(), &first_first),
        &bivariate_scale(first.clone(), &second_first),
    );
    bivariate_unit_square_has_poincare_miranda_root(
        &preconditioned_first,
        &preconditioned_second,
        policy,
    )
}

/// Proves that one Cartesian pair of isolated resultant roots is a common
/// bivariate zero. Each coordinate interval isolates exactly one root of the
/// corresponding projection polynomial; Poincare-Miranda supplies a common
/// zero in their rectangle, so its coordinates must be the represented roots.
///
/// This helper is sound only when `first_parameter` and `second_parameter`
/// came from the two resultant projections of `first` and `second`.
pub(super) fn projected_bivariate_parameter_pair_has_box_root(
    first: &BivariatePolynomial,
    second: &BivariatePolynomial,
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<bool> {
    if !matches!(first_parameter, BezierParameter2::Algebraic(_))
        || !matches!(second_parameter, BezierParameter2::Algebraic(_))
    {
        return Ok(false);
    }
    Ok(
        crate::storage::require_slots(refine_parameter_pair_for_certificate(
            first_parameter,
            second_parameter,
            policy,
            |first_parameter, second_parameter| {
                let restricted_first =
                    bivariate_restrict_to_parameter_box(first, first_parameter, second_parameter)?;
                let restricted_second =
                    bivariate_restrict_to_parameter_box(second, first_parameter, second_parameter)?;
                Ok(
                    bivariate_unit_square_has_preconditioned_poincare_miranda_root(
                        &restricted_first,
                        &restricted_second,
                        policy,
                    )?
                    .then_some(()),
                )
            },
        )?)?
        .is_some(),
    )
}

/// Seek a strict sign on successively narrower Cartesian boxes. Completing the
/// scheduled refinements without separation permits algebraic replay. A work
/// denial is terminal for this attempt even if an earlier box is still valid.
pub(crate) fn bivariate_parameter_pair_strict_sign_by_refinement(
    polynomial: &BivariatePolynomial,
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<RealSign>>> {
    refine_parameter_pair_for_certificate(
        first_parameter,
        second_parameter,
        policy,
        |first, second| bivariate_parameter_box_strict_sign(polynomial, first, second, policy),
    )
}

/// Shares incremental parameter refinement across the predicates of one
/// certificate query. Declining this finite schedule leaves exact replay
/// authoritative. An unchanged box is never evaluated twice. A refusal
/// on either axis interrupts the schedule before the next evaluation.
pub(super) fn refine_parameter_pair_for_certificate<T>(
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
    policy: &CurveContext,
    mut evaluate: impl FnMut(&BezierParameter2, &BezierParameter2) -> CurveResult<Option<T>>,
) -> CurveResult<Classification<Option<T>>> {
    let mut first_refinement = BezierParameterRefinement2::new(first_parameter, policy);
    let mut second_refinement = BezierParameterRefinement2::new(second_parameter, policy);
    let mut previous_box = None;
    for target_steps in [0, 2, 4, 8, 16, 32] {
        let refined_first = decided!(first_refinement.refine_to(target_steps)?, Ok);
        let refined_second = decided!(second_refinement.refine_to(target_steps)?, Ok);
        if previous_box
            .as_ref()
            .is_some_and(|(first, second)| first == refined_first && second == refined_second)
        {
            break;
        }
        previous_box = Some((refined_first.clone(), refined_second.clone()));
        if let Some(certificate) = evaluate(refined_first, refined_second)? {
            return Ok(crate::policy::decided_after_work(Some(certificate)));
        }
    }
    Ok(crate::policy::decided_after_work(None))
}

/// Extract components on the unit parameter square with the strict selector
/// `branch > 0` and no additional derivative-scale constraints.
pub(super) fn parameter_component_system(
    equations: &[BivariatePolynomial; 2],
    branch: &BivariatePolynomial,
    policy: &CurveContext,
    config: CurveIntersectionResultantConfig,
) -> CurveResult<Classification<Option<ParameterComponentSystem2>>> {
    parameter_component_system_with_selector(
        equations.each_ref(),
        &ParameterComponentSelector2::Positive(branch, None),
        policy,
        config,
    )
}

/// Try each retained axis for a rational or implicit component, certify its selected
/// cells, then repeat on the two quotient equations. Preserve deduplicated overlaps
/// and selected/excluded pairs with the residual system for further projection.
/// Before any certified extraction, a declined search returns no system or the
/// retained blocker. A reported work or storage denial ends the extraction.
pub(super) fn parameter_component_system_with_selector(
    equations: [&BivariatePolynomial; 2],
    selector: &ParameterComponentSelector2<'_>,
    policy: &CurveContext,
    config: CurveIntersectionResultantConfig,
) -> CurveResult<Classification<Option<ParameterComponentSystem2>>> {
    // Borrow the input until a certified division gives us an owned
    // quotient pair. A repeated equation can use the same source twice.
    let mut residual: Option<[BivariatePolynomial; 2]> = None;
    let mut collected = ParameterComponentEvidence2::default();
    loop {
        let current = residual.as_ref().map_or(equations, |pair| pair.each_ref());
        let mut blocker = None;
        let mut next_component = None;
        for retained_parameter in [
            CurveResultantParameter::Second,
            CurveResultantParameter::First,
        ] {
            let report = parameter_component_bivariate_polynomial_system_complete(
                current[0],
                current[1],
                retained_parameter,
                config,
            );
            match report.status {
                BivariatePolynomialComponentStatus::StorageUnavailable => {
                    return Ok(Classification::Uncertain(
                        UncertaintyReason::StorageUnavailable,
                    ));
                }
                BivariatePolynomialComponentStatus::BudgetExhausted => {
                    return Ok(Classification::Uncertain(
                        UncertaintyReason::BudgetExhausted,
                    ));
                }
                BivariatePolynomialComponentStatus::Rational => {
                    let Some(reduced_equations) = report.reduced_equations else {
                        continue;
                    };
                    let map = CurveIntersectionParameterLiftMap {
                        cofactor_row: 0,
                        numerator_coefficients: report.numerator_coefficients,
                        denominator_coefficients: report.denominator_coefficients,
                    };
                    match certify_rational_parameter_component_map_with_selector(
                        current,
                        selector,
                        retained_parameter,
                        &map,
                        policy,
                    )? {
                        Classification::Decided(Some(evidence)) => {
                            next_component = Some((evidence, reduced_equations));
                            break;
                        }
                        Classification::Decided(None) => {}
                        Classification::Uncertain(reason) if reason.is_resource_failure() => {
                            return Ok(Classification::Uncertain(reason));
                        }
                        Classification::Uncertain(reason) => blocker = Some(reason),
                    }
                }
                BivariatePolynomialComponentStatus::UndecidedCoefficient => {
                    blocker = Some(UncertaintyReason::RealSign);
                }
                BivariatePolynomialComponentStatus::Implicit => {
                    let (Some(component), Some(reduced_equations)) =
                        (report.implicit_component, report.reduced_equations)
                    else {
                        blocker = Some(UncertaintyReason::Boundary);
                        continue;
                    };
                    match certify_regular_implicit_parameter_component_with_selector(
                        &component,
                        selector,
                        retained_parameter,
                        policy,
                        config,
                    )? {
                        Classification::Decided(Some(evidence)) => {
                            next_component = Some((evidence, reduced_equations));
                            break;
                        }
                        Classification::Decided(None) => {
                            blocker = Some(UncertaintyReason::Boundary)
                        }
                        Classification::Uncertain(reason) if reason.is_resource_failure() => {
                            return Ok(Classification::Uncertain(reason));
                        }
                        Classification::Uncertain(reason) => blocker = Some(reason),
                    }
                }
                BivariatePolynomialComponentStatus::EmptyEquation
                | BivariatePolynomialComponentStatus::UnsupportedLiftedDegree
                | BivariatePolynomialComponentStatus::DegreeBoundExceeded
                | BivariatePolynomialComponentStatus::NoSupportedComponent
                | BivariatePolynomialComponentStatus::DeterminantError
                | BivariatePolynomialComponentStatus::InterpolationFailed
                | BivariatePolynomialComponentStatus::DivisionFailed => {}
            }
        }
        let Some((evidence, reduced_equations)) = next_component else {
            let Some(residual_equations) = residual else {
                return Ok(blocker
                    .map_or_else(|| Classification::Decided(None), Classification::Uncertain));
            };
            return Ok(Classification::Decided(Some(ParameterComponentSystem2 {
                evidence: collected,
                residual_equations,
            })));
        };
        collected = decided!(collected.merge(evidence), Ok);
        for equation in &reduced_equations {
            if bivariate_unit_square_has_strict_bernstein_sign(equation, policy)? {
                return Ok(Classification::Decided(Some(ParameterComponentSystem2 {
                    evidence: collected,
                    residual_equations: reduced_equations,
                })));
            }
        }
        residual = Some(reduced_equations);
    }
}

/// Certifies the complete unit-square image of one finite-event implicit component.
///
/// A globally graphical component takes the ordered-fiber fast path. The
/// general path partitions at both projection derivatives and all authored
/// square boundaries, proves every event incidence through isolated exact
/// fiber tubes, and emits one doubly monotone oriented overlap cell per edge.
/// Projection folds, transverse domain crossings, isolated boundary touches,
/// and isolated singular vertices are accepted. The parent intersection engine
/// replays axis-wide and boundary-coincident components against constant-image
/// geometry. When ordinary certification fails, a cold fallback first removes
/// component multiplicity. Exact projection degeneration then gates removal of
/// selected-branch-zero factors before the same topology proof is retried.
pub(super) fn certify_regular_implicit_parameter_component_with_selector(
    component: &BivariatePolynomial,
    selector: &ParameterComponentSelector2<'_>,
    retained_parameter: CurveResultantParameter,
    policy: &CurveContext,
    config: CurveIntersectionResultantConfig,
) -> CurveResult<Classification<Option<ParameterComponentEvidence2>>> {
    match selector {
        ParameterComponentSelector2::Positive(branch, None) => {
            certify_regular_implicit_parameter_component(
                component,
                branch,
                retained_parameter,
                policy,
                config,
            )
        }
        ParameterComponentSelector2::Positive(_, Some(_))
        | ParameterComponentSelector2::ParallelPair { .. } => {
            certify_parallel_pair_implicit_parameter_component(
                component,
                selector,
                retained_parameter,
                policy,
                config,
            )
        }
    }
}

/// Split a common component along detected selector boundaries and certify
/// each resulting factor. Publish their combined evidence only if both succeed.
///
/// A parallel-pair selector is piecewise: a selector boundary can vanish on
/// one component while the remaining exact predicates still select or reject
/// that complete component. Sending the unreduced product to the cell builder
/// makes `component = boundary = 0` look positive-dimensional and prevents an
/// otherwise regular sibling from being published. Split only after exact
/// division, certify both supports independently, and merge their correlated
/// evidence. This is deliberately separate from the ordinary `branch > 0`
/// path, where a branch-zero factor is always excluded rather than selected by
/// another predicate.
#[cold]
#[inline(never)]
pub(super) fn certify_parallel_pair_implicit_parameter_component(
    component: &BivariatePolynomial,
    selector: &ParameterComponentSelector2<'_>,
    retained_parameter: CurveResultantParameter,
    policy: &CurveContext,
    config: CurveIntersectionResultantConfig,
) -> CurveResult<Classification<Option<ParameterComponentEvidence2>>> {
    let boundaries = decided!(selector.boundary_polynomials(), Ok);
    let [first, second] = match split_parameter_component_at_selector_boundary(
        component,
        &boundaries,
        retained_parameter,
        config,
    ) {
        Classification::Decided(Some(split)) => split,
        Classification::Decided(None) => {
            return certify_implicit_parameter_component_once_with_selector(
                component,
                selector,
                retained_parameter,
                policy,
                config,
            );
        }
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };

    let first = match certify_parallel_pair_implicit_parameter_component(
        &first,
        selector,
        retained_parameter,
        policy,
        config,
    )? {
        Classification::Decided(Some(evidence)) => evidence,
        Classification::Decided(None) => return Ok(Classification::Decided(None)),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    let second = match certify_parallel_pair_implicit_parameter_component(
        &second,
        selector,
        retained_parameter,
        policy,
        config,
    )? {
        Classification::Decided(Some(evidence)) => evidence,
        Classification::Decided(None) => return Ok(Classification::Decided(None)),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    Ok(first.merge(second).map(Some))
}

/// Finds one proper exact factor shared by a component and selector boundary.
///
/// Direct division covers the common and cheapest case where the selector
/// boundary itself is a factor. Hypersolve's component report supplies the
/// exact GCD quotient when the boundary has additional factors. Both axis
/// orientations are attempted, and every accepted split is replayed through
/// exact bivariate division before topology sees either child.
/// A missing proof permits another axis. A refused quotient or
/// boundary copy stops the split before publishing either child.
pub(super) fn split_parameter_component_at_selector_boundary(
    component: &BivariatePolynomial,
    boundaries: &[BivariatePolynomial],
    retained_parameter: CurveResultantParameter,
    config: CurveIntersectionResultantConfig,
) -> Classification<Option<[BivariatePolynomial; 2]>> {
    if hypersolve::work_budget::exhaustion().is_some() {
        return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
    }
    let component_degree = bivariate_storage_bidegree_sum(component);
    if component_degree <= 1 {
        return Classification::Decided(None);
    }
    let alternate_parameter = match retained_parameter {
        CurveResultantParameter::First => CurveResultantParameter::Second,
        CurveResultantParameter::Second => CurveResultantParameter::First,
    };
    for boundary in boundaries {
        let boundary_degree = bivariate_storage_bidegree_sum(boundary);
        if boundary_degree == 0
            || decided!(optional_predicate(boundary.exact_quotient(component))).is_some()
        {
            continue;
        }
        if let Some(quotient) = decided!(optional_predicate(component.exact_quotient(boundary)))
            && proper_parameter_component_split(component_degree, boundary, &quotient)
        {
            return Classification::Decided(Some([
                decided!(crate::storage::copy_bivariate(boundary)),
                quotient,
            ]));
        }
        for parameter in [retained_parameter, alternate_parameter] {
            let report = parameter_component_bivariate_polynomial_system_complete(
                component, boundary, parameter, config,
            );
            if report.status == BivariatePolynomialComponentStatus::StorageUnavailable {
                return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
            }
            if report.status == BivariatePolynomialComponentStatus::BudgetExhausted {
                return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
            }
            if !matches!(
                report.status,
                BivariatePolynomialComponentStatus::Rational
                    | BivariatePolynomialComponentStatus::Implicit
            ) {
                continue;
            }
            let Some([quotient, _]) = report.reduced_equations else {
                continue;
            };
            let Some(factor) = decided!(optional_predicate(component.exact_quotient(&quotient)))
            else {
                continue;
            };
            if proper_parameter_component_split(component_degree, &factor, &quotient) {
                return Classification::Decided(Some([factor, quotient]));
            }
        }
    }
    Classification::Decided(None)
}

/// Attempt the finite-event cell proof for a strictly positive selector.
/// Preserve successful evidence and resource failures. Otherwise try exact
/// factor reduction before repeating the cell proof.
pub(super) fn certify_regular_implicit_parameter_component(
    component: &BivariatePolynomial,
    branch: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    policy: &CurveContext,
    config: CurveIntersectionResultantConfig,
) -> CurveResult<Classification<Option<ParameterComponentEvidence2>>> {
    let initial = certify_implicit_parameter_component_once(
        component,
        branch,
        retained_parameter,
        policy,
        config,
    )?;
    if matches!(initial, Classification::Decided(Some(_))) || initial.is_resource_failure() {
        return Ok(initial);
    }
    certify_regular_implicit_parameter_component_fallback(
        component,
        branch,
        retained_parameter,
        policy,
        config,
        initial,
    )
}

/// A selector divisible by the entire component is zero there and selects no
/// cells. Otherwise try removing repeated factors, then factors on which the
/// selector vanishes, while retaining the original selector on every retry.
/// A work or storage failure ends the search before an empty result can be issued.
#[cold]
#[inline(never)]
pub(super) fn certify_regular_implicit_parameter_component_fallback(
    component: &BivariatePolynomial,
    branch: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    policy: &CurveContext,
    config: CurveIntersectionResultantConfig,
    initial: Classification<Option<ParameterComponentEvidence2>>,
) -> CurveResult<Classification<Option<ParameterComponentEvidence2>>> {
    let initial = crate::policy::classification_after_work(initial);
    if initial.is_resource_failure() {
        return Ok(initial);
    }
    if decided!(optional_predicate(branch.exact_quotient(component)), Ok).is_some() {
        return Ok(Classification::Decided(Some(
            ParameterComponentEvidence2::default(),
        )));
    }
    let mut fallback = initial;
    let mut multiplicity_reduced = None;
    let reduced = decided!(
        reduce_implicit_parameter_component_multiplicity(component, retained_parameter, config,),
        Ok
    );
    if let Some(reduced) = reduced
        && reduced != *component
    {
        fallback = certify_implicit_parameter_component_once(
            &reduced,
            branch,
            retained_parameter,
            policy,
            config,
        )?;
        if matches!(fallback, Classification::Decided(Some(_))) || fallback.is_resource_failure() {
            return Ok(fallback);
        }
        multiplicity_reduced = Some(reduced);
    }

    let support = multiplicity_reduced.as_ref().unwrap_or(component);
    match bivariate_unit_square_projection_is_degenerate(support, branch, policy)? {
        Classification::Decided(true) => {}
        Classification::Decided(false) => return Ok(fallback),
        Classification::Uncertain(reason) if reason.is_resource_failure() => {
            return Ok(Classification::Uncertain(reason));
        }
        // The gate is only an optimization. A capped equality decision must
        // not suppress the exact component extractor that the prior path ran.
        Classification::Uncertain(_) => {}
    }
    let reduced = match remove_implicit_parameter_component_zero_branch_factors(
        support,
        branch,
        retained_parameter,
        config,
    ) {
        Classification::Decided(Some(reduced)) => reduced,
        Classification::Decided(None) => return Ok(fallback),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    if bivariate_storage_bidegree_sum(&reduced) == 0 {
        return Ok(Classification::Decided(Some(
            ParameterComponentEvidence2::default(),
        )));
    }
    fallback = certify_implicit_parameter_component_once(
        &reduced,
        branch,
        retained_parameter,
        policy,
        config,
    )?;
    if matches!(fallback, Classification::Decided(Some(_))) || fallback.is_resource_failure() {
        return Ok(fallback);
    }

    let square_free = match reduce_implicit_parameter_component_multiplicity(
        &reduced,
        retained_parameter,
        config,
    ) {
        Classification::Decided(Some(square_free)) => square_free,
        Classification::Decided(None) => return Ok(fallback),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    if square_free == reduced {
        return Ok(fallback);
    }
    certify_implicit_parameter_component_once(
        &square_free,
        branch,
        retained_parameter,
        policy,
        config,
    )
}

/// Strip factors on which the strict-positive selector vanishes identically.
/// Exact divisibility of the selector by the remaining component returns a unit.
/// Otherwise try both projection axes, accepting a common-factor quotient only
/// when its stored bidegree sum decreases. Return the last quotient after any
/// progress, or `None` when neither axis supplies a reduction. The caller tests
/// the original selector on the surviving support, including negative branches.
/// Storage and work failures discard earlier reductions.
#[cold]
#[inline(never)]
pub(super) fn remove_implicit_parameter_component_zero_branch_factors(
    component: &BivariatePolynomial,
    branch: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    config: CurveIntersectionResultantConfig,
) -> Classification<Option<BivariatePolynomial>> {
    if hypersolve::work_budget::exhaustion().is_some() {
        return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
    }
    let alternate_parameter = match retained_parameter {
        CurveResultantParameter::First => CurveResultantParameter::Second,
        CurveResultantParameter::Second => CurveResultantParameter::First,
    };
    let mut reduced = decided!(crate::storage::copy_bivariate(component));
    let mut changed = false;
    loop {
        if decided!(optional_predicate(branch.exact_quotient(&reduced))).is_some() {
            return crate::storage::first_variable(&[Real::one()]).map(Some);
        }
        let degree = bivariate_storage_bidegree_sum(&reduced);
        let mut next = None;
        for parameter in [retained_parameter, alternate_parameter] {
            let report = parameter_component_bivariate_polynomial_system_complete(
                &reduced, branch, parameter, config,
            );
            if report.status == BivariatePolynomialComponentStatus::StorageUnavailable {
                return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
            }
            if report.status == BivariatePolynomialComponentStatus::BudgetExhausted {
                return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
            }
            if !matches!(
                report.status,
                BivariatePolynomialComponentStatus::Rational
                    | BivariatePolynomialComponentStatus::Implicit
            ) {
                continue;
            }
            let Some([candidate, _]) = report.reduced_equations else {
                continue;
            };
            if bivariate_storage_bidegree_sum(&candidate) < degree {
                next = Some(candidate);
                break;
            }
        }
        let Some(next) = next else {
            return Classification::Decided(changed.then_some(reduced));
        };
        reduced = next;
        changed = true;
    }
}

/// Reduce multiplicity along the lifted axis for a subsequent topology proof.
/// A repeated primitive factor of positive lifted degree divides both the
/// component and its lifted derivative. Accept their exact common-factor
/// quotient only on a strict decrease of the stored bidegree sum. If the
/// extractor finds no supported factor, return the current equation, possibly
/// the input. This result alone does not certify global square-freeness.
/// A missing or nondecreasing residual declines the reduction. Exhausted work
/// or refused coefficient storage is reported even after a prior successful division.
#[cold]
#[inline(never)]
pub(super) fn reduce_implicit_parameter_component_multiplicity(
    component: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    config: CurveIntersectionResultantConfig,
) -> Classification<Option<BivariatePolynomial>> {
    if hypersolve::work_budget::exhaustion().is_some() {
        return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
    }
    let differentiated_parameter = match retained_parameter {
        CurveResultantParameter::First => CurveResultantParameter::Second,
        CurveResultantParameter::Second => CurveResultantParameter::First,
    };
    let mut reduced = decided!(crate::storage::copy_bivariate(component));
    loop {
        let derivative = decided!(coefficient_storage(
            reduced.partial_derivative(differentiated_parameter)
        ));
        let report = parameter_component_bivariate_polynomial_system_complete(
            &reduced,
            &derivative,
            retained_parameter,
            config,
        );
        if report.status == BivariatePolynomialComponentStatus::StorageUnavailable {
            return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
        }
        if report.status == BivariatePolynomialComponentStatus::BudgetExhausted {
            return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
        }
        if !matches!(
            report.status,
            BivariatePolynomialComponentStatus::Rational
                | BivariatePolynomialComponentStatus::Implicit
        ) {
            return Classification::Decided(Some(reduced));
        }
        let Some([next, _]) = report.reduced_equations else {
            return Classification::Decided(None);
        };
        if bivariate_storage_bidegree_sum(&next) >= bivariate_storage_bidegree_sum(&reduced) {
            return Classification::Decided(None);
        }
        reduced = next;
    }
}

/// Certify unit-square component pieces selected by a strictly positive branch
/// polynomial, keeping their original parameter order in the evidence.
pub(super) fn certify_implicit_parameter_component_once(
    component: &BivariatePolynomial,
    branch: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    policy: &CurveContext,
    config: CurveIntersectionResultantConfig,
) -> CurveResult<Classification<Option<ParameterComponentEvidence2>>> {
    certify_implicit_parameter_component_once_with_selector(
        component,
        &ParameterComponentSelector2::Positive(branch, None),
        retained_parameter,
        policy,
        config,
    )
}

/// Orient the component and selector boundaries for projection. A selector
/// divisible by the whole component needs no partition and still participates
/// in point selection. Try the graph proof, then finite-event cells if the
/// graph proof declines. Work and storage failures end the attempt.
pub(super) fn certify_implicit_parameter_component_once_with_selector(
    component: &BivariatePolynomial,
    selector: &ParameterComponentSelector2<'_>,
    retained_parameter: CurveResultantParameter,
    policy: &CurveContext,
    config: CurveIntersectionResultantConfig,
) -> CurveResult<Classification<Option<ParameterComponentEvidence2>>> {
    let swapped_component;
    let component = match retained_parameter {
        CurveResultantParameter::First => component,
        CurveResultantParameter::Second => {
            swapped_component = decided!(
                coefficient_storage(bivariate_swap_parameters(component)),
                Ok
            );
            &swapped_component
        }
    };
    let mut selection_boundaries = decided!(selector.boundary_polynomials(), Ok);
    if retained_parameter == CurveResultantParameter::Second {
        for boundary in &mut selection_boundaries {
            *boundary = decided!(coefficient_storage(bivariate_swap_parameters(boundary)), Ok);
        }
    }
    // Retain the original order. An identically zero term cannot partition
    // the support but remains visible to the full selector at each event.
    let mut kept = 0;
    for index in 0..selection_boundaries.len() {
        let quotient = selection_boundaries[index].exact_quotient(component);
        if decided!(optional_predicate(quotient), Ok).is_none() {
            selection_boundaries.swap(kept, index);
            kept += 1;
        }
    }
    selection_boundaries.truncate(kept);

    let graph = certify_regular_implicit_parameter_graph_with_selector(
        component,
        selector,
        &selection_boundaries,
        retained_parameter,
        policy,
        config,
    )?;
    let graph = crate::policy::classification_after_work(graph);
    if matches!(graph, Classification::Decided(Some(_))) || graph.is_resource_failure() {
        return Ok(graph);
    }
    certify_regular_implicit_parameter_cells_with_selector(
        component,
        selector,
        &selection_boundaries,
        retained_parameter,
        policy,
        config,
    )
    .map(crate::policy::classification_after_work)
}

/// Certify one or more ordered simple graphs across the entire retained unit
/// interval. Match endpoint roots by rank, split at lifted turning points,
/// and require all selector boundary intersections to have been ruled out.
/// A selected monotone piece keeps its endpoint order and an interior witness.
/// Return `None` for an inapplicable graph proof, including a horizontal piece.
pub(super) fn certify_regular_implicit_parameter_graph_with_selector(
    component: &BivariatePolynomial,
    selector: &ParameterComponentSelector2<'_>,
    selection_boundaries: &[BivariatePolynomial],
    retained_parameter: CurveResultantParameter,
    policy: &CurveContext,
    config: CurveIntersectionResultantConfig,
) -> CurveResult<Classification<Option<ParameterComponentEvidence2>>> {
    let start_roots = match polynomial_unit_interval_roots(
        &decided!(
            coefficient_storage(bivariate_specialize_first(component, &Real::zero())),
            Ok
        ),
        policy,
    )? {
        Classification::Decided(Some(roots)) if !roots.is_empty() => roots,
        Classification::Decided(_) => return Ok(Classification::Decided(None)),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    let branch_count = start_roots.len();
    let end_roots = match polynomial_unit_interval_roots(
        &decided!(
            coefficient_storage(bivariate_specialize_first(component, &Real::one())),
            Ok
        ),
        policy,
    )? {
        Classification::Decided(Some(roots)) if roots.len() == branch_count => roots,
        Classification::Decided(_) => return Ok(Classification::Decided(None)),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };

    let retained_derivative =
        bivariate_parameter_derivative(component, CurveResultantParameter::First);
    let lifted_derivative =
        bivariate_parameter_derivative(component, CurveResultantParameter::Second);
    match bivariate_system_has_unit_square_solution(component, &lifted_derivative, policy, config)?
    {
        Classification::Decided(false) => {}
        Classification::Decided(true) => return Ok(Classification::Decided(None)),
        Classification::Uncertain(reason) => {
            return Ok(Classification::Uncertain(reason));
        }
    }
    let turning_points = decided!(
        bivariate_system_unit_square_solution_pairs(
            component,
            &retained_derivative,
            policy,
            config,
        )?,
        Ok
    );

    for boundary_value in [Real::zero(), Real::one()] {
        let roots = match polynomial_unit_interval_roots(
            &decided!(
                coefficient_storage(bivariate_specialize_second(component, &boundary_value)),
                Ok
            ),
            policy,
        )? {
            Classification::Decided(Some(roots)) => roots,
            Classification::Decided(None) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
        match lifted_boundary_roots_are_turning_events(
            &roots,
            &boundary_value,
            &turning_points,
            policy,
        )? {
            Classification::Decided(true) => {}
            Classification::Decided(false) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }

    for boundary in selection_boundaries {
        match bivariate_system_has_unit_square_solution(component, boundary, policy, config)? {
            Classification::Decided(false) => {}
            Classification::Decided(true) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
    let mut component_branches = decided!(crate::storage::workspace(branch_count), Ok);
    for (lifted_start, lifted_end) in start_roots.into_iter().zip(end_roots) {
        let mut branch = decided!(crate::storage::workspace(2), Ok);
        branch.extend([
            ParameterComponentPoint {
                retained_parameter: BezierParameter2::Exact(Real::zero()),
                lifted_parameter: lifted_start,
            },
            ParameterComponentPoint {
                retained_parameter: BezierParameter2::Exact(Real::one()),
                lifted_parameter: lifted_end,
            },
        ]);
        component_branches.push(branch);
    }
    for point in turning_points {
        let rank =
            match parameter_component_point_root_rank(component, &point, branch_count, policy)? {
                Classification::Decided(Some(rank)) => rank,
                Classification::Decided(None) => return Ok(Classification::Decided(None)),
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            };
        match insert_parameter_component_point(
            &mut component_branches[rank],
            ParameterComponentPoint {
                retained_parameter: point.parallel_parameter,
                lifted_parameter: point.other_parameter,
            },
            policy,
        )? {
            Classification::Decided(()) => {}
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }

    let mut overlap_drafts = Vec::new();
    for (branch_rank, boundaries) in component_branches.iter().enumerate() {
        for window in boundaries.windows(2) {
            let [start, end] = window else {
                unreachable!("component boundaries are visited in pairs")
            };
            let direction = match start
                .lifted_parameter
                .cmp_by_refinement_with_policy(&end.lifted_parameter, policy)?
            {
                Classification::Decided(std::cmp::Ordering::Equal) => {
                    return Ok(Classification::Decided(None));
                }
                Classification::Decided(direction) => direction,
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            };
            let retained_sample = decided!(
                start
                    .retained_parameter
                    .strict_scalar_between_ordered(&end.retained_parameter, policy)?,
                Ok
            );
            let sample_roots = match polynomial_unit_interval_roots(
                &decided!(
                    coefficient_storage(bivariate_specialize_first(component, &retained_sample)),
                    Ok
                ),
                policy,
            )? {
                Classification::Decided(Some(roots)) if roots.len() == branch_count => roots,
                Classification::Decided(_) => return Ok(Classification::Decided(None)),
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            };
            let lifted_sample = sample_roots[branch_rank].clone();
            let selected_branch = decided!(
                selector.selected_at(
                    retained_parameter,
                    &BezierParameter2::Exact(retained_sample.clone()),
                    &lifted_sample,
                    policy,
                )?,
                Ok
            );
            if selected_branch {
                decided!(
                    crate::storage::push(
                        &mut overlap_drafts,
                        ParameterComponentOverlapDraft2 {
                            overlap: parameter_component_overlap_from_domain(
                                retained_parameter,
                                ParameterComponentDomain {
                                    retained_start: start.retained_parameter.clone(),
                                    retained_end: end.retained_parameter.clone(),
                                    lifted_start: start.lifted_parameter.clone(),
                                    lifted_end: end.lifted_parameter.clone(),
                                },
                                direction,
                            ),
                            witness: rational_parameter_component_pair(
                                retained_parameter,
                                ParameterComponentPoint {
                                    retained_parameter: BezierParameter2::Exact(retained_sample),
                                    lifted_parameter: lifted_sample,
                                },
                            ),
                        }
                    ),
                    Ok
                );
            }
        }
    }
    let support = if retained_parameter == CurveResultantParameter::Second {
        decided!(
            coefficient_storage(bivariate_swap_parameters(component)),
            Ok
        )
    } else {
        decided!(crate::storage::copy_bivariate(component), Ok)
    };
    Ok(
        match parameter_component_evidence_from_drafts(
            overlap_drafts,
            &support,
            Vec::new(),
            Vec::new(),
            policy,
        )? {
            Classification::Decided(evidence) => Classification::Decided(Some(evidence)),
            Classification::Uncertain(reason) => Classification::Uncertain(reason),
        },
    )
}

/// Trace simple root graphs between consecutive retained fibers at folds,
/// turns, selector zeros and the four unit-square boundaries. Specialization
/// that vanishes along a whole boundary declines this chart. Exact side-fiber
/// root counts and ranks govern which tracks continue through each event.
/// Test the selector at the event itself for endpoint inclusion and isolated
/// pairs. Publish evidence in authored axis order only after every track closes.
/// A refused fiber, rank list or track table discards the partial sweep.
pub(super) fn certify_regular_implicit_parameter_cells_with_selector(
    component: &BivariatePolynomial,
    selector: &ParameterComponentSelector2<'_>,
    selection_boundaries: &[BivariatePolynomial],
    retained_parameter: CurveResultantParameter,
    policy: &CurveContext,
    config: CurveIntersectionResultantConfig,
) -> CurveResult<Classification<Option<ParameterComponentEvidence2>>> {
    for boundary in [Real::zero(), Real::one()] {
        for specialized in [
            decided!(
                coefficient_storage(bivariate_specialize_first(component, &boundary)),
                Ok
            ),
            decided!(
                coefficient_storage(bivariate_specialize_second(component, &boundary)),
                Ok
            ),
        ] {
            match polynomial_coefficients_are_identically_zero(&specialized, policy) {
                Classification::Decided(true) => return Ok(Classification::Decided(None)),
                Classification::Decided(false) => {}
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
    }
    let retained_derivative =
        bivariate_parameter_derivative(component, CurveResultantParameter::First);
    let lifted_derivative =
        bivariate_parameter_derivative(component, CurveResultantParameter::Second);
    let folds = decided!(
        bivariate_system_unit_square_solution_pairs(component, &lifted_derivative, policy, config,)?,
        Ok
    );
    let mut critical_points = decided!(crate::storage::workspace(folds.len()), Ok);
    for point in folds {
        let singular = match signed_bivariate_at_parameter_pair(
            &retained_derivative,
            &point.parallel_parameter,
            &point.other_parameter,
            policy,
        )? {
            Classification::Decided(RealSign::Positive | RealSign::Negative) => false,
            Classification::Decided(RealSign::Zero) => true,
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        critical_points.push((point, singular));
    }
    let turns = decided!(
        bivariate_system_unit_square_solution_pairs(
            component,
            &retained_derivative,
            policy,
            config,
        )?,
        Ok
    );
    decided!(
        crate::storage::reserve_for_append(&mut critical_points, turns.len()),
        Ok
    );
    for point in turns {
        let singular = match signed_bivariate_at_parameter_pair(
            &lifted_derivative,
            &point.parallel_parameter,
            &point.other_parameter,
            policy,
        )? {
            Classification::Decided(RealSign::Positive | RealSign::Negative) => false,
            Classification::Decided(RealSign::Zero) => true,
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        critical_points.push((point, singular));
    }
    let mut selection_events = Vec::new();
    for boundary in selection_boundaries {
        match bivariate_system_has_unit_square_solution(component, boundary, policy, config)? {
            Classification::Decided(false) => continue,
            Classification::Decided(true) => {}
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
        let points = decided!(
            bivariate_system_unit_square_solution_pairs(component, boundary, policy, config)?,
            Ok
        );
        for point in points {
            if !selection_events.contains(&point) {
                decided!(crate::storage::push(&mut selection_events, point), Ok);
            }
        }
    }

    let mut fibers = Vec::new();
    for retained_boundary in [Real::zero(), Real::one()] {
        let retained_boundary = BezierParameter2::Exact(retained_boundary);
        match ensure_implicit_parameter_component_fiber(&mut fibers, retained_boundary, policy)? {
            Classification::Decided(_) => {}
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
    for (point, singular) in critical_points {
        let event = ImplicitParameterComponentEvent {
            point: ParameterComponentPoint {
                retained_parameter: point.parallel_parameter,
                lifted_parameter: point.other_parameter,
            },
            domain_boundary: false,
            singular,
            selection_boundary: false,
        };
        match insert_implicit_parameter_component_event(&mut fibers, event, policy)? {
            Classification::Decided(()) => {}
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
    for point in selection_events {
        let event = ImplicitParameterComponentEvent {
            point: ParameterComponentPoint {
                retained_parameter: point.parallel_parameter,
                lifted_parameter: point.other_parameter,
            },
            domain_boundary: false,
            singular: false,
            selection_boundary: true,
        };
        match insert_implicit_parameter_component_event(&mut fibers, event, policy)? {
            Classification::Decided(()) => {}
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
    for retained_boundary in [Real::zero(), Real::one()] {
        let roots = match polynomial_unit_interval_roots(
            &decided!(
                coefficient_storage(bivariate_specialize_first(component, &retained_boundary)),
                Ok
            ),
            policy,
        )? {
            Classification::Decided(Some(roots)) => roots,
            Classification::Decided(None) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        for lifted_parameter in roots {
            let event = ImplicitParameterComponentEvent {
                point: ParameterComponentPoint {
                    retained_parameter: BezierParameter2::Exact(retained_boundary.clone()),
                    lifted_parameter,
                },
                domain_boundary: true,
                singular: false,
                selection_boundary: false,
            };
            match insert_implicit_parameter_component_event(&mut fibers, event, policy)? {
                Classification::Decided(()) => {}
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
    }
    for lifted_boundary in [Real::zero(), Real::one()] {
        let roots = match polynomial_unit_interval_roots(
            &decided!(
                coefficient_storage(bivariate_specialize_second(component, &lifted_boundary)),
                Ok
            ),
            policy,
        )? {
            Classification::Decided(Some(roots)) => roots,
            Classification::Decided(None) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        for retained_parameter in roots {
            let event = ImplicitParameterComponentEvent {
                point: ParameterComponentPoint {
                    retained_parameter,
                    lifted_parameter: BezierParameter2::Exact(lifted_boundary.clone()),
                },
                domain_boundary: true,
                singular: false,
                selection_boundary: false,
            };
            match insert_implicit_parameter_component_event(&mut fibers, event, policy)? {
                Classification::Decided(()) => {}
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
    }

    let mut overlap_drafts = Vec::new();
    let mut selected_pairs = Vec::new();
    let mut excluded_pairs = Vec::new();
    let mut active_tracks: Vec<Option<ImplicitParameterTrack>> = Vec::new();
    for fiber_index in 0..fibers.len() {
        let neighborhoods = match implicit_parameter_event_neighborhoods(
            component,
            &fibers[fiber_index],
            policy,
        )? {
            Classification::Decided(Some(neighborhoods)) => neighborhoods,
            Classification::Decided(None) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let incidence = match implicit_parameter_fiber_incidence(
            component,
            &fibers,
            fiber_index,
            &neighborhoods,
            policy,
        )? {
            Classification::Decided(Some(incidence)) => incidence,
            Classification::Decided(None) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let left_root_count = incidence.left.as_ref().map_or(0, |side| side.roots.len());
        if active_tracks.len() != left_root_count {
            return Ok(Classification::Decided(None));
        }
        let right_root_count = incidence.right.as_ref().map_or(0, |side| side.roots.len());
        let mut next_tracks: Vec<Option<ImplicitParameterTrack>> =
            decided!(crate::storage::defaults(right_root_count), Ok);

        if let (Some(left), Some(right)) = (&incidence.left, &incidence.right) {
            for (left_ranks, right_ranks) in left.gap_ranks.iter().zip(&right.gap_ranks) {
                if left_ranks.len() != right_ranks.len() {
                    return Ok(Classification::Decided(None));
                }
                for (&left_rank, &right_rank) in left_ranks.iter().zip(right_ranks) {
                    let Some(track) = active_tracks[left_rank].take() else {
                        return Ok(Classification::Decided(None));
                    };
                    if next_tracks[right_rank].replace(track).is_some() {
                        return Ok(Classification::Decided(None));
                    }
                }
            }
        }

        for (event_index, event) in fibers[fiber_index].events.iter().enumerate() {
            let event_selected = decided!(
                selector.selected_at(
                    retained_parameter,
                    &event.point.retained_parameter,
                    &event.point.lifted_parameter,
                    policy,
                )?,
                Ok
            );
            if event.selection_boundary {
                decided!(
                    push_unique_parameter_component_pair(
                        if event_selected {
                            &mut selected_pairs
                        } else {
                            &mut excluded_pairs
                        },
                        retained_parameter,
                        event.point.clone(),
                    ),
                    Ok
                );
            }
            let left_ranks = incidence
                .left
                .as_ref()
                .map_or(&[][..], |side| side.event_ranks[event_index].as_slice());
            let right_ranks = incidence
                .right
                .as_ref()
                .map_or(&[][..], |side| side.event_ranks[event_index].as_slice());
            for &rank in left_ranks {
                let Some(track) = active_tracks[rank].take() else {
                    return Ok(Classification::Decided(None));
                };
                match finish_implicit_parameter_track(
                    track,
                    &event.point,
                    event_selected,
                    retained_parameter,
                    &mut overlap_drafts,
                    policy,
                )? {
                    Classification::Decided(Some(())) => {}
                    Classification::Decided(None) => {
                        return Ok(Classification::Decided(None));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            for &rank in right_ranks {
                let Some(right) = incidence.right.as_ref() else {
                    return Ok(Classification::Decided(None));
                };
                let track = match implicit_parameter_track_from_side(
                    selector,
                    retained_parameter,
                    &event.point,
                    right,
                    rank,
                    event_selected,
                    policy,
                )? {
                    Classification::Decided(Some(track)) => track,
                    Classification::Decided(None) => {
                        return Ok(Classification::Decided(None));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                };
                if next_tracks[rank].replace(track).is_some() {
                    return Ok(Classification::Decided(None));
                }
            }
            if left_ranks.is_empty() && right_ranks.is_empty() {
                if event.selection_boundary {
                    continue;
                }
                if event_selected {
                    decided!(
                        push_unique_parameter_component_pair(
                            &mut selected_pairs,
                            retained_parameter,
                            event.point.clone(),
                        ),
                        Ok
                    );
                }
            }
        }
        if active_tracks.iter().any(Option::is_some) || next_tracks.iter().any(Option::is_none) {
            return Ok(Classification::Decided(None));
        }
        active_tracks = next_tracks;
    }
    if !active_tracks.is_empty() {
        return Ok(Classification::Decided(None));
    }
    let support = if retained_parameter == CurveResultantParameter::Second {
        decided!(
            coefficient_storage(bivariate_swap_parameters(component)),
            Ok
        )
    } else {
        decided!(crate::storage::copy_bivariate(component), Ok)
    };
    Ok(
        match parameter_component_evidence_from_drafts(
            overlap_drafts,
            &support,
            selected_pairs,
            excluded_pairs,
            policy,
        )? {
            Classification::Decided(evidence) => Classification::Decided(Some(evidence)),
            Classification::Uncertain(reason) => Classification::Uncertain(reason),
        },
    )
}

/// Check all coefficients under the supplied sign policy. A known nonzero coefficient
/// settles the result even after an undecided sign. An empty coefficient list represents zero.
pub(super) fn polynomial_coefficients_are_identically_zero(
    coefficients: &[Real],
    policy: &CurveContext,
) -> Classification<bool> {
    let mut uncertain = false;
    for coefficient in coefficients {
        match real_sign(coefficient, policy) {
            Some(RealSign::Zero) => {}
            Some(RealSign::Positive | RealSign::Negative) => {
                return Classification::Decided(false);
            }
            None => uncertain = true,
        }
    }
    if uncertain {
        Classification::Uncertain(UncertaintyReason::RealSign)
    } else {
        Classification::Decided(true)
    }
}

/// Locate the retained coordinate in sorted order by exact parameter comparison.
/// Reuse the existing fiber on equality or insert an empty fiber at its rank.
pub(super) fn ensure_implicit_parameter_component_fiber(
    fibers: &mut Vec<ImplicitParameterComponentFiber>,
    retained_parameter: BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<usize>> {
    for index in 0..fibers.len() {
        match retained_parameter
            .cmp_by_refinement_with_policy(&fibers[index].retained_parameter, policy)?
        {
            Classification::Decided(std::cmp::Ordering::Less) => {
                decided!(
                    crate::storage::insert(
                        fibers,
                        index,
                        ImplicitParameterComponentFiber {
                            retained_parameter,
                            events: Vec::new(),
                        },
                    ),
                    Ok
                );
                return Ok(Classification::Decided(index));
            }
            Classification::Decided(std::cmp::Ordering::Equal) => {
                return Ok(Classification::Decided(index));
            }
            Classification::Decided(std::cmp::Ordering::Greater) => {}
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
    decided!(
        crate::storage::push(
            fibers,
            ImplicitParameterComponentFiber {
                retained_parameter,
                events: Vec::new(),
            }
        ),
        Ok
    );
    Ok(Classification::Decided(fibers.len() - 1))
}

/// Insert an event in lifted-coordinate order using the stored retained parameter.
/// At a coincident point keep the union of its domain, singular and selector flags.
/// A failed event reservation can leave an empty scratch fiber. Propagate the
/// failure before using any of these fibers to construct tracks.
pub(super) fn insert_implicit_parameter_component_event(
    fibers: &mut Vec<ImplicitParameterComponentFiber>,
    mut event: ImplicitParameterComponentEvent,
    policy: &CurveContext,
) -> CurveResult<Classification<()>> {
    let fiber_index = decided!(
        ensure_implicit_parameter_component_fiber(
            fibers,
            event.point.retained_parameter.clone(),
            policy,
        )?,
        Ok
    );
    event.point.retained_parameter = fibers[fiber_index].retained_parameter.clone();
    let events = &mut fibers[fiber_index].events;
    for index in 0..events.len() {
        match event
            .point
            .lifted_parameter
            .cmp_by_refinement_with_policy(&events[index].point.lifted_parameter, policy)?
        {
            Classification::Decided(std::cmp::Ordering::Less) => {
                return Ok(crate::storage::insert(events, index, event));
            }
            Classification::Decided(std::cmp::Ordering::Equal) => {
                events[index].domain_boundary |= event.domain_boundary;
                events[index].singular |= event.singular;
                events[index].selection_boundary |= event.selection_boundary;
                return Ok(Classification::Decided(()));
            }
            Classification::Decided(std::cmp::Ordering::Greater) => {}
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
    Ok(crate::storage::push(events, event))
}

/// Isolate one distinct lifted root per event on a common retained fiber. Narrow
/// closed brackets until adjacent brackets are strictly separated and each
/// root count is one. A rootless bracket declines the chart. If a complete
/// pass stalls before certification, return uncertainty.
pub(super) fn implicit_parameter_event_neighborhoods(
    component: &BivariatePolynomial,
    fiber: &ImplicitParameterComponentFiber,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<Vec<ImplicitParameterEventNeighborhood>>>> {
    let mut neighborhoods = decided!(crate::storage::workspace(fiber.events.len()), Ok);
    for event in &fiber.events {
        match implicit_parameter_event_neighborhood(&event.point.lifted_parameter, policy)? {
            Classification::Decided(Some(neighborhood)) => neighborhoods.push(neighborhood),
            Classification::Decided(None) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
    loop {
        let mut progressed = false;
        for neighborhood in &mut neighborhoods {
            match refine_implicit_parameter_event_neighborhood(neighborhood, policy)? {
                Classification::Decided(changed) => progressed |= changed,
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
        let mut disjoint = true;
        for pair in neighborhoods.windows(2) {
            if compare_reals(&pair[0].upper, &pair[1].lower, policy)
                != Some(std::cmp::Ordering::Less)
            {
                disjoint = false;
                break;
            }
        }
        if !disjoint {
            if !progressed {
                return Ok(Classification::Uncertain(UncertaintyReason::Ordering));
            }
            continue;
        }
        let mut isolated = true;
        for neighborhood in &neighborhoods {
            match implicit_parameter_fiber_root_count(
                component,
                &fiber.retained_parameter,
                &neighborhood.lower,
                &neighborhood.upper,
                policy,
            )? {
                Classification::Decided(Some(1)) => {}
                Classification::Decided(Some(0) | None) => {
                    return Ok(Classification::Decided(None));
                }
                Classification::Decided(Some(_)) => isolated = false,
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
        if isolated {
            return Ok(Classification::Decided(Some(neighborhoods)));
        }
        if !progressed {
            return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
        }
    }
}

/// For an exact unit-domain parameter start with the whole unit interval. For
/// an algebraic event use its stored endpoints after checking they are rational
/// and strictly ordered. Retain the selected parameter with the bracket.
pub(super) fn implicit_parameter_event_neighborhood(
    parameter: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<ImplicitParameterEventNeighborhood>>> {
    match parameter {
        BezierParameter2::Exact(_) => Ok(Classification::Decided(Some(
            ImplicitParameterEventNeighborhood {
                parameter: parameter.clone(),
                lower: Real::zero(),
                upper: Real::one(),
            },
        ))),
        BezierParameter2::Algebraic(algebraic) => {
            let lower = algebraic.interval().start().clone();
            let upper = algebraic.interval().end().clone();
            if lower.exact_rational_ref().is_none() || upper.exact_rational_ref().is_none() {
                return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
            }
            if compare_reals(&lower, &upper, policy) != Some(std::cmp::Ordering::Less) {
                return Ok(Classification::Uncertain(UncertaintyReason::Ordering));
            }
            Ok(Classification::Decided(Some(
                ImplicitParameterEventNeighborhood {
                    parameter: parameter.clone(),
                    lower,
                    upper,
                },
            )))
        }
    }
}

/// Narrow a bracket around its selected parameter. Exact coordinates move each
/// distinct bound strictly toward the value, preferring rational separators.
/// Rational endpoints use their exact midpoint. Algebraic isolators attempt up to
/// eight native subdivisions. Report whether the bounds or the parameter
/// representation advanced. An exhausted refinement cannot count as progress.
pub(super) fn refine_implicit_parameter_event_neighborhood(
    neighborhood: &mut ImplicitParameterEventNeighborhood,
    policy: &CurveContext,
) -> CurveResult<Classification<bool>> {
    let mut progressed = false;
    match &neighborhood.parameter {
        BezierParameter2::Exact(value) => {
            for (bound, is_lower) in [
                (&mut neighborhood.lower, true),
                (&mut neighborhood.upper, false),
            ] {
                let (left, right) = if is_lower {
                    (&*bound, value)
                } else {
                    (value, &*bound)
                };
                match compare_reals(left, right, policy) {
                    Some(std::cmp::Ordering::Equal) => continue,
                    Some(std::cmp::Ordering::Less) => {}
                    Some(std::cmp::Ordering::Greater) | None => {
                        return Ok(Classification::Uncertain(UncertaintyReason::Ordering));
                    }
                }
                if hypersolve::work_budget::consume(crate::WorkKind::RootRefinement, 1).is_err() {
                    return Ok(Classification::Uncertain(
                        UncertaintyReason::BudgetExhausted,
                    ));
                }
                *bound = hypersolve::represented_root::scalar_in_open_interval(left, right);
                progressed = true;
            }
        }
        BezierParameter2::Algebraic(_) => {
            let next = decided!(
                neighborhood
                    .parameter
                    .clone()
                    .refined_isolating_interval(8, policy)?,
                Ok
            );
            if hypersolve::work_budget::exhaustion().is_some() {
                return Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted,
                ));
            }
            match &next {
                BezierParameter2::Exact(_) => progressed = true,
                BezierParameter2::Algebraic(algebraic) => {
                    progressed = neighborhood.lower != *algebraic.interval().start()
                        || neighborhood.upper != *algebraic.interval().end();
                    neighborhood.lower = algebraic.interval().start().clone();
                    neighborhood.upper = algebraic.interval().end().clone();
                }
            }
            neighborhood.parameter = next;
        }
    }
    Ok(Classification::Decided(progressed))
}

/// Count distinct unit-square roots in the closed lifted window. At an exact
/// retained coordinate, specialize and compare each unit root to both bounds.
/// At an algebraic coordinate, count using its selected representation and
/// rational window bounds, retaining the solver’s certainty and work outcome.
/// An identically zero fiber supplies no finite count.
pub(super) fn implicit_parameter_fiber_root_count(
    component: &BivariatePolynomial,
    retained_parameter: &BezierParameter2,
    lifted_lower: &Real,
    lifted_upper: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<usize>>> {
    if let BezierParameter2::Exact(retained_parameter) = retained_parameter {
        let roots = match polynomial_unit_interval_roots(
            &decided!(
                coefficient_storage(bivariate_specialize_first(component, retained_parameter)),
                Ok
            ),
            policy,
        )? {
            Classification::Decided(Some(roots)) => roots,
            Classification::Decided(None) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
        let lower = BezierParameter2::Exact(lifted_lower.clone());
        let upper = BezierParameter2::Exact(lifted_upper.clone());
        let mut count = 0;
        for root in roots {
            let lower_order = decided!(root.cmp_by_refinement_with_policy(&lower, policy)?, Ok);
            let upper_order = decided!(root.cmp_by_refinement_with_policy(&upper, policy)?, Ok);
            if lower_order != std::cmp::Ordering::Less && upper_order != std::cmp::Ordering::Greater
            {
                count += 1;
            }
        }
        return Ok(Classification::Decided(Some(count)));
    }

    let BezierParameter2::Algebraic(retained_parameter) = retained_parameter else {
        unreachable!("exact retained fibers returned above")
    };
    if lifted_lower.exact_rational_ref().is_none() || lifted_upper.exact_rational_ref().is_none() {
        return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
    }
    let representation = parameter_representation(retained_parameter, policy)?;
    let report = count_bivariate_fiber_roots_at_algebraic_parameter_closed(
        component,
        CurveResultantParameter::First,
        &representation,
        lifted_lower,
        lifted_upper,
        policy.predicate_policy(),
    );
    if report.certainty == PredicateCertainty::Approximate {
        policy.observe_approximate_512();
    }
    Ok(match report.status {
        AlgebraicFiberRootCountStatus::StorageUnavailable => {
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        }
        AlgebraicFiberRootCountStatus::BudgetExhausted => {
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        }
        AlgebraicFiberRootCountStatus::Counted => {
            Classification::Decided(report.distinct_root_count)
        }
        AlgebraicFiberRootCountStatus::IdenticallyZeroFiber => Classification::Decided(None),
        AlgebraicFiberRootCountStatus::EndpointRoot
        | AlgebraicFiberRootCountStatus::InvalidEvidence
        | AlgebraicFiberRootCountStatus::InvalidInterval
        | AlgebraicFiberRootCountStatus::UnsupportedCoefficient
        | AlgebraicFiberRootCountStatus::Undecided => {
            Classification::Uncertain(UncertaintyReason::Predicate)
        }
    })
}

/// Choose one sample between the event fiber and each adjacent fiber. Move the
/// samples inward until the bracket crossings and branch counts certify local
/// incidence on both available sides. Each replacement sample costs a
/// refinement unit, in addition to root isolation and algebraic refinement.
/// A side on the domain boundary can decline the chart.
pub(super) fn implicit_parameter_fiber_incidence(
    component: &BivariatePolynomial,
    fibers: &[ImplicitParameterComponentFiber],
    fiber_index: usize,
    neighborhoods: &[ImplicitParameterEventNeighborhood],
    policy: &CurveContext,
) -> CurveResult<Classification<Option<ImplicitParameterFiberIncidence>>> {
    if hypersolve::work_budget::exhaustion().is_some() {
        return Ok(Classification::Uncertain(
            UncertaintyReason::BudgetExhausted,
        ));
    }
    let fiber = &fibers[fiber_index];
    let mut left_sample = if fiber_index == 0 {
        None
    } else {
        match fibers[fiber_index - 1]
            .retained_parameter
            .strict_scalar_between_ordered(&fiber.retained_parameter, policy)?
        {
            Classification::Decided(sample) => Some(sample),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    };
    let mut right_sample = if fiber_index + 1 == fibers.len() {
        None
    } else {
        match fiber
            .retained_parameter
            .strict_scalar_between_ordered(&fibers[fiber_index + 1].retained_parameter, policy)?
        {
            Classification::Decided(sample) => Some(sample),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    };

    let mut retained_refinement =
        BezierParameterRefinement2::new(&fiber.retained_parameter, policy);
    let mut retained_refinement_steps = 0_usize;
    loop {
        let left = match left_sample.as_ref() {
            Some(sample) => match implicit_parameter_fiber_side(
                component,
                &fiber.retained_parameter,
                sample,
                neighborhoods,
                policy,
            )? {
                Classification::Decided(ImplicitParameterFiberSideAttempt::Certified(side)) => {
                    Some(side)
                }
                Classification::Decided(ImplicitParameterFiberSideAttempt::Retry) => None,
                Classification::Decided(ImplicitParameterFiberSideAttempt::Boundary) => {
                    return Ok(Classification::Decided(None));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            },
            None => None,
        };
        let right = match right_sample.as_ref() {
            Some(sample) => match implicit_parameter_fiber_side(
                component,
                &fiber.retained_parameter,
                sample,
                neighborhoods,
                policy,
            )? {
                Classification::Decided(ImplicitParameterFiberSideAttempt::Certified(side)) => {
                    Some(side)
                }
                Classification::Decided(ImplicitParameterFiberSideAttempt::Retry) => None,
                Classification::Decided(ImplicitParameterFiberSideAttempt::Boundary) => {
                    return Ok(Classification::Decided(None));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            },
            None => None,
        };
        let left_ready = left_sample.is_none() || left.is_some();
        let right_ready = right_sample.is_none() || right.is_some();
        if left_ready
            && right_ready
            && implicit_parameter_fiber_incidence_counts_are_valid(fiber, &left, &right)
        {
            return Ok(Classification::Decided(Some(
                ImplicitParameterFiberIncidence { left, right },
            )));
        }

        let moves = usize::from(left_sample.is_some()) + usize::from(right_sample.is_some());
        if hypersolve::work_budget::consume(crate::WorkKind::RootRefinement, moves).is_err() {
            return Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
        }
        retained_refinement_steps = retained_refinement_steps.saturating_add(8);
        let refined_retained = decided!(
            retained_refinement.refine_to(retained_refinement_steps)?,
            Ok
        )
        .clone();
        if hypersolve::work_budget::exhaustion().is_some() {
            return Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
        }
        if let Some(sample) = left_sample.take() {
            left_sample = match BezierParameter2::Exact(sample)
                .strict_scalar_between_ordered(&refined_retained, policy)?
            {
                Classification::Decided(sample) => Some(sample),
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            };
        }
        if let Some(sample) = right_sample.take() {
            right_sample = match refined_retained
                .strict_scalar_between_ordered(&BezierParameter2::Exact(sample), policy)?
            {
                Classification::Decided(sample) => Some(sample),
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            };
        }
    }
}

/// Certify the root order at a sample strictly to one side of the event. Require
/// each bracket edge to be free of crossings in the open interval between the
/// sample and event. Classify each ordered sample root into a bracket or gap.
/// An edge crossing or a root on a bracket edge requests a closer sample.
/// A whole boundary equation or a sample root on the unit-square boundary
/// prevents this chart from supplying the side.
pub(super) fn implicit_parameter_fiber_side(
    component: &BivariatePolynomial,
    retained_parameter: &BezierParameter2,
    sample: &Real,
    neighborhoods: &[ImplicitParameterEventNeighborhood],
    policy: &CurveContext,
) -> CurveResult<Classification<ImplicitParameterFiberSideAttempt>> {
    let sample_parameter = BezierParameter2::Exact(sample.clone());
    let (range_start, range_end) =
        match sample_parameter.cmp_by_refinement_with_policy(retained_parameter, policy)? {
            Classification::Decided(std::cmp::Ordering::Less) => {
                (&sample_parameter, retained_parameter)
            }
            Classification::Decided(std::cmp::Ordering::Greater) => {
                (retained_parameter, &sample_parameter)
            }
            Classification::Decided(std::cmp::Ordering::Equal) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Ordering));
            }
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
    for neighborhood in neighborhoods {
        for lifted_boundary in [&neighborhood.lower, &neighborhood.upper] {
            match polynomial_is_rootless_on_open_parameter_range(
                &decided!(
                    coefficient_storage(bivariate_specialize_second(component, lifted_boundary)),
                    Ok
                ),
                range_start,
                range_end,
                policy,
            )? {
                Classification::Decided(Some(true)) => {}
                Classification::Decided(Some(false)) => {
                    return Ok(Classification::Decided(
                        ImplicitParameterFiberSideAttempt::Retry,
                    ));
                }
                Classification::Decided(None) => {
                    return Ok(Classification::Decided(
                        ImplicitParameterFiberSideAttempt::Boundary,
                    ));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
    }

    let roots = match polynomial_unit_interval_roots(
        &decided!(
            coefficient_storage(bivariate_specialize_first(component, sample)),
            Ok
        ),
        policy,
    )? {
        Classification::Decided(Some(roots)) => roots,
        Classification::Decided(None) => {
            return Ok(Classification::Decided(
                ImplicitParameterFiberSideAttempt::Boundary,
            ));
        }
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    let zero = BezierParameter2::Exact(Real::zero());
    let one = BezierParameter2::Exact(Real::one());
    let mut event_ranks: Vec<Vec<usize>> =
        decided!(crate::storage::defaults(neighborhoods.len()), Ok);
    let mut gap_ranks: Vec<Vec<usize>> = decided!(
        crate::storage::defaults(neighborhoods.len().saturating_add(1)),
        Ok
    );
    for (rank, root) in roots.iter().enumerate() {
        for boundary in [&zero, &one] {
            match root.cmp_by_refinement_with_policy(boundary, policy)? {
                Classification::Decided(std::cmp::Ordering::Equal) => {
                    return Ok(Classification::Decided(
                        ImplicitParameterFiberSideAttempt::Boundary,
                    ));
                }
                Classification::Decided(_) => {}
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
        let mut placed = false;
        for (event_index, neighborhood) in neighborhoods.iter().enumerate() {
            let lower = BezierParameter2::Exact(neighborhood.lower.clone());
            match root.cmp_by_refinement_with_policy(&lower, policy)? {
                Classification::Decided(std::cmp::Ordering::Less) => {
                    decided!(crate::storage::push(&mut gap_ranks[event_index], rank), Ok);
                    placed = true;
                    break;
                }
                Classification::Decided(std::cmp::Ordering::Equal) => {
                    return Ok(Classification::Decided(
                        ImplicitParameterFiberSideAttempt::Retry,
                    ));
                }
                Classification::Decided(std::cmp::Ordering::Greater) => {}
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
            let upper = BezierParameter2::Exact(neighborhood.upper.clone());
            match root.cmp_by_refinement_with_policy(&upper, policy)? {
                Classification::Decided(std::cmp::Ordering::Less) => {
                    decided!(
                        crate::storage::push(&mut event_ranks[event_index], rank),
                        Ok
                    );
                    placed = true;
                    break;
                }
                Classification::Decided(std::cmp::Ordering::Equal) => {
                    return Ok(Classification::Decided(
                        ImplicitParameterFiberSideAttempt::Retry,
                    ));
                }
                Classification::Decided(std::cmp::Ordering::Greater) => {}
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
        if !placed {
            decided!(
                crate::storage::push(&mut gap_ranks[neighborhoods.len()], rank),
                Ok
            );
        }
    }
    Ok(Classification::Decided(
        ImplicitParameterFiberSideAttempt::Certified(ImplicitParameterFiberSide {
            sample: sample.clone(),
            roots,
            event_ranks,
            gap_ranks,
        }),
    ))
}

/// Check the number of neighboring branches at each event. An interior regular
/// event needs two incidences, an interior singular event needs even parity,
/// and a regular boundary event admits at most two. Corresponding gaps must
/// carry equal counts across the fiber and be empty on a lone exterior side.
/// The two side partitions use the event order of this same fiber.
pub(super) fn implicit_parameter_fiber_incidence_counts_are_valid(
    fiber: &ImplicitParameterComponentFiber,
    left: &Option<ImplicitParameterFiberSide>,
    right: &Option<ImplicitParameterFiberSide>,
) -> bool {
    for event_index in 0..fiber.events.len() {
        let incidence_count = left
            .as_ref()
            .map_or(0, |side| side.event_ranks[event_index].len())
            + right
                .as_ref()
                .map_or(0, |side| side.event_ranks[event_index].len());
        if fiber.events[event_index].singular {
            if !fiber.events[event_index].domain_boundary && !incidence_count.is_multiple_of(2) {
                return false;
            }
            continue;
        }
        if if fiber.events[event_index].domain_boundary {
            incidence_count > 2
        } else {
            incidence_count != 2
        } {
            return false;
        }
    }
    match (left, right) {
        (Some(left), Some(right)) => left
            .gap_ranks
            .iter()
            .zip(&right.gap_ranks)
            .all(|(left, right)| left.len() == right.len()),
        (Some(side), None) | (None, Some(side)) => side.gap_ranks.iter().all(Vec::is_empty),
        (None, None) => true,
    }
}

/// Start a track at the event using the specified sample root on its right.
/// Evaluate the selector on the open branch and keep that witness in authored
/// axis order, separately from the selector's inclusion of the starting point.
pub(super) fn implicit_parameter_track_from_side(
    selector: &ParameterComponentSelector2<'_>,
    retained_parameter: CurveResultantParameter,
    start: &ParameterComponentPoint,
    side: &ImplicitParameterFiberSide,
    rank: usize,
    start_included: bool,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<ImplicitParameterTrack>>> {
    let retained_sample = BezierParameter2::Exact(side.sample.clone());
    let selected = decided!(
        selector.selected_at(
            retained_parameter,
            &retained_sample,
            &side.roots[rank],
            policy,
        )?,
        Ok
    );
    Ok(Classification::Decided(Some(ImplicitParameterTrack {
        start: start.clone(),
        witness: rational_parameter_component_pair(
            retained_parameter,
            ParameterComponentPoint {
                retained_parameter: retained_sample,
                lifted_parameter: side.roots[rank].clone(),
            },
        ),
        selected,
        start_included,
    })))
}

/// Require increasing retained coordinates and distinct lifted endpoints to
/// finish a monotone piece. Append a selected piece with its oriented ranges,
/// endpoint inclusion and interior branch witness. An unselected piece with
/// valid endpoint order finishes without adding an overlap.
pub(super) fn finish_implicit_parameter_track(
    track: ImplicitParameterTrack,
    end: &ParameterComponentPoint,
    end_included: bool,
    retained_parameter: CurveResultantParameter,
    overlaps: &mut Vec<ParameterComponentOverlapDraft2>,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<()>>> {
    match track
        .start
        .retained_parameter
        .cmp_by_refinement_with_policy(&end.retained_parameter, policy)?
    {
        Classification::Decided(std::cmp::Ordering::Less) => {}
        Classification::Decided(_) => return Ok(Classification::Decided(None)),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    }
    let direction = match track
        .start
        .lifted_parameter
        .cmp_by_refinement_with_policy(&end.lifted_parameter, policy)?
    {
        Classification::Decided(std::cmp::Ordering::Less) => std::cmp::Ordering::Less,
        Classification::Decided(std::cmp::Ordering::Greater) => std::cmp::Ordering::Greater,
        Classification::Decided(std::cmp::Ordering::Equal) => {
            return Ok(Classification::Decided(None));
        }
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    if track.selected {
        decided!(
            crate::storage::push(
                overlaps,
                ParameterComponentOverlapDraft2 {
                    overlap: parameter_component_overlap_from_domain_with_endpoint_inclusion(
                        retained_parameter,
                        ParameterComponentDomain {
                            retained_start: track.start.retained_parameter,
                            retained_end: end.retained_parameter.clone(),
                            lifted_start: track.start.lifted_parameter,
                            lifted_end: end.lifted_parameter.clone(),
                        },
                        direction,
                        [track.start_included, end_included],
                    ),
                    witness: track.witness,
                }
            ),
            Ok
        );
    }
    Ok(Classification::Decided(Some(())))
}

/// Isolate the unit roots of this power-basis polynomial and test for a root
/// strictly between the two ordered unit parameters. Roots at either endpoint
/// are allowed. An invalid or identically zero polynomial supplies no test.
pub(super) fn polynomial_is_rootless_on_open_parameter_range(
    coefficients: &[Real],
    start: &BezierParameter2,
    end: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<bool>>> {
    let polynomial = match polynomial_from_coefficients(
        decided!(crate::storage::copy(coefficients), Ok),
        policy,
    )? {
        Classification::Decided(Some(polynomial)) => polynomial,
        Classification::Decided(None) => return Ok(Classification::Decided(None)),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    let roots = decided!(
        polynomial.isolate_unit_interval_roots_with_policy(policy)?,
        Ok
    );
    for root in roots {
        let start_order = decided!(root.cmp_by_refinement_with_policy(start, policy)?, Ok);
        let end_order = decided!(root.cmp_by_refinement_with_policy(end, policy)?, Ok);
        if start_order == std::cmp::Ordering::Greater && end_order == std::cmp::Ordering::Less {
            return Ok(Classification::Decided(Some(false)));
        }
    }
    Ok(Classification::Decided(Some(true)))
}

/// Find the zero-based lifted-root rank of a point already certified on this
/// component. The caller supplies the positive number of distinct unit roots
/// on the retained fiber. Exact retained values use ordered root comparison.
/// At an algebraic retained value, the unit endpoints have known ranks. For
/// an interior point, isolate its lifted coordinate from the other fiber roots
/// and count the distinct roots below it. The point-on-component relation is
/// a prerequisite for interpreting a singleton count as identifying this root.
pub(super) fn parameter_component_point_root_rank(
    component: &BivariatePolynomial,
    point: &BezierParallelIntersectionParameterPair2,
    branch_count: usize,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<usize>>> {
    if hypersolve::work_budget::exhaustion().is_some() {
        return Ok(Classification::Uncertain(
            UncertaintyReason::BudgetExhausted,
        ));
    }
    if let BezierParameter2::Exact(retained_parameter) = &point.parallel_parameter {
        let roots = match polynomial_unit_interval_roots(
            &decided!(
                coefficient_storage(bivariate_specialize_first(component, retained_parameter)),
                Ok
            ),
            policy,
        )? {
            Classification::Decided(Some(roots)) if roots.len() == branch_count => roots,
            Classification::Decided(_) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
        let mut blocker = None;
        for (rank, root) in roots.into_iter().enumerate() {
            match root.cmp_by_refinement_with_policy(&point.other_parameter, policy)? {
                Classification::Decided(std::cmp::Ordering::Equal) => {
                    return Ok(Classification::Decided(Some(rank)));
                }
                Classification::Decided(_) => {}
                Classification::Uncertain(reason) if reason.is_resource_failure() => {
                    return Ok(Classification::Uncertain(reason));
                }
                Classification::Uncertain(reason) => blocker = Some(reason),
            }
        }
        return Ok(blocker.map_or(Classification::Decided(None), Classification::Uncertain));
    }

    let BezierParameter2::Algebraic(retained_parameter) = &point.parallel_parameter else {
        unreachable!("exact retained parameters returned above")
    };
    let retained_representation = parameter_representation(retained_parameter, policy)?;
    let rank = match &point.other_parameter {
        BezierParameter2::Exact(lifted_parameter) => {
            match compare_reals(lifted_parameter, &Real::zero(), policy) {
                Some(std::cmp::Ordering::Equal) => return Ok(Classification::Decided(Some(0))),
                Some(std::cmp::Ordering::Less) | None => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
                }
                Some(std::cmp::Ordering::Greater) => {}
            }
            match compare_reals(lifted_parameter, &Real::one(), policy) {
                Some(std::cmp::Ordering::Equal) => {
                    return Ok(Classification::Decided(Some(branch_count - 1)));
                }
                Some(std::cmp::Ordering::Greater) | None => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
                }
                Some(std::cmp::Ordering::Less) => {}
            }
            let mut window = ImplicitParameterEventNeighborhood {
                parameter: point.other_parameter.clone(),
                lower: Real::zero(),
                upper: Real::one(),
            };
            loop {
                if !decided!(
                    refine_implicit_parameter_event_neighborhood(&mut window, policy)?,
                    Ok
                ) {
                    return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
                }
                match algebraic_fiber_root_rank_in_isolator(
                    component,
                    &retained_representation,
                    &window.lower,
                    &window.upper,
                    branch_count,
                    policy,
                )? {
                    Classification::Decided(Some(rank)) => break rank,
                    Classification::Decided(None) => {}
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
        }
        BezierParameter2::Algebraic(_) => {
            let mut refinement = BezierParameterRefinement2::new(&point.other_parameter, policy);
            let mut refinement_steps = 0_usize;
            let mut current = point.other_parameter.clone();
            loop {
                match &current {
                    BezierParameter2::Exact(lifted_parameter) => {
                        return parameter_component_point_root_rank(
                            component,
                            &BezierParallelIntersectionParameterPair2 {
                                parallel_parameter: point.parallel_parameter.clone(),
                                other_parameter: BezierParameter2::Exact(lifted_parameter.clone()),
                            },
                            branch_count,
                            policy,
                        );
                    }
                    BezierParameter2::Algebraic(lifted_parameter) => {
                        match algebraic_fiber_root_rank_in_isolator(
                            component,
                            &retained_representation,
                            lifted_parameter.interval().start(),
                            lifted_parameter.interval().end(),
                            branch_count,
                            policy,
                        )? {
                            Classification::Decided(Some(rank)) => break rank,
                            Classification::Decided(None) => {}
                            Classification::Uncertain(reason) => {
                                return Ok(Classification::Uncertain(reason));
                            }
                        }
                    }
                }
                refinement_steps = refinement_steps.saturating_add(8);
                let next = decided!(refinement.refine_to(refinement_steps)?, Ok);
                if hypersolve::work_budget::exhaustion().is_some() {
                    return Ok(Classification::Uncertain(
                        UncertaintyReason::BudgetExhausted,
                    ));
                }
                if *next == current {
                    return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
                }
                current = next.clone();
            }
        }
    };
    Ok(Classification::Decided(Some(rank)))
}

/// Accept a bracket strictly inside the unit interval when its open interior
/// has one fiber root and neither endpoint is a root. Counting distinct roots
/// from zero through the lower bound then gives the rank, including a root at
/// zero. Return no rank for a bracket requiring further separation. Transport
/// the solver’s certainty and propagate a resource refusal from either count.
pub(super) fn algebraic_fiber_root_rank_in_isolator(
    component: &BivariatePolynomial,
    retained_parameter: &hypersolve::AlgebraicRootRepresentation,
    lifted_lower: &Real,
    lifted_upper: &Real,
    branch_count: usize,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<usize>>> {
    if !matches!(
        compare_reals(&Real::zero(), lifted_lower, policy),
        Some(std::cmp::Ordering::Less)
    ) || !matches!(
        compare_reals(lifted_upper, &Real::one(), policy),
        Some(std::cmp::Ordering::Less)
    ) {
        return Ok(Classification::Decided(None));
    }
    let isolator_report = count_bivariate_fiber_roots_at_algebraic_parameter(
        component,
        CurveResultantParameter::First,
        retained_parameter,
        lifted_lower,
        lifted_upper,
        policy.predicate_policy(),
    );
    if isolator_report.certainty == PredicateCertainty::Approximate {
        policy.observe_approximate_512();
    }
    match isolator_report.status {
        AlgebraicFiberRootCountStatus::StorageUnavailable => {
            return Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable,
            ));
        }
        AlgebraicFiberRootCountStatus::BudgetExhausted => {
            return Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
        }
        AlgebraicFiberRootCountStatus::Counted => match isolator_report.distinct_root_count {
            Some(1) => {}
            Some(_) => return Ok(Classification::Decided(None)),
            None => return Ok(Classification::Uncertain(UncertaintyReason::Predicate)),
        },
        AlgebraicFiberRootCountStatus::EndpointRoot => {
            return Ok(Classification::Decided(None));
        }
        AlgebraicFiberRootCountStatus::IdenticallyZeroFiber => {
            return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
        }
        AlgebraicFiberRootCountStatus::InvalidEvidence
        | AlgebraicFiberRootCountStatus::InvalidInterval
        | AlgebraicFiberRootCountStatus::UnsupportedCoefficient
        | AlgebraicFiberRootCountStatus::Undecided => {
            return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
        }
    }

    let rank_report = count_bivariate_fiber_roots_at_algebraic_parameter_closed(
        component,
        CurveResultantParameter::First,
        retained_parameter,
        &Real::zero(),
        lifted_lower,
        policy.predicate_policy(),
    );
    if rank_report.certainty == PredicateCertainty::Approximate {
        policy.observe_approximate_512();
    }
    Ok(match rank_report.status {
        AlgebraicFiberRootCountStatus::StorageUnavailable => {
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        }
        AlgebraicFiberRootCountStatus::BudgetExhausted => {
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        }
        AlgebraicFiberRootCountStatus::Counted => match rank_report.distinct_root_count {
            Some(rank) if rank < branch_count => Classification::Decided(Some(rank)),
            Some(_) => Classification::Decided(None),
            None => Classification::Uncertain(UncertaintyReason::Predicate),
        },
        AlgebraicFiberRootCountStatus::IdenticallyZeroFiber => {
            Classification::Uncertain(UncertaintyReason::Boundary)
        }
        AlgebraicFiberRootCountStatus::EndpointRoot
        | AlgebraicFiberRootCountStatus::InvalidEvidence
        | AlgebraicFiberRootCountStatus::InvalidInterval
        | AlgebraicFiberRootCountStatus::UnsupportedCoefficient
        | AlgebraicFiberRootCountStatus::Undecided => {
            Classification::Uncertain(UncertaintyReason::Predicate)
        }
    })
}

/// Insert a turning point in retained-coordinate order on a single graph.
/// Reuse an equal pair. Different lifted coordinates over the same retained
/// coordinate cannot both describe that graph.
pub(super) fn insert_parameter_component_point(
    points: &mut Vec<ParameterComponentPoint>,
    point: ParameterComponentPoint,
    policy: &CurveContext,
) -> CurveResult<Classification<()>> {
    let mut index = 0;
    while index < points.len() {
        match point
            .retained_parameter
            .cmp_by_refinement_with_policy(&points[index].retained_parameter, policy)?
        {
            Classification::Decided(std::cmp::Ordering::Less) => break,
            Classification::Decided(std::cmp::Ordering::Greater) => index += 1,
            Classification::Decided(std::cmp::Ordering::Equal) => {
                return match point
                    .lifted_parameter
                    .cmp_by_refinement_with_policy(&points[index].lifted_parameter, policy)?
                {
                    Classification::Decided(std::cmp::Ordering::Equal) => {
                        Ok(Classification::Decided(()))
                    }
                    Classification::Decided(_) => {
                        Ok(Classification::Uncertain(UncertaintyReason::Boundary))
                    }
                    Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
                };
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
    Ok(crate::storage::insert(points, index, point))
}

/// Check that every contact with this lifted boundary is either at a retained
/// unit endpoint or among the paired turning points. Compare both coordinates
/// before accepting an interior match.
pub(super) fn lifted_boundary_roots_are_turning_events(
    roots: &[BezierParameter2],
    lifted_boundary: &Real,
    turning_points: &[BezierParallelIntersectionParameterPair2],
    policy: &CurveContext,
) -> CurveResult<Classification<bool>> {
    let zero = BezierParameter2::Exact(Real::zero());
    let one = BezierParameter2::Exact(Real::one());
    let lifted_boundary = BezierParameter2::Exact(lifted_boundary.clone());
    for root in roots {
        match root.cmp_by_refinement_with_policy(&zero, policy)? {
            Classification::Decided(std::cmp::Ordering::Equal) => continue,
            Classification::Decided(_) => {}
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
        match root.cmp_by_refinement_with_policy(&one, policy)? {
            Classification::Decided(std::cmp::Ordering::Equal) => continue,
            Classification::Decided(_) => {}
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }

        let mut blocker = None;
        let mut matched = false;
        for point in turning_points {
            match root.cmp_by_refinement_with_policy(&point.parallel_parameter, policy)? {
                Classification::Decided(std::cmp::Ordering::Equal) => {
                    match lifted_boundary
                        .cmp_by_refinement_with_policy(&point.other_parameter, policy)?
                    {
                        Classification::Decided(std::cmp::Ordering::Equal) => {
                            matched = true;
                            break;
                        }
                        Classification::Decided(_) => {}
                        Classification::Uncertain(reason) => blocker = Some(reason),
                    }
                }
                Classification::Decided(_) => {}
                Classification::Uncertain(reason) => blocker = Some(reason),
            }
        }
        if !matched {
            return Ok(blocker.map_or(Classification::Decided(false), Classification::Uncertain));
        }
    }
    Ok(Classification::Decided(true))
}

/// Inspect coefficients of positive powers in the indicated axis. A decided
/// nonzero coefficient proves dependence even when an earlier coefficient had
/// undecided sign. Independence requires every such coefficient to vanish.
pub(super) fn bivariate_polynomial_is_independent_of_parameter(
    polynomial: &BivariatePolynomial,
    parameter: CurveResultantParameter,
    policy: &CurveContext,
) -> Classification<bool> {
    let mut uncertain = false;
    for (first_power, row) in polynomial.coefficients.iter().enumerate() {
        for (second_power, coefficient) in row.iter().enumerate() {
            let depends = match parameter {
                CurveResultantParameter::First => first_power != 0,
                CurveResultantParameter::Second => second_power != 0,
            };
            if !depends {
                continue;
            }
            match real_sign(coefficient, policy) {
                Some(RealSign::Zero) => {}
                Some(RealSign::Positive | RealSign::Negative) => {
                    return Classification::Decided(false);
                }
                None => uncertain = true,
            }
        }
    }
    if uncertain {
        Classification::Uncertain(UncertaintyReason::RealSign)
    } else {
        Classification::Decided(true)
    }
}

/// Exclude a common zero when either equation has strictly signed Bernstein
/// controls on the closed unit square. Otherwise project onto both axes and keep
/// the finite candidates or the degenerate-resultant outcome for the caller.
fn project_bivariate_unit_square_system(
    first: &BivariatePolynomial,
    second: &BivariatePolynomial,
    policy: &CurveContext,
) -> CurveResult<Classification<CurveIntersectionCandidates2>> {
    if hypersolve::work_budget::exhaustion().is_some() {
        return Ok(Classification::Uncertain(
            UncertaintyReason::BudgetExhausted,
        ));
    }
    if bivariate_unit_square_has_strict_bernstein_sign(second, policy)?
        || bivariate_unit_square_has_strict_bernstein_sign(first, policy)?
    {
        return Ok(Classification::Decided(
            CurveIntersectionCandidates2::NoIntersection,
        ));
    }
    project_parallel_intersection_system(
        first,
        second,
        [CurveParameterDomain2::new(&CurveParameterRange2::unit(), None); 2],
        policy,
    )
}

/// Test existence on the closed unit square. One accepted pair suffices.
/// If every candidate fails replay, an undecided pair still blocks an empty
/// result. A degenerate projection needs a component solver.
pub(super) fn bivariate_system_has_unit_square_solution(
    first: &BivariatePolynomial,
    second: &BivariatePolynomial,
    policy: &CurveContext,
    config: CurveIntersectionResultantConfig,
) -> CurveResult<Classification<bool>> {
    let candidates = decided!(
        project_bivariate_unit_square_system(first, second, policy)?,
        Ok
    );
    let (parallel_parameters, other_parameters) = match candidates {
        CurveIntersectionCandidates2::Candidates {
            first_parameters: parallel_parameters,
            second_parameters: other_parameters,
        } => (parallel_parameters, other_parameters),
        CurveIntersectionCandidates2::NoIntersection => {
            return Ok(Classification::Decided(false));
        }
        CurveIntersectionCandidates2::DegenerateResultant => {
            return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
        }
    };

    let mut blocker = None;
    let mut parameter_lifts = [None, None];
    for first_parameter in &parallel_parameters {
        for second_parameter in &other_parameters {
            match replay_bivariate_parameter_pair(
                first,
                second,
                first_parameter,
                second_parameter,
                policy,
                config,
                &mut parameter_lifts,
            )? {
                Classification::Decided(BivariateParameterPairReplay::Rejected) => {}
                Classification::Decided(
                    BivariateParameterPairReplay::Direct
                    | BivariateParameterPairReplay::LinearLift(_, _),
                ) => return Ok(Classification::Decided(true)),
                Classification::Uncertain(reason) if reason.is_resource_failure() => {
                    return Ok(Classification::Uncertain(reason));
                }
                Classification::Uncertain(reason) => blocker = Some(reason),
            }
        }
    }
    Ok(blocker.map_or(Classification::Decided(false), Classification::Uncertain))
}

/// Does projection still require common-component analysis after unit-square
/// exclusion? A vanishing resultant can arise from a factor with no real
/// zeros in the square. Finite intersections do not trigger this gate.
#[cold]
#[inline(never)]
pub(super) fn bivariate_unit_square_projection_is_degenerate(
    first: &BivariatePolynomial,
    second: &BivariatePolynomial,
    policy: &CurveContext,
) -> CurveResult<Classification<bool>> {
    Ok(
        project_bivariate_unit_square_system(first, second, policy)?.map(|candidates| {
            matches!(
                candidates,
                CurveIntersectionCandidates2::DegenerateResultant
            )
        }),
    )
}

/// Replay every pair of projected parameters against the original equations.
/// Keep each accepted parameter pair once. An unresolved pair prevents
/// publication of a partial list, and a degenerate projection requires
/// component analysis before finite pairs can be reported.
pub(super) fn bivariate_system_unit_square_solution_pairs(
    first: &BivariatePolynomial,
    second: &BivariatePolynomial,
    policy: &CurveContext,
    config: CurveIntersectionResultantConfig,
) -> CurveResult<Classification<Vec<BezierParallelIntersectionParameterPair2>>> {
    let candidates = decided!(
        project_bivariate_unit_square_system(first, second, policy)?,
        Ok
    );
    let (parallel_parameters, other_parameters) = match candidates {
        CurveIntersectionCandidates2::Candidates {
            first_parameters: parallel_parameters,
            second_parameters: other_parameters,
        } => (parallel_parameters, other_parameters),
        CurveIntersectionCandidates2::NoIntersection => {
            return Ok(Classification::Decided(Vec::new()));
        }
        CurveIntersectionCandidates2::DegenerateResultant => {
            return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
        }
    };

    let mut blocker = None;
    let mut pairs = Vec::new();
    let mut parameter_lifts = [None, None];
    for first_parameter in parallel_parameters {
        for second_parameter in &other_parameters {
            match replay_bivariate_parameter_pair(
                first,
                second,
                &first_parameter,
                second_parameter,
                policy,
                config,
                &mut parameter_lifts,
            )? {
                Classification::Decided(BivariateParameterPairReplay::Rejected) => {}
                Classification::Decided(
                    BivariateParameterPairReplay::Direct
                    | BivariateParameterPairReplay::LinearLift(_, _),
                ) => {
                    let pair = BezierParallelIntersectionParameterPair2 {
                        parallel_parameter: first_parameter.clone(),
                        other_parameter: second_parameter.clone(),
                    };
                    if !pairs.contains(&pair) {
                        decided!(crate::storage::push(&mut pairs, pair), Ok);
                    }
                }
                Classification::Uncertain(reason) if reason.is_resource_failure() => {
                    return Ok(Classification::Uncertain(reason));
                }
                Classification::Uncertain(reason) => blocker = Some(reason),
            }
        }
    }
    Ok(blocker.map_or(Classification::Decided(pairs), Classification::Uncertain))
}

/// Test the positive-branch specialization of rational component certification.
#[cfg(test)]
pub(super) fn certify_rational_parameter_component_map(
    equations: &[BivariatePolynomial; 2],
    branch: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    map: &CurveIntersectionParameterLiftMap,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<ParameterComponentEvidence2>>> {
    certify_rational_parameter_component_map_with_selector(
        equations.each_ref(),
        &ParameterComponentSelector2::Positive(branch, None),
        retained_parameter,
        map,
        policy,
    )
}

/// Replay both equations on the rational graph and partition its unit-square
/// intersection at selector events. Keep isolated pairs and endpoint inclusion
/// alongside selected ranges. A declined chart leaves the component for another
/// method. A certified empty partition permits removal of this component.
/// An unavailable support, event list, draft or isolated pair blocks the
/// entire partition. The chart borrows both coefficient slices from the map.
pub(super) fn certify_rational_parameter_component_map_with_selector(
    equations: [&BivariatePolynomial; 2],
    selector: &ParameterComponentSelector2<'_>,
    retained_parameter: CurveResultantParameter,
    map: &CurveIntersectionParameterLiftMap,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<ParameterComponentEvidence2>>> {
    if hypersolve::work_budget::exhaustion().is_some() {
        return Ok(Classification::Uncertain(
            UncertaintyReason::BudgetExhausted,
        ));
    }
    let Some(support) = decided!(
        coefficient_storage(rational_parameter_component_support(
            retained_parameter,
            &map.numerator_coefficients,
            &map.denominator_coefficients,
        )),
        Ok
    ) else {
        return Ok(Classification::Decided(None));
    };
    for equation in equations {
        let (cleared, _) = decided!(
            coefficient_storage(bivariate_on_parameter_lift_cleared(
                equation,
                retained_parameter,
                map
            )),
            Ok
        );
        match polynomial_from_coefficients(cleared, policy)? {
            Classification::Decided(None) => {}
            Classification::Decided(Some(_)) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
    }

    let derivative_numerator = decided!(
        coefficient_storage(polynomial_quotient_derivative_numerator(
            &map.numerator_coefficients,
            &map.denominator_coefficients
        )),
        Ok
    );
    let mut parameter_image_map = RationalParameterImageMap2::new(
        &map.numerator_coefficients,
        &map.denominator_coefficients,
        policy,
    );
    let partition = match rational_parameter_component_domains(
        map,
        &derivative_numerator,
        &mut parameter_image_map,
        policy,
    )? {
        Classification::Decided(Some(partition)) => partition,
        Classification::Decided(None) => return Ok(Classification::Decided(None)),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    if partition.domains.is_empty() && partition.isolated_points.is_empty() {
        return Ok(Classification::Decided(Some(
            ParameterComponentEvidence2::default(),
        )));
    }
    let mut selection_events = Vec::new();
    for boundary in decided!(selector.boundary_polynomials(), Ok) {
        let (coefficients, _) = decided!(
            coefficient_storage(bivariate_on_parameter_lift_cleared(
                &boundary,
                retained_parameter,
                map
            )),
            Ok
        );
        let polynomial = match polynomial_from_coefficients(coefficients, policy)? {
            Classification::Decided(Some(polynomial)) => polynomial,
            // A predicate identically zero on this component is not an event:
            // the selector's remaining exact signs decide every cell.  This is
            // essential for tangent-parallel pair components, where the cross
            // product vanishes along the complete correspondence.
            Classification::Decided(None) => continue,
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let roots = decided!(
            polynomial.isolate_unit_interval_roots_with_policy(policy)?,
            Ok
        );
        for root in roots {
            match insert_ordered_parameter_component_boundary(&mut selection_events, root, policy)?
            {
                Classification::Decided(()) => {}
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
    }

    let mut overlap_drafts = decided!(
        crate::storage::workspace(
            partition
                .domains
                .len()
                .saturating_add(selection_events.len())
        ),
        Ok
    );
    let mut selected_pairs = decided!(crate::storage::workspace(selection_events.len()), Ok);
    let mut excluded_pairs = decided!(crate::storage::workspace(selection_events.len()), Ok);
    for (domain, direction) in partition.domains {
        let mut segment_start = ParameterComponentPoint {
            retained_parameter: domain.retained_start.clone(),
            lifted_parameter: domain.lifted_start.clone(),
        };
        let mut start_included = true;
        let mut end_included = true;
        for root in &selection_events {
            match root.cmp_by_refinement_with_policy(&domain.retained_start, policy)? {
                Classification::Decided(std::cmp::Ordering::Less) => continue,
                Classification::Decided(std::cmp::Ordering::Equal) => {
                    start_included = decided!(
                        partition_parameter_component_selector_point(
                            selector,
                            retained_parameter,
                            &ParameterComponentPoint {
                                retained_parameter: domain.retained_start.clone(),
                                lifted_parameter: domain.lifted_start.clone(),
                            },
                            &mut selected_pairs,
                            &mut excluded_pairs,
                            policy,
                        )?,
                        Ok
                    );
                    continue;
                }
                Classification::Decided(std::cmp::Ordering::Greater) => {}
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
            match root.cmp_by_refinement_with_policy(&domain.retained_end, policy)? {
                Classification::Decided(std::cmp::Ordering::Greater) => break,
                Classification::Decided(std::cmp::Ordering::Equal) => {
                    end_included = decided!(
                        partition_parameter_component_selector_point(
                            selector,
                            retained_parameter,
                            &ParameterComponentPoint {
                                retained_parameter: domain.retained_end.clone(),
                                lifted_parameter: domain.lifted_end.clone(),
                            },
                            &mut selected_pairs,
                            &mut excluded_pairs,
                            policy,
                        )?,
                        Ok
                    );
                    break;
                }
                Classification::Decided(std::cmp::Ordering::Less) => {}
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
            let lifted_parameter = match parameter_image_map.image(root)? {
                Classification::Decided(Some(parameter)) => parameter,
                Classification::Decided(None) => return Ok(Classification::Decided(None)),
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            };
            let segment_end = ParameterComponentPoint {
                retained_parameter: root.clone(),
                lifted_parameter,
            };
            let event_included = decided!(
                partition_parameter_component_selector_point(
                    selector,
                    retained_parameter,
                    &segment_end,
                    &mut selected_pairs,
                    &mut excluded_pairs,
                    policy,
                )?,
                Ok
            );
            match append_selected_rational_parameter_component_domain(
                &mut overlap_drafts,
                selector,
                retained_parameter,
                map,
                segment_start,
                segment_end.clone(),
                direction,
                [start_included, event_included],
                policy,
            )? {
                Classification::Decided(Some(())) => {}
                Classification::Decided(None) => return Ok(Classification::Decided(None)),
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
            segment_start = segment_end;
            start_included = event_included;
        }
        match append_selected_rational_parameter_component_domain(
            &mut overlap_drafts,
            selector,
            retained_parameter,
            map,
            segment_start,
            ParameterComponentPoint {
                retained_parameter: domain.retained_end,
                lifted_parameter: domain.lifted_end,
            },
            direction,
            [start_included, end_included],
            policy,
        )? {
            Classification::Decided(Some(())) => {}
            Classification::Decided(None) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
    for point in partition.isolated_points {
        match partition_parameter_component_selector_point(
            selector,
            retained_parameter,
            &point,
            &mut selected_pairs,
            &mut excluded_pairs,
            policy,
        )? {
            Classification::Decided(_) => {}
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
    Ok(
        match parameter_component_evidence_from_drafts(
            overlap_drafts,
            &support,
            selected_pairs,
            excluded_pairs,
            policy,
        )? {
            Classification::Decided(evidence) => Classification::Decided(Some(evidence)),
            Classification::Uncertain(reason) => Classification::Uncertain(reason),
        },
    )
}

/// Test the selector at a strict interior sample of a monotone cell whose
/// selector boundaries have already been isolated. Save the witness and both
/// endpoint decisions when the open cell is selected.
pub(super) fn append_selected_rational_parameter_component_domain(
    overlaps: &mut Vec<ParameterComponentOverlapDraft2>,
    selector: &ParameterComponentSelector2<'_>,
    retained_parameter: CurveResultantParameter,
    map: &CurveIntersectionParameterLiftMap,
    start: ParameterComponentPoint,
    end: ParameterComponentPoint,
    direction: std::cmp::Ordering,
    endpoint_inclusion: [bool; 2],
    policy: &CurveContext,
) -> CurveResult<Classification<Option<()>>> {
    let retained_sample = decided!(
        start
            .retained_parameter
            .strict_scalar_between_ordered(&end.retained_parameter, policy)?,
        Ok
    );
    let lifted_sample = decided!(
        rational_parameter_map_at(map, &retained_sample, policy)?,
        Ok
    );
    let retained_sample = BezierParameter2::Exact(retained_sample);
    let lifted_sample = BezierParameter2::Exact(lifted_sample);
    let selected = decided!(
        selector.selected_at(retained_parameter, &retained_sample, &lifted_sample, policy)?,
        Ok
    );
    if selected {
        let witness = rational_parameter_component_pair(
            retained_parameter,
            ParameterComponentPoint {
                retained_parameter: retained_sample,
                lifted_parameter: lifted_sample,
            },
        );
        decided!(
            crate::storage::push(
                overlaps,
                ParameterComponentOverlapDraft2 {
                    overlap: parameter_component_overlap_from_domain_with_endpoint_inclusion(
                        retained_parameter,
                        ParameterComponentDomain {
                            retained_start: start.retained_parameter,
                            retained_end: end.retained_parameter,
                            lifted_start: start.lifted_parameter,
                            lifted_end: end.lifted_parameter,
                        },
                        direction,
                        endpoint_inclusion,
                    ),
                    witness,
                }
            ),
            Ok
        );
    }
    Ok(Classification::Decided(Some(())))
}

/// Insert a selector event in increasing projection order. Equal algebraic
/// values share an entry even when their isolating descriptions differ.
/// Only a distinct cut requires space. Refusal leaves all previous cuts intact.
pub(super) fn insert_ordered_parameter_component_boundary(
    boundaries: &mut Vec<BezierParameter2>,
    boundary: BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<()>> {
    for index in 0..boundaries.len() {
        match boundary.cmp_by_refinement_with_policy(&boundaries[index], policy)? {
            Classification::Decided(std::cmp::Ordering::Less) => {
                return Ok(crate::storage::insert(boundaries, index, boundary));
            }
            Classification::Decided(std::cmp::Ordering::Equal) => {
                return Ok(Classification::Decided(()));
            }
            Classification::Decided(std::cmp::Ordering::Greater) => {}
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
    Ok(crate::storage::push(boundaries, boundary))
}

/// Evaluate the selector at an exact event and record the pair in authored
/// axis order in the corresponding partition. Return its endpoint inclusion.
pub(super) fn partition_parameter_component_selector_point(
    selector: &ParameterComponentSelector2<'_>,
    retained_parameter: CurveResultantParameter,
    point: &ParameterComponentPoint,
    selected_pairs: &mut Vec<BezierParallelIntersectionParameterPair2>,
    excluded_pairs: &mut Vec<BezierParallelIntersectionParameterPair2>,
    policy: &CurveContext,
) -> CurveResult<Classification<bool>> {
    let selected = decided!(
        selector.selected_at(
            retained_parameter,
            &point.retained_parameter,
            &point.lifted_parameter,
            policy,
        )?,
        Ok
    );
    decided!(
        push_unique_parameter_component_pair(
            if selected {
                selected_pairs
            } else {
                excluded_pairs
            },
            retained_parameter,
            point.clone(),
        ),
        Ok
    );
    Ok(Classification::Decided(selected))
}

/// Selected overlap ranges, their available support evidence and the selected and
/// excluded point pairs from component certification.
#[derive(Default)]
pub(super) struct ParameterComponentEvidence2 {
    /// Oriented ranges and endpoint inclusion for selected one-dimensional pieces.
    pub(super) overlaps: Vec<RationalBezierIntersectionOverlap2>,
    /// Common equation and interior branch witness for each certified map.
    pub(super) component_overlaps: Vec<BezierParameterComponentOverlap2>,
    /// Isolated pairs admitted by the selector in authored axis order.
    pub(super) selected_pairs: Vec<BezierParallelIntersectionParameterPair2>,
    /// Rejected pairs that must also be excluded from residual replay.
    pub(super) excluded_pairs: Vec<BezierParallelIntersectionParameterPair2>,
}

impl ParameterComponentEvidence2 {
    /// Merge each partition independently in discovery order. A pair on
    /// distinct branches can be selected on one and excluded on another.
    /// Refused growth drops the entire provisional merge.
    fn merge(mut self, other: Self) -> Classification<Self> {
        decided!(append_evidence(&mut self.overlaps, other.overlaps));
        decided!(append_evidence(
            &mut self.component_overlaps,
            other.component_overlaps
        ));
        decided!(append_evidence(
            &mut self.selected_pairs,
            other.selected_pairs
        ));
        decided!(append_evidence(
            &mut self.excluded_pairs,
            other.excluded_pairs
        ));
        crate::policy::decided_after_work(self)
    }
}

/// Attach the common support and interior witness to each overlap. In each axis
/// record the witness root's rank when its scalar view permits recovery. An
/// unresolved geometric rank can be replayed later from the support and witness.
/// Only nonempty drafts need a shared support. Copy its coefficient rows
/// once and reserve both output lists before evaluating any rank. A resource
/// refusal withholds all maps, ranges and isolated pairs.
pub(super) fn parameter_component_evidence_from_drafts(
    drafts: Vec<ParameterComponentOverlapDraft2>,
    support: &BivariatePolynomial,
    selected_pairs: Vec<BezierParallelIntersectionParameterPair2>,
    excluded_pairs: Vec<BezierParallelIntersectionParameterPair2>,
    policy: &CurveContext,
) -> CurveResult<Classification<ParameterComponentEvidence2>> {
    if drafts.is_empty() {
        return Ok(crate::policy::decided_after_work(
            ParameterComponentEvidence2 {
                selected_pairs,
                excluded_pairs,
                ..Default::default()
            },
        ));
    }
    let support = match crate::storage::share(decided!(crate::storage::copy_bivariate(support), Ok))
    {
        Ok(support) => support,
        Err(error) => return Ok(crate::policy::projection_failure(error)),
    };
    let mut overlaps = decided!(crate::storage::workspace(drafts.len()), Ok);
    let mut component_overlaps = decided!(crate::storage::workspace(drafts.len()), Ok);
    for draft in drafts {
        let mut ranks = [UNKNOWN_PARAMETER_COMPONENT_FIBER_ROOT_RANK; 2];
        for ((axis, parameter), rank) in [
            (
                CurveResultantParameter::First,
                &draft.witness.parallel_parameter,
            ),
            (
                CurveResultantParameter::Second,
                &draft.witness.other_parameter,
            ),
        ]
        .into_iter()
        .zip(&mut ranks)
        {
            if parameter.scalar().is_some() {
                let result =
                    parameter_component_fiber_root_rank(&support, &draft.witness, axis, policy)?;
                match crate::policy::classification_after_work(result) {
                    Classification::Decided(value) => *rank = value,
                    Classification::Uncertain(reason) if reason.is_resource_failure() => {
                        return Ok(Classification::Uncertain(reason));
                    }
                    Classification::Uncertain(_) => {}
                }
            }
        }
        overlaps.push(draft.overlap.clone());
        component_overlaps.push(BezierParameterComponentOverlap2 {
            overlap: draft.overlap,
            support: support.clone(),
            fiber_root_ranks: ranks,
            witness: draft.witness,
            parameter_charts: None,
        });
    }
    Ok(crate::policy::decided_after_work(
        ParameterComponentEvidence2 {
            overlaps,
            component_overlaps,
            selected_pairs,
            excluded_pairs,
        },
    ))
}

/// Count the roots on the witness fiber and locate the lifted coordinate by
/// rank, swapping equation and witness together for a second-axis projection.
/// Empty, nonfinite or unresolved fibers cannot establish a rank.
pub(super) fn parameter_component_fiber_root_rank(
    component: &BivariatePolynomial,
    witness: &BezierParallelIntersectionParameterPair2,
    retained_parameter: CurveResultantParameter,
    policy: &CurveContext,
) -> CurveResult<Classification<usize>> {
    let swapped_component;
    let swapped_witness;
    let (component, witness) = match retained_parameter {
        CurveResultantParameter::First => (component, witness),
        CurveResultantParameter::Second => {
            swapped_component = decided!(
                coefficient_storage(bivariate_swap_parameters(component)),
                Ok
            );
            swapped_witness = BezierParallelIntersectionParameterPair2 {
                parallel_parameter: witness.other_parameter.clone(),
                other_parameter: witness.parallel_parameter.clone(),
            };
            (&swapped_component, &swapped_witness)
        }
    };
    let branch_count = match implicit_parameter_fiber_root_count(
        component,
        &witness.parallel_parameter,
        &Real::zero(),
        &Real::one(),
        policy,
    )? {
        Classification::Decided(Some(count)) if count != 0 => count,
        Classification::Decided(_) => {
            return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
        }
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    match parameter_component_point_root_rank(component, witness, branch_count, policy)? {
        Classification::Decided(Some(rank)) => Ok(Classification::Decided(rank)),
        Classification::Decided(None) => Ok(Classification::Uncertain(UncertaintyReason::Boundary)),
        Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
    }
}

/// Endpoints of a selected monotone component piece in projection order.
#[derive(Clone)]
pub(super) struct ParameterComponentDomain {
    /// First retained coordinate along the piece.
    pub(super) retained_start: BezierParameter2,
    /// Last retained coordinate along the piece.
    pub(super) retained_end: BezierParameter2,
    /// Lifted coordinate paired with the retained start.
    pub(super) lifted_start: BezierParameter2,
    /// Lifted coordinate paired with the retained end. It may decrease along the piece.
    pub(super) lifted_end: BezierParameter2,
}

/// A point on a parameter correspondence, expressed in the current projection chart.
#[derive(Clone)]
pub(super) struct ParameterComponentPoint {
    /// Coordinate on the axis chosen for projection.
    pub(super) retained_parameter: BezierParameter2,
    /// Selected root coordinate on that retained fiber.
    pub(super) lifted_parameter: BezierParameter2,
}

/// A lifted event on a retained fiber. Coincident events combine their flags.
#[derive(Clone)]
pub(super) struct ImplicitParameterComponentEvent {
    /// Selected pair in retained and lifted coordinates.
    pub(super) point: ParameterComponentPoint,
    /// The pair lies on a boundary of the unit parameter square.
    pub(super) domain_boundary: bool,
    /// Both partial derivatives vanish at a critical point.
    pub(super) singular: bool,
    /// A polynomial used by the selector vanishes at this point.
    pub(super) selection_boundary: bool,
}

/// One retained coordinate and the distinct events known on its fiber.
pub(super) struct ImplicitParameterComponentFiber {
    /// Coordinate shared by the events, also used for specialization and side-sample ordering.
    pub(super) retained_parameter: BezierParameter2,
    /// Events ordered by their lifted parameter.
    pub(super) events: Vec<ImplicitParameterComponentEvent>,
}

/// Closed bracket used to separate one lifted event from the others on its fiber.
pub(super) struct ImplicitParameterEventNeighborhood {
    /// Selected lifted coordinate, possibly refined during isolation.
    pub(super) parameter: BezierParameter2,
    /// Current lower enclosure bound.
    pub(super) lower: Real,
    /// Current upper enclosure bound.
    pub(super) upper: Real,
}

/// Root order on a neighboring sample fiber after certifying the intervening bracket boundaries.
pub(super) struct ImplicitParameterFiberSide {
    /// Interior retained coordinate strictly to one side of the event fiber.
    pub(super) sample: Real,
    /// Unit-interval roots ordered on the sample fiber.
    pub(super) roots: Vec<BezierParameter2>,
    /// For each event bracket, the indices of sample roots in its interior.
    pub(super) event_ranks: Vec<Vec<usize>>,
    /// Root indices in each gap, including the gaps below the first bracket and above the last.
    pub(super) gap_ranks: Vec<Vec<usize>>,
}

/// Outcome of placing the sample roots relative to one event fiber's brackets.
pub(super) enum ImplicitParameterFiberSideAttempt {
    /// The sample separates event and gap roots with certified bracket boundaries.
    Certified(
        /// Sample coordinate, lifted roots and their rank partition.
        ImplicitParameterFiberSide,
    ),
    /// Move the sample closer after encountering a bracket boundary crossing.
    Retry,
    /// This chart cannot certify a finite interior side partition.
    Boundary,
}

/// Certified neighboring root orders on the available sides of one event fiber.
pub(super) struct ImplicitParameterFiberIncidence {
    /// Sample on the smaller retained-coordinate side, absent at the start.
    pub(super) left: Option<ImplicitParameterFiberSide>,
    /// Sample on the larger retained-coordinate side, absent at the end.
    pub(super) right: Option<ImplicitParameterFiberSide>,
}

/// An open root branch carried across consecutive event fibers until a terminating event.
pub(super) struct ImplicitParameterTrack {
    /// Event at the beginning of the track in projection order.
    pub(super) start: ParameterComponentPoint,
    /// Interior sample pair in authored parameter order.
    pub(super) witness: BezierParallelIntersectionParameterPair2,
    /// Selector outcome on the open branch.
    pub(super) selected: bool,
    /// Selector outcome at the starting event.
    pub(super) start_included: bool,
}

/// Pieces of the graph inside the closed unit square before branch selection.
pub(super) struct RationalParameterComponentPartition {
    /// Maximal monotone runs paired with the ordering of their lifted endpoints.
    pub(super) domains: Vec<(ParameterComponentDomain, std::cmp::Ordering)>,
    /// Boundary contacts outside the closure of every retained run.
    pub(super) isolated_points: Vec<ParameterComponentPoint>,
}

/// A partition event retaining the polynomial conditions that vanish there.
#[derive(Clone)]
pub(super) struct RationalParameterComponentBoundary {
    /// Retained coordinate in the closed unit interval.
    pub(super) parameter: BezierParameter2,
    /// The original denominator vanishes here.
    pub(super) denominator_root: bool,
    /// The numerator vanishes here, including at possible common roots.
    pub(super) numerator_root: bool,
    /// The numerator minus the denominator vanishes here.
    pub(super) unit_equation_root: bool,
}

/// Clip the nonconstant graph of N/D to the closed unit square. Denominator,
/// derivative and square-edge roots bound cells on which one interior sign
/// sample decides direction and membership. Retain isolated boundary touches.
/// Decline a graph chart when the cleared support contains an entire fiber.
/// A refused boundary, run or output buffer blocks the complete partition.
/// A root shared with the denominator never supplies a square-edge image.
pub(super) fn rational_parameter_component_domains(
    map: &CurveIntersectionParameterLiftMap,
    derivative_numerator: &[Real],
    parameter_image_map: &mut RationalParameterImageMap2<'_>,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<RationalParameterComponentPartition>>> {
    let denominator_roots =
        match polynomial_unit_interval_roots(&map.denominator_coefficients, policy)? {
            Classification::Decided(Some(roots)) => roots,
            Classification::Decided(None) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
    let derivative_roots = match polynomial_unit_interval_roots(derivative_numerator, policy)? {
        Classification::Decided(Some(roots)) => roots,
        Classification::Decided(None) => return Ok(Classification::Decided(None)),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    let zero_roots = match polynomial_unit_interval_roots(&map.numerator_coefficients, policy)? {
        Classification::Decided(Some(roots)) => roots,
        Classification::Decided(None) => return Ok(Classification::Decided(None)),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    let unit_coefficients =
        polynomial_subtract(&map.numerator_coefficients, &map.denominator_coefficients);
    let unit_roots = match polynomial_unit_interval_roots(&unit_coefficients, policy)? {
        Classification::Decided(Some(roots)) => roots,
        Classification::Decided(None) => return Ok(Classification::Decided(None)),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };

    // Even when several roots coincide the two square edges need slots.
    let capacity = [
        denominator_roots.len(),
        derivative_roots.len(),
        zero_roots.len(),
        unit_roots.len(),
    ]
    .into_iter()
    .fold(2usize, usize::saturating_add);
    let mut boundaries = decided!(crate::storage::workspace(capacity), Ok);
    for boundary in [Real::zero(), Real::one()] {
        boundaries.push(RationalParameterComponentBoundary {
            parameter: BezierParameter2::Exact(boundary),
            denominator_root: false,
            numerator_root: false,
            unit_equation_root: false,
        });
    }
    for (roots, denominator_root, numerator_root, unit_equation_root) in [
        (denominator_roots, true, false, false),
        (derivative_roots, false, false, false),
        (zero_roots, false, true, false),
        (unit_roots, false, false, true),
    ] {
        for parameter in roots {
            let boundary = RationalParameterComponentBoundary {
                parameter,
                denominator_root,
                numerator_root,
                unit_equation_root,
            };
            if let Classification::Uncertain(reason) =
                insert_rational_parameter_component_boundary(&mut boundaries, boundary, policy)?
            {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }

    // At a common root the equation D(t)u - N(t) vanishes for every u.
    // The graph partition has no authority to discharge that fiber.
    if boundaries.iter().any(|boundary| {
        boundary.denominator_root && (boundary.numerator_root || boundary.unit_equation_root)
    }) {
        return Ok(Classification::Decided(None));
    }

    let zero = Real::zero();
    let one = Real::one();
    let mut runs: Vec<(usize, usize, std::cmp::Ordering)> = Vec::new();
    for index in 0..boundaries.len().saturating_sub(1) {
        let sample = decided!(
            boundaries[index]
                .parameter
                .strict_scalar_between_ordered(&boundaries[index + 1].parameter, policy)?,
            Ok
        );
        let direction = match real_sign(&Real::eval_poly(derivative_numerator, &sample), policy) {
            Some(RealSign::Positive) => std::cmp::Ordering::Less,
            Some(RealSign::Negative) => std::cmp::Ordering::Greater,
            Some(RealSign::Zero) => return Ok(Classification::Decided(None)),
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        };
        let lifted = decided!(rational_parameter_map_at(map, &sample, policy)?, Ok);
        let Some(zero_order) = compare_reals(&lifted, &zero, policy) else {
            return Ok(Classification::Uncertain(UncertaintyReason::Ordering));
        };
        let Some(unit_order) = compare_reals(&lifted, &one, policy) else {
            return Ok(Classification::Uncertain(UncertaintyReason::Ordering));
        };
        if zero_order != std::cmp::Ordering::Greater || unit_order != std::cmp::Ordering::Less {
            continue;
        }
        if let Some((_, end, previous_direction)) = runs.last_mut()
            && *end == index
            && *previous_direction == direction
            && !boundaries[index].denominator_root
        {
            *end = index + 1;
        } else {
            decided!(
                crate::storage::push(&mut runs, (index, index + 1, direction)),
                Ok
            );
        }
    }

    let mut covered_boundaries: Vec<bool> =
        decided!(crate::storage::defaults(boundaries.len()), Ok);
    for (start, end, _) in &runs {
        covered_boundaries[*start..=*end].fill(true);
    }
    let mut domains = decided!(crate::storage::workspace(runs.len()), Ok);
    for (start, end, direction) in runs {
        let lifted_start = match rational_parameter_component_boundary_image(
            &boundaries[start],
            parameter_image_map,
        )? {
            Classification::Decided(Some(parameter)) => parameter,
            Classification::Decided(None) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
        let lifted_end = match rational_parameter_component_boundary_image(
            &boundaries[end],
            parameter_image_map,
        )? {
            Classification::Decided(Some(parameter)) => parameter,
            Classification::Decided(None) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
        match lifted_start.cmp_by_refinement_with_policy(&lifted_end, policy)? {
            Classification::Decided(order) if order == direction => {}
            Classification::Decided(_) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
        domains.push((
            ParameterComponentDomain {
                retained_start: boundaries[start].parameter.clone(),
                retained_end: boundaries[end].parameter.clone(),
                lifted_start,
                lifted_end,
            },
            direction,
        ));
    }

    let mut isolated_points = Vec::new();
    let last_boundary = boundaries.len().saturating_sub(1);
    for (index, boundary) in boundaries.iter().enumerate() {
        if covered_boundaries[index]
            || (!boundary.numerator_root
                && !boundary.unit_equation_root
                && index != 0
                && index != last_boundary)
        {
            continue;
        }
        let lifted_parameter =
            match rational_parameter_component_boundary_image(boundary, parameter_image_map)? {
                Classification::Decided(Some(parameter)) => parameter,
                Classification::Decided(None) => continue,
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            };
        decided!(
            crate::storage::push(
                &mut isolated_points,
                ParameterComponentPoint {
                    retained_parameter: boundary.parameter.clone(),
                    lifted_parameter,
                }
            ),
            Ok
        );
    }
    Ok(Classification::Decided(Some(
        RationalParameterComponentPartition {
            domains,
            isolated_points,
        },
    )))
}

/// Isolate the distinct roots in the closed unit interval. The zero polynomial
/// returns no finite root list. A rootless polynomial yields an empty list.
pub(super) fn polynomial_unit_interval_roots(
    coefficients: &[Real],
    policy: &CurveContext,
) -> CurveResult<Classification<Option<Vec<BezierParameter2>>>> {
    let polynomial = match polynomial_from_coefficients(
        decided!(crate::storage::copy(coefficients), Ok),
        policy,
    )? {
        Classification::Decided(Some(polynomial)) => polynomial,
        Classification::Decided(None) => return Ok(Classification::Decided(None)),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    Ok(polynomial
        .isolate_unit_interval_roots_with_policy(policy)?
        .map(Some))
}

/// Insert a boundary by certified parameter order, combining vanishing
/// conditions at equal roots from independently isolated polynomials.
pub(super) fn insert_rational_parameter_component_boundary(
    boundaries: &mut Vec<RationalParameterComponentBoundary>,
    boundary: RationalParameterComponentBoundary,
    policy: &CurveContext,
) -> CurveResult<Classification<()>> {
    let mut index = 0;
    while index < boundaries.len() {
        match boundary
            .parameter
            .cmp_by_refinement_with_policy(&boundaries[index].parameter, policy)?
        {
            Classification::Decided(std::cmp::Ordering::Less) => break,
            Classification::Decided(std::cmp::Ordering::Equal) => {
                boundaries[index].denominator_root |= boundary.denominator_root;
                boundaries[index].numerator_root |= boundary.numerator_root;
                boundaries[index].unit_equation_root |= boundary.unit_equation_root;
                return Ok(Classification::Decided(()));
            }
            Classification::Decided(std::cmp::Ordering::Greater) => index += 1,
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
    Ok(crate::storage::insert(boundaries, index, boundary))
}

/// Enforce the original denominator guard before using an edge equation to
/// return zero or one. Other values require a bounded image in the same chart.
pub(super) fn rational_parameter_component_boundary_image(
    boundary: &RationalParameterComponentBoundary,
    parameter_image_map: &mut RationalParameterImageMap2<'_>,
) -> CurveResult<Classification<Option<BezierParameter2>>> {
    if boundary.denominator_root {
        return Ok(Classification::Decided(None));
    }
    if boundary.numerator_root {
        return Ok(Classification::Decided(Some(BezierParameter2::Exact(
            Real::zero(),
        ))));
    }
    if boundary.unit_equation_root {
        return Ok(Classification::Decided(Some(BezierParameter2::Exact(
            Real::one(),
        ))));
    }
    parameter_image_map.image(&boundary.parameter)
}

/// Convert a monotone component with both endpoints included to an overlap in
/// authored parameter order.
pub(super) fn parameter_component_overlap_from_domain(
    retained_parameter: CurveResultantParameter,
    domain: ParameterComponentDomain,
    direction: std::cmp::Ordering,
) -> RationalBezierIntersectionOverlap2 {
    parameter_component_overlap_from_domain_with_endpoint_inclusion(
        retained_parameter,
        domain,
        direction,
        [true, true],
    )
}

/// Order the overlap by increasing first operand parameter, carrying each
/// inclusion bit with its endpoint. The direction compares the two lifted
/// endpoints and must be strict.
pub(super) fn parameter_component_overlap_from_domain_with_endpoint_inclusion(
    retained_parameter: CurveResultantParameter,
    domain: ParameterComponentDomain,
    direction: std::cmp::Ordering,
    endpoint_inclusion: [bool; 2],
) -> RationalBezierIntersectionOverlap2 {
    let orientation = match direction {
        std::cmp::Ordering::Less => CurveOverlapOrientation2::Same,
        std::cmp::Ordering::Greater => CurveOverlapOrientation2::Reversed,
        std::cmp::Ordering::Equal => unreachable!("a component domain has nonzero derivative"),
    };
    match (retained_parameter, direction) {
        (CurveResultantParameter::First, _) => {
            RationalBezierIntersectionOverlap2::from_certified_parameters(
                domain.retained_start,
                domain.retained_end,
                domain.lifted_start,
                domain.lifted_end,
                orientation,
                endpoint_inclusion,
            )
        }
        (CurveResultantParameter::Second, std::cmp::Ordering::Less) => {
            RationalBezierIntersectionOverlap2::from_certified_parameters(
                domain.lifted_start,
                domain.lifted_end,
                domain.retained_start,
                domain.retained_end,
                orientation,
                endpoint_inclusion,
            )
        }
        (CurveResultantParameter::Second, std::cmp::Ordering::Greater) => {
            RationalBezierIntersectionOverlap2::from_certified_parameters(
                domain.lifted_end,
                domain.lifted_start,
                domain.retained_end,
                domain.retained_start,
                orientation,
                [endpoint_inclusion[1], endpoint_inclusion[0]],
            )
        }
        (CurveResultantParameter::Second, std::cmp::Ordering::Equal) => {
            unreachable!("a component domain has nonzero derivative")
        }
    }
}

/// Restore authored operand order for a point obtained in either projection.
pub(super) fn rational_parameter_component_pair(
    retained_parameter: CurveResultantParameter,
    point: ParameterComponentPoint,
) -> BezierParallelIntersectionParameterPair2 {
    match retained_parameter {
        CurveResultantParameter::First => BezierParallelIntersectionParameterPair2 {
            parallel_parameter: point.retained_parameter,
            other_parameter: point.lifted_parameter,
        },
        CurveResultantParameter::Second => BezierParallelIntersectionParameterPair2 {
            parallel_parameter: point.lifted_parameter,
            other_parameter: point.retained_parameter,
        },
    }
}

/// Append in authored order unless the stored representation already occurs.
/// Refused growth blocks the entire partition, including for excluded points.
pub(super) fn push_unique_parameter_component_pair(
    pairs: &mut Vec<BezierParallelIntersectionParameterPair2>,
    retained_parameter: CurveResultantParameter,
    point: ParameterComponentPoint,
) -> Classification<()> {
    let pair = rational_parameter_component_pair(retained_parameter, point);
    if pairs.contains(&pair) {
        return Classification::Decided(());
    }
    crate::storage::push(pairs, pair)
}

/// Check that a nonzero polynomial has no roots between ordered closed
/// endpoints in the unit interval. An identically zero polynomial fails.
#[cfg(test)]
pub(super) fn polynomial_is_rootless_on_parameter_range(
    coefficients: &[Real],
    start: &BezierParameter2,
    end: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<bool>> {
    let polynomial = match polynomial_from_coefficients(
        decided!(crate::storage::copy(coefficients), Ok),
        policy,
    )? {
        Classification::Decided(Some(polynomial)) => polynomial,
        Classification::Decided(None) => return Ok(Classification::Decided(false)),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    let roots = decided!(
        polynomial.isolate_unit_interval_roots_with_policy(policy)?,
        Ok
    );
    parameter_roots_are_outside_range(&roots, start, end, policy)
}

/// Compare each isolated root with both inclusive bounds under the supplied policy.
#[cfg(test)]
pub(super) fn parameter_roots_are_outside_range(
    roots: &[BezierParameter2],
    start: &BezierParameter2,
    end: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<bool>> {
    for root in roots {
        let start_order = decided!(root.cmp_by_refinement_with_policy(start, policy)?, Ok);
        let end_order = decided!(root.cmp_by_refinement_with_policy(end, policy)?, Ok);
        if matches!(
            start_order,
            std::cmp::Ordering::Equal | std::cmp::Ordering::Greater
        ) && matches!(
            end_order,
            std::cmp::Ordering::Equal | std::cmp::Ordering::Less
        ) {
            return Ok(Classification::Decided(false));
        }
    }
    Ok(Classification::Decided(true))
}

/// Evaluate the affine quotient without clipping its image. A zero original
/// denominator gives a boundary blocker and an unresolved sign propagates.
pub(super) fn rational_parameter_map_at(
    map: &CurveIntersectionParameterLiftMap,
    parameter: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<Real>> {
    let denominator = Real::eval_poly(&map.denominator_coefficients, parameter);
    match real_sign(&denominator, policy) {
        Some(RealSign::Positive | RealSign::Negative) => {}
        Some(RealSign::Zero) => return Ok(Classification::Uncertain(UncertaintyReason::Boundary)),
        None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
    }
    Ok(Classification::Decided(
        (Real::eval_poly(&map.numerator_coefficients, parameter) / denominator)?,
    ))
}

/// Candidate equations and unsquared branch data for intersections of two
/// nonzero signed parallels. In the source chart, W is the product of the two
/// rational weights and Δ = W(P₂ − P₁) is the cleared source displacement.
/// Each chart change carries
/// the equation and sign polynomials together.
#[derive(Clone)]
pub(super) struct BezierParallelPairEquationSystem2 {
    /// First squared projection equation, using first tangent speed and first offset magnitude.
    pub(super) first_equation: BivariatePolynomial,
    /// Second squared projection equation, using second tangent speed and second offset magnitude.
    pub(super) second_equation: BivariatePolynomial,
    /// Squared separation equation involving both speeds and the tangent dot product.
    pub(super) norm_equation: BivariatePolynomial,
    /// Dot product of Δ with the second tangent field, used to recover the first offset sign.
    pub(super) first_projection: BivariatePolynomial,
    /// Dot product of Δ with the first tangent field, used to recover the second offset sign.
    pub(super) second_projection: BivariatePolynomial,
    /// Ordered determinant of the two tangent fields. Zero triggers parallel-tangent replay.
    pub(super) tangent_cross: BivariatePolynomial,
    /// Dot product of the tangent fields, including the relative direction when they are parallel.
    pub(super) tangent_dot: BivariatePolynomial,
    /// Squared length of Δ minus W squared times the sum of squared offset distances.
    pub(super) norm_residual: BivariatePolynomial,
    /// Determinant of the first tangent field and Δ for replaying signed normal separation.
    pub(super) first_normal_projection: BivariatePolynomial,
    /// Signed first offset used to resolve collinear normal displacements.
    pub(super) first_distance: Real,
    /// Signed second offset combined with the first according to tangent orientation.
    pub(super) second_distance: Real,
    /// Nonzero sign of the first offset established when the system was built.
    pub(super) first_distance_sign: RealSign,
    /// Nonzero sign of the second offset established when the system was built.
    pub(super) second_distance_sign: RealSign,
    /// W, used to recover the sign of a displacement after clearing rational weights.
    pub(super) weight_product: BivariatePolynomial,
}

/// Polynomial candidates and radical branch checks for two parallel points
/// at a prescribed squared distance. The center uses the first parameter.
/// A zero offset can remove its speed radical from the incidence equation.
pub(super) struct BezierParallelFixedDistanceSystem2 {
    /// Eliminated polynomial whose zeros need replay against the selected speed radicals.
    pub(super) incidence: BivariatePolynomial,
    /// Squared tangent numerator length on the center source, lifted onto the first axis.
    pub(super) center_speed_squared: BivariatePolynomial,
    /// Squared tangent numerator length on the candidate source, lifted onto the second axis.
    pub(super) candidate_speed_squared: BivariatePolynomial,
    /// Intermediate equation after eliminating the candidate speed radical. Its remaining radical is the center speed.
    pub(super) squared_branch: BezierAlgebraicCuspTwoTermExpression2,
    /// Original distance equation with both positive speed roots retained for branch replay.
    pub(super) circle: BezierParallelTwoNormalExpression2,
}

/// One regular affine endpoint-extension domain for an analytic parallel.
///
/// `endpoint` remains the authored exact or algebraic boundary. `anchor` is a
/// represented scalar in the same regular cell and starts the compact open-ray
/// chart; for an algebraic endpoint the certified rootless interval between
/// the two is covered by the caller's expanded finite projection. `barrier`
/// is the first source pole or tangent-speed zero along the ray. A stationary
/// represented anchor can itself be the barrier, making the extension empty.
#[derive(Clone, Debug)]
pub(crate) struct BezierParallelIncidentDomain2 {
    /// Original finite scalar parameter in its native representation. Extension membership excludes it.
    pub(in crate::bezier_offset) endpoint: CurveParameter2,
    /// Rootless enclosure containing the selected endpoint and the represented ray anchor, when needed.
    pub(in crate::bezier_offset) bridge: Option<BezierParameterInterval>,
    /// Represented parameter at which the open-ray chart begins.
    pub(in crate::bezier_offset) anchor: Real,
    /// Direction of increasing or decreasing source parameter away from the endpoint.
    pub(in crate::bezier_offset) direction: BezierParameterRayDirection2,
    /// Excluded first singular parameter in the chosen direction, if present.
    pub(in crate::bezier_offset) barrier: Option<BezierParameter2>,
}

impl BezierParallelIncidentDomain2 {
    /// Borrow the open ray starting at the represented anchor. The finite projection covers the bridge.
    pub(crate) fn parameter_ray(&self) -> BezierParameterRay2<'_> {
        BezierParameterRay2 {
            anchor: &self.anchor,
            direction: self.direction,
            barrier: self.barrier.as_ref(),
        }
    }

    /// Borrow the exact boundary used to filter candidates from the bridge and ray.
    pub(crate) const fn endpoint(&self) -> &CurveParameter2 {
        &self.endpoint
    }

    /// Borrow the represented parameter used to attach the ray to the finite search.
    pub(crate) const fn anchor(&self) -> &Real {
        &self.anchor
    }

    /// Return the extension direction in the current source chart.
    pub(crate) const fn direction(&self) -> BezierParameterRayDirection2 {
        self.direction
    }

    /// Borrow the first excluded pole or stationary parameter, if found.
    pub(crate) const fn barrier(&self) -> Option<&BezierParameter2> {
        self.barrier.as_ref()
    }

    /// Borrow the regular enclosure used to search from an isolated endpoint to the ray anchor.
    pub(super) const fn bridge(&self) -> Option<&BezierParameterInterval> {
        self.bridge.as_ref()
    }

    /// Transport the entire domain through t ↦ 1 − t, reversing the ray and
    /// complementing the isolator, anchor and barrier. Construction admits only scalar endpoints.
    /// A failed endpoint pullback withholds the entire reversed domain.
    pub(super) fn reversed(&self) -> CurveResult<Self> {
        Ok(Self {
            endpoint: self
                .endpoint
                .unit_complement()?
                .ok_or(CurveError::InvalidCurveParameter)?,
            bridge: self
                .bridge
                .as_ref()
                .map(BezierParameterInterval::unit_complement),
            anchor: Real::one() - &self.anchor,
            direction: match self.direction {
                BezierParameterRayDirection2::Decreasing => {
                    BezierParameterRayDirection2::Increasing
                }
                BezierParameterRayDirection2::Increasing => {
                    BezierParameterRayDirection2::Decreasing
                }
            },
            barrier: self
                .barrier
                .as_ref()
                .map(BezierParameter2::unit_complement)
                .transpose()?,
        })
    }

    /// Enlarges an authored retained range only through the certified
    /// rootless bridge between an algebraic endpoint and the ray chart. Returns
    /// the ordered hull of the supplied range and anchor. A range missing the
    /// authored endpoint is a topology error.
    pub(crate) fn expanded_range(
        &self,
        range: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<CurveParameterRange2>> {
        match CurveParameterDomain2::new(range, None)
            .contains_finite_parameter(&self.endpoint, policy)?
        {
            Classification::Decided(true) => {}
            Classification::Decided(false) => {
                return Err(CurveError::Topology(
                    "an incident bridge must meet the finite parameter domain".into(),
                ));
            }
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
        let [lower, upper] = decided!(range.ordered_endpoints(policy)?, Ok);
        let anchor = CurveParameter2::from(self.anchor.clone());
        let lower = match anchor.cmp_by_refinement(lower, policy)? {
            Classification::Decided(std::cmp::Ordering::Less) => anchor.clone(),
            Classification::Decided(_) => lower.clone(),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
        let upper = match anchor.cmp_by_refinement(upper, policy)? {
            Classification::Decided(std::cmp::Ordering::Greater) => anchor,
            Classification::Decided(_) => upper.clone(),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
        Ok(Classification::Decided(
            CurveParameterRange2::new_validated(lower, upper),
        ))
    }

    /// Compare strictly against the authored endpoint and optional barrier.
    /// This includes the admissible part of the bridge. An undecided comparison propagates.
    pub(crate) fn contains_extension_parameter(
        &self,
        parameter: &CurveParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        let endpoint_order = decided!(parameter.cmp_by_refinement(&self.endpoint, policy)?, Ok);
        let beyond_endpoint = match self.direction {
            BezierParameterRayDirection2::Decreasing => endpoint_order == std::cmp::Ordering::Less,
            BezierParameterRayDirection2::Increasing => {
                endpoint_order == std::cmp::Ordering::Greater
            }
        };
        if !beyond_endpoint {
            return Ok(Classification::Decided(false));
        }
        let Some(barrier) = self.barrier.as_ref() else {
            return Ok(Classification::Decided(true));
        };
        Ok(parameter
            .cmp_by_refinement(&CurveParameter2::from(barrier.clone()), policy)?
            .map(|ordering| match self.direction {
                BezierParameterRayDirection2::Decreasing => ordering == std::cmp::Ordering::Greater,
                BezierParameterRayDirection2::Increasing => ordering == std::cmp::Ordering::Less,
            }))
    }
}

/// Exact expression in the two positive source speeds selected by a pair of
/// analytic parallels.
///
/// With `x=sqrt(center_speed_squared)` and
/// `y=sqrt(candidate_speed_squared)`, the represented value is
/// `product*x*y + center*x + candidate*y + rational`.
#[derive(Clone, Debug)]
pub(super) struct BezierParallelTwoNormalExpression2 {
    /// Coefficient of the product of the two positive source speeds.
    pub(super) product: BivariatePolynomial,
    /// Coefficient of the center speed alone.
    pub(super) center: BivariatePolynomial,
    /// Coefficient of the candidate speed alone.
    pub(super) candidate: BivariatePolynomial,
    /// Term independent of both speed radicals.
    pub(super) rational: BivariatePolynomial,
}

/// Polynomial candidates and unsquared predicates for a selected normal semicircle
/// and a second analytic parallel. The first axis carries the center parameter.
pub(super) struct BezierSelectedParallelNormalCircleParallelSystem2 {
    /// Fixed-distance elimination polynomial for finding candidate pairs.
    pub(super) incidence: BivariatePolynomial,
    /// Once-squared circle condition retaining the center speed radical.
    pub(super) squared_branch: BezierAlgebraicCuspTwoTermExpression2,
    /// Unsquared circle condition for selecting the positive speed sheets.
    pub(super) circle: BezierParallelTwoNormalExpression2,
    /// Signed half-plane test selecting the intended semicircle on the supporting circle.
    pub(super) selected_half_plane: BezierAlgebraicCuspTwoTermExpression2,
    /// Signed radial projection onto the diameter used to recover a circle parameter.
    pub(super) diameter: BezierParallelTwoNormalExpression2,
    /// Radius squared times the square of the common source weight, used in diameter normalization.
    pub(super) radius_squared_denominator: BivariatePolynomial,
    /// Scaled determinant of the oriented circle tangent and candidate source tangent.
    pub(super) tangent_cross_source: BezierAlgebraicCuspTwoTermExpression2,
    /// Scaled dot product of the oriented circle tangent and candidate source tangent.
    pub(super) tangent_dot_source: BezierParallelTwoNormalExpression2,
    /// Squared length of the center tangent numerator in the first parameter.
    pub(super) center_speed_squared: BivariatePolynomial,
    /// Squared length of the candidate tangent numerator in the second parameter.
    pub(super) candidate_speed_squared: BivariatePolynomial,
}

/// Result of projecting a candidate equation on the selected center fiber, before contact replay.
pub(super) enum BezierSelectedParallelNormalPositiveProjection2 {
    /// Finite candidate parameters on the selected fiber. Each still needs branch replay.
    Candidates(
        /// Isolated candidate roots in the retained parameter domain.
        Vec<BezierAlgebraicSelectedFiberParameter2>,
    ),
    /// Candidates projected directly from the authored equation after both
    /// positive speed radicals collapsed polynomially. Pair replay of this
    /// incidence certifies the unsquared sheet without reconstructing either
    /// speed root globally.
    AuthoredPolynomialCandidates {
        /// Candidate roots of the collapsed, unsquared equation.
        parameters: Vec<BezierAlgebraicSelectedFiberParameter2>,
        /// Original polynomial after replacing the positive speed radicals on the active cell.
        incidence: BivariatePolynomial,
    },
    /// The selected circle equation vanishes on a component. Half-plane and domain tests still apply.
    CoincidentCircleComponent,
    /// Projection has no separating polynomial for this branch.
    Degenerate,
}

/// The parameter relation requested by a parallel-pair query. Finite self
/// queries retain both operand orders; unit self queries publish one order.
#[derive(Clone, Copy)]
pub(super) enum BezierParallelPairParameterSelection2 {
    /// Pass every candidate pair through to equation replay.
    All,
    /// Skip certified equal self-parameters. Defer geometric uncertainty to the final self-contact filter.
    OffDiagonal,
    /// Require the first parameter to be strictly smaller, selecting one order of a self-contact.
    Increasing,
}

impl BezierParallelPairParameterSelection2 {
    /// Decide whether to replay this pair. Only the off-diagonal prefilter may
    /// pass an unresolved geometric comparison to the final contact filter.
    pub(super) fn admits(
        self,
        first: &BezierParameter2,
        second: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        match self {
            Self::All => Ok(Classification::Decided(true)),
            Self::Increasing => Ok(first
                .cmp_by_refinement_with_policy(second, policy)?
                .map(|order| order.is_lt())),
            Self::OffDiagonal => {
                // Saturated residuals can still meet the removed diagonal.
                // Exclude certified equal parameters before replaying their
                // equations and tangent data. An inconclusive optional proof
                // preserves general replay and its final contact filter.
                let order = policy.bounded_exact_predicate_pass(|| {
                    first.cmp_by_refinement_with_policy(second, policy)
                })?;
                Ok(match crate::policy::classification_after_work(order) {
                    Classification::Decided(order) => Classification::Decided(!order.is_eq()),
                    Classification::Uncertain(reason) if reason.is_resource_failure() => {
                        Classification::Uncertain(reason)
                    }
                    Classification::Uncertain(_) => Classification::Decided(true),
                })
            }
        }
    }
}

/// Identifies which two equations produced the candidate projection for later replay.
#[derive(Clone, Copy)]
pub(super) enum BezierParallelPairProjectionBasis2 {
    /// The two squared tangent-projection equations.
    ProjectionEquations,
    /// The first squared tangent projection and the squared separation equation.
    FirstAndNorm,
}

/// Projected candidates and component evidence used to replay intersections of two analytic parallels.
pub(super) struct BezierParallelPairProjection2 {
    /// Candidate parameters and lift data from projecting the selected equation pair.
    pub(super) candidates: CurveIntersectionCandidates2,
    /// Identifies the equation pair used for projection and the remaining replay checks.
    pub(super) basis: BezierParallelPairProjectionBasis2,
    /// A certified overlap retained alongside isolated candidates, when available.
    pub(super) overlap: Option<RationalBezierIntersectionOverlap2>,
    /// Selected overlaps with their common supports and branch witnesses.
    pub(super) component_overlap_evidence: Vec<BezierParameterComponentOverlap2>,
    /// Source and component pairs to replay on both signed parallels.
    /// Source coincidence alone does not establish offset incidence.
    pub(super) selected_pairs: Vec<BezierParallelIntersectionParameterPair2>,
    /// Equation pair after component removal, when replay uses the reduced system.
    pub(super) residual_equations: Option<Box<[BivariatePolynomial; 2]>>,
    /// Additional projection to replay along with this one, including isolated residual intersections.
    pub(super) radical_component_projection: Option<Box<BezierParallelPairProjection2>>,
}

/// Form the two source-coordinate differences with the weights cleared. For each
/// coordinate the equation is W₁(s)N₂(t) − N₁(s)W₂(t). Its zeros are candidates
/// until source denominators and selected offset branches have been checked.
pub(super) fn parallel_source_equality_equations(
    first: &BezierParallel2,
    second: &BezierParallel2,
) -> CurveResult<[BivariatePolynomial; 2]> {
    let first_source = first.source_power_basis()?;
    let second_source = second.source_power_basis()?;
    let unit_weight = [Real::one()];
    let first_weight = first_source.weight.unwrap_or(&unit_weight);
    let second_weight = second_source.weight.unwrap_or(&unit_weight);
    Ok([
        bivariate_parameter_difference(
            first_weight,
            second_source.x_numerator,
            first_source.x_numerator,
            second_weight,
        )?,
        bivariate_parameter_difference(
            first_weight,
            second_source.y_numerator,
            first_source.y_numerator,
            second_weight,
        )?,
    ])
}

/// Extract common supports from the denominator-cleared source coordinates.
/// Strip axis factors first, then try both retained parameters. Each accepted
/// non-axis factor must reduce the residual storage bidegree. An unsupported
/// lifted degree supplies no factor in that direction. A resource refusal ends
/// the search even if earlier factors were found.
///
/// These equations omit offset distance and normal side. A common factor can
/// be used for exact division, but selected overlap and residual contacts
/// still require geometric replay on the original domains.
pub(super) fn parallel_source_parameter_components_from_equations(
    mut residual: [BivariatePolynomial; 2],
    config: CurveIntersectionResultantConfig,
) -> Classification<Vec<BivariatePolynomial>> {
    let mut components = Vec::new();
    loop {
        match extract_bivariate_axis_components(&residual) {
            Classification::Decided(Some(axis)) => {
                decided!(crate::storage::reserve_for_append(
                    &mut components,
                    axis.supports.len()
                ));
                components.extend(axis.supports);
                residual = axis.residual_equations;
                continue;
            }
            Classification::Decided(None) => {}
            Classification::Uncertain(reason) => {
                return Classification::Uncertain(reason);
            }
        }
        let previous_degree = residual
            .iter()
            .map(bivariate_storage_bidegree_sum)
            .sum::<usize>();
        let mut next = None;
        let mut blocker = None;
        for retained_parameter in [
            CurveResultantParameter::First,
            CurveResultantParameter::Second,
        ] {
            let report = parameter_component_bivariate_polynomial_system_complete(
                &residual[0],
                &residual[1],
                retained_parameter,
                config,
            );
            match report.status {
                BivariatePolynomialComponentStatus::StorageUnavailable => {
                    return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
                }
                BivariatePolynomialComponentStatus::BudgetExhausted => {
                    return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
                }
                BivariatePolynomialComponentStatus::Rational => {
                    let (Some(component), Some(reduced)) = (
                        decided!(coefficient_storage(rational_parameter_component_support(
                            retained_parameter,
                            &report.numerator_coefficients,
                            &report.denominator_coefficients,
                        ))),
                        report.reduced_equations,
                    ) else {
                        blocker = Some(UncertaintyReason::Boundary);
                        continue;
                    };
                    if decided!(optional_predicate(residual[0].exact_quotient(&component)))
                        .is_some()
                        && decided!(optional_predicate(residual[1].exact_quotient(&component)))
                            .is_some()
                    {
                        next = Some((component, reduced));
                        break;
                    }
                    blocker = Some(UncertaintyReason::Boundary);
                }
                BivariatePolynomialComponentStatus::Implicit => {
                    let (Some(component), Some(reduced)) =
                        (report.implicit_component, report.reduced_equations)
                    else {
                        blocker = Some(UncertaintyReason::Boundary);
                        continue;
                    };
                    next = Some((component, reduced));
                    break;
                }
                BivariatePolynomialComponentStatus::UndecidedCoefficient => {
                    blocker = Some(UncertaintyReason::RealSign)
                }
                BivariatePolynomialComponentStatus::EmptyEquation
                | BivariatePolynomialComponentStatus::DegreeBoundExceeded
                | BivariatePolynomialComponentStatus::DeterminantError
                | BivariatePolynomialComponentStatus::InterpolationFailed => {
                    blocker = Some(UncertaintyReason::Boundary)
                }
                BivariatePolynomialComponentStatus::UnsupportedLiftedDegree
                | BivariatePolynomialComponentStatus::NoSupportedComponent => {}
                // Hypersolve reaches `DivisionFailed` when the exact first
                // nonzero subresultant is not a common divisor. That is the
                // coprime residual case, not an uncertain coefficient: a
                // genuine generic source component would divide both source
                // coordinate equations exactly.
                BivariatePolynomialComponentStatus::DivisionFailed => {}
            }
        }
        let Some((component, next_residual)) = next else {
            return blocker.map_or_else(
                || Classification::Decided(components),
                Classification::Uncertain,
            );
        };
        let next_degree = next_residual
            .iter()
            .map(bivariate_storage_bidegree_sum)
            .sum::<usize>();
        if next_degree >= previous_degree {
            return Classification::Uncertain(UncertaintyReason::Boundary);
        }
        decided!(crate::storage::push(&mut components, component));
        residual = next_residual;
    }
}

/// Recover common parameter supports from the two source-coordinate equations.
/// Power-basis conversion errors and inconclusive factorization propagate to the caller.
pub(super) fn parallel_source_parameter_components(
    first: &BezierParallel2,
    second: &BezierParallel2,
    config: CurveIntersectionResultantConfig,
) -> CurveResult<Classification<Vec<BivariatePolynomial>>> {
    Ok(parallel_source_parameter_components_from_equations(
        parallel_source_equality_equations(first, second)?,
        config,
    ))
}

/// Return the t − s diagonal for identical sources or the s + t − 1
/// correspondence for reversed sources. Other sources give no structural
/// factor. A refused grid stops the search. Distances and normal side
/// are checked elsewhere.
pub(super) fn structural_parallel_source_parameter_component(
    first: &BezierParallel2,
    second: &BezierParallel2,
) -> Classification<Option<BivariatePolynomial>> {
    use crate::storage::bivariate_rows;
    if first.source() == second.source() {
        return bivariate_rows(
            [&[Real::zero(), Real::one()][..], &[Real::from(-1_i8)]].into_iter(),
        )
        .map(Some);
    }
    if first.source().is_reversal_of(second.source()) {
        return bivariate_rows([&[Real::from(-1_i8), Real::one()][..], &[Real::one()]].into_iter())
            .map(Some);
    }
    Classification::Decided(None)
}

/// Common parameter components and separately projected residual candidates for a support
/// intersected with one additional polynomial constraint.
pub(super) struct ParameterDomainConstraint2 {
    /// Product describing the union of the extracted supports, when any were found.
    pub(super) component_support: Option<BivariatePolynomial>,
    /// Finite candidate projection and its residual equations, when intersection remains possible.
    pub(super) isolated_projection: Option<BezierParallelPairProjection2>,
}

/// Remove shared axis factors and project the residual on both operand domains.
/// A degenerate projection triggers general component extraction and another projection.
/// A second degeneracy leaves the boundary undecided. Isolated candidates retain the equations for replay.
/// A refused constraint copy or support product blocks projection.
pub(super) fn parameter_domain_constraint(
    support: BivariatePolynomial,
    constraint: &BivariatePolynomial,
    domains: [CurveParameterDomain2<'_>; 2],
    policy: &CurveContext,
    config: CurveIntersectionResultantConfig,
) -> CurveResult<Classification<ParameterDomainConstraint2>> {
    let mut residual_equations = [
        support,
        decided!(crate::storage::copy_bivariate(constraint), Ok),
    ];
    let mut component_support = None;
    let project = |equations: &[BivariatePolynomial; 2]| {
        project_parallel_intersection_system(&equations[0], &equations[1], domains, policy)
    };
    match extract_bivariate_axis_components(&residual_equations) {
        Classification::Decided(Some(axis)) => {
            component_support = decided!(
                coefficient_storage(parameter_component_union_support(&axis.supports)),
                Ok
            );
            residual_equations = axis.residual_equations;
        }
        Classification::Decided(None) => {}
        Classification::Uncertain(reason) => {
            return Ok(Classification::Uncertain(reason));
        }
    }
    let initial_candidates = decided!(project(&residual_equations)?, Ok);
    let candidates = if matches!(
        initial_candidates,
        CurveIntersectionCandidates2::DegenerateResultant
    ) {
        let extracted = decided!(
            extract_bivariate_system_components(residual_equations, config),
            Ok
        );
        component_support = decided!(
            coefficient_storage(merge_parameter_component_support(
                component_support,
                extracted.support
            )),
            Ok
        );
        residual_equations = extracted.residual_equations;
        decided!(project(&residual_equations)?, Ok)
    } else {
        initial_candidates
    };
    let isolated_projection = match candidates {
        CurveIntersectionCandidates2::NoIntersection => None,
        CurveIntersectionCandidates2::DegenerateResultant => {
            return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
        }
        candidates @ CurveIntersectionCandidates2::Candidates { .. } => {
            Some(BezierParallelPairProjection2 {
                candidates,
                basis: BezierParallelPairProjectionBasis2::ProjectionEquations,
                overlap: None,
                component_overlap_evidence: Vec::new(),
                selected_pairs: Vec::new(),
                residual_equations: Some(decided!(crate::storage::boxed(residual_equations), Ok)),
                radical_component_projection: None,
            })
        }
    };
    Ok(Classification::Decided(ParameterDomainConstraint2 {
        component_support,
        isolated_projection,
    }))
}

/// Insert the isolated source projection after the main projection and
/// before its other residuals. Reserve the node before touching the
/// existing chain so an allocation failure leaves it unchanged.
pub(super) fn prepend_parallel_pair_projection(
    projection: &mut BezierParallelPairProjection2,
    preceding: BezierParallelPairProjection2,
) -> Classification<()> {
    let mut node = decided!(crate::storage::boxed(preceding));
    let mut tail = &mut node.radical_component_projection;
    while let Some(next) = tail {
        tail = &mut next.radical_component_projection;
    }
    *tail = projection.radical_component_projection.take();
    projection.radical_component_projection = Some(node);
    Classification::Decided(())
}

/// Append every branch map and retain each structurally distinct
/// selected pair once. A refused reservation invalidates the combined
/// projection. No new evidence leaves the original projection intact.
pub(super) fn retain_parameter_component_pairs(
    projection: Option<BezierParallelPairProjection2>,
    pairs: Vec<BezierParallelIntersectionParameterPair2>,
    overlaps: Vec<BezierParameterComponentOverlap2>,
) -> Classification<Option<BezierParallelPairProjection2>> {
    if pairs.is_empty() && overlaps.is_empty() {
        return crate::policy::decided_after_work(projection);
    }
    let mut projection = projection.unwrap_or(BezierParallelPairProjection2 {
        candidates: CurveIntersectionCandidates2::NoIntersection,
        basis: BezierParallelPairProjectionBasis2::ProjectionEquations,
        overlap: None,
        component_overlap_evidence: Vec::new(),
        selected_pairs: Vec::new(),
        residual_equations: None,
        radical_component_projection: None,
    });
    decided!(crate::storage::append(
        &mut projection.component_overlap_evidence,
        overlaps
    ));
    decided!(append_evidence(&mut projection.selected_pairs, pairs));
    crate::policy::decided_after_work(Some(projection))
}

/// Remove the structural identity or reversal correspondence when present, then extract
/// other common source supports. Failure to prove the correspondence divides
/// leaves the boundary undecided. Resource failures retain their own reason.
pub(super) fn parallel_nonstructural_source_parameter_components(
    first: &BezierParallel2,
    second: &BezierParallel2,
    config: CurveIntersectionResultantConfig,
) -> CurveResult<Classification<Vec<BivariatePolynomial>>> {
    let equations = parallel_source_equality_equations(first, second)?;
    let residual = if let Some(structural) = decided!(
        structural_parallel_source_parameter_component(first, second),
        Ok
    ) {
        let Some(residual) = decided!(
            divide_bivariate_system_component(&equations, &structural),
            Ok
        ) else {
            return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
        };
        residual
    } else {
        equations
    };
    Ok(parallel_source_parameter_components_from_equations(
        residual, config,
    ))
}

/// Remove source correspondences only by exact division of both offset equations.
/// An inconclusive source factorization leaves the original pair available for projection.
/// A resource failure on either pair or on a later factor forbids that fallback.
fn parallel_pair_equations_without_source_components(
    equations: &[BivariatePolynomial; 2],
    first: &BezierParallel2,
    second: &BezierParallel2,
) -> CurveResult<Classification<Option<[BivariatePolynomial; 2]>>> {
    let config = CurveIntersectionResultantConfig {
        min_precision: PARALLEL_INTERSECTION_RESULTANT_PRECISION,
        max_resultant_degree: MAX_PARALLEL_INTERSECTION_RESULTANT_DEGREE,
    };
    let source_equations = parallel_source_equality_equations(first, second)?;
    let (mut residual_equations, source_residual_equations) = if let Some(component) = decided!(
        structural_parallel_source_parameter_component(first, second),
        Ok
    ) {
        let (Some(pair_residual), Some(source_residual)) = (
            decided!(divide_bivariate_system_component(equations, &component), Ok),
            decided!(
                divide_bivariate_system_component(&source_equations, &component),
                Ok
            ),
        ) else {
            return Ok(Classification::Decided(None));
        };
        (Some(pair_residual), source_residual)
    } else {
        (None, source_equations)
    };
    let source_components = match parallel_source_parameter_components_from_equations(
        source_residual_equations,
        config,
    ) {
        Classification::Decided(components) => components,
        Classification::Uncertain(reason) => return Ok(optional_projection_blocker(reason)),
    };
    for component in source_components {
        let remaining = residual_equations.as_ref().unwrap_or(equations);
        if let Some(reduced) =
            decided!(divide_bivariate_system_component(remaining, &component), Ok)
        {
            residual_equations = Some(reduced);
        }
    }
    Ok(Classification::Decided(residual_equations))
}

/// Domain query result consumed by contact replay or a first-component search.
pub(super) enum BezierParallelPairDomainProjection2 {
    /// Combine the residual candidates with contacts and components already proved on the domain.
    Enumerated {
        /// Parameter pairs still requiring replay on the original normal branches.
        projection: BezierParallelPairProjection2,
        /// Finite contacts certified during component selection.
        retained_contacts: Vec<BezierParallelPairIntersectionContact2>,
        /// Correspondences owned by the operand domains.
        components: Vec<CurveParameterComponent2>,
    },
    /// Early result when a component witness suffices for the caller's query.
    Components(
        /// Selected correspondences found before isolated contacts were enumerated.
        Vec<CurveParameterComponent2>,
    ),
}

/// Maps a compact parameter `x` to the source parameter `offset + scale * x`.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct ParameterComponentAffineMap2 {
    /// Signed change in source parameter per unit chart step. Inverse transport requires a nonzero scale.
    pub(super) scale: Real,
    /// Source parameter represented by compact zero.
    pub(super) offset: Real,
}

/// Substitution for one parameter axis of a component equation and its selectors.
#[derive(Clone, Copy)]
pub(super) enum ParameterComponentMap2<'a> {
    /// The source and compact coordinates agree on the selected finite interval.
    Identity,
    /// The finite source envelope supplies a linear change of parameter.
    Affine(
        /// Compact-to-source map also used to transport exact events.
        &'a ParameterComponentAffineMap2,
    ),
    /// An open ray leaves its anchor in the specified direction up to its first barrier.
    Incident(
        /// Ray represented by `anchor ± x/(1-x)` in compact coordinates.
        BezierParameterRay2<'a>,
    ),
}

/// Borrowed selection chart for a single axis during one component query.
#[derive(Clone, Copy)]
pub(super) struct ParameterComponentChart2<'a> {
    /// Source boundaries, finite endpoint ownership and optional incident extension.
    pub(super) domain: CurveParameterDomain2<'a>,
    /// Substitution taking events back to the source axis.
    pub(super) mapping: ParameterComponentMap2<'a>,
    /// Query-local storage for the compact bounds of this axis and chart.
    pub(super) range: &'a std::cell::OnceCell<CurveParameterRange2>,
}

impl<'a> ParameterComponentChart2<'a> {
    /// Use the identity when the scalar envelope is proved inside the unit interval. Otherwise
    /// map the outward envelope onto the unit interval and retain the exact endpoints for clipping.
    pub(super) fn authored(
        domain: CurveParameterDomain2<'a>,
        map: &'a std::cell::OnceCell<Option<ParameterComponentAffineMap2>>,
        range: &'a std::cell::OnceCell<CurveParameterRange2>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        if map.get().is_none() {
            let (_, [lower, upper]) = decided!(domain.finite_envelope(policy)?, Ok);
            // The unit topology is authoritative only for a contained domain.
            // Exterior finite intervals use an invertible affine chart, while
            // the original selected boundaries remain the clipping authority.
            let contained = matches!(
                compare_reals(lower, &Real::zero(), &CurveContext::STRICT),
                Some(std::cmp::Ordering::Equal | std::cmp::Ordering::Greater)
            ) && matches!(
                compare_reals(upper, &Real::one(), &CurveContext::STRICT),
                Some(std::cmp::Ordering::Equal | std::cmp::Ordering::Less)
            );
            let mapping = (!contained).then(|| ParameterComponentAffineMap2 {
                scale: upper - lower,
                offset: lower.clone(),
            });
            let _ = map.set(mapping);
        }
        Ok(Classification::Decided(Self {
            domain,
            mapping: match map.get().expect("the finite chart map was prepared") {
                Some(mapping) => ParameterComponentMap2::Affine(mapping),
                None => ParameterComponentMap2::Identity,
            },
            range,
        }))
    }

    /// Order the exact finite endpoints and invert the finite map, or compactify the barrier
    /// of an incident ray. Without a barrier the upper bound is one, representing infinity.
    pub(super) fn compact_range(
        self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<&'a CurveParameterRange2>> {
        if let Some(range) = self.range.get() {
            return Ok(Classification::Decided(range));
        }
        let range = match self.mapping {
            ParameterComponentMap2::Identity | ParameterComponentMap2::Affine(_) => {
                let [lower, upper] = decided!(self.domain.finite.ordered_endpoints(policy)?, Ok);
                match self.mapping {
                    ParameterComponentMap2::Identity => {
                        CurveParameterRange2::new_validated(lower.clone(), upper.clone())
                    }
                    ParameterComponentMap2::Affine(mapping) => {
                        let scale = (Real::one() / &mapping.scale)?;
                        let offset = -(&mapping.offset * &scale);
                        let lower =
                            decided!(lower.affine_image_unbounded(&scale, &offset, policy)?, Ok);
                        let upper =
                            decided!(upper.affine_image_unbounded(&scale, &offset, policy)?, Ok);
                        CurveParameterRange2::new_validated(lower, upper)
                    }
                    ParameterComponentMap2::Incident(_) => unreachable!(),
                }
            }
            ParameterComponentMap2::Incident(extension) => {
                let end = match extension.barrier {
                    None => BezierParameter2::Exact(Real::one()),
                    Some(barrier) => decided!(
                        barrier.incident_ray_compact_parameter(
                            extension.anchor,
                            extension.direction,
                            policy,
                        )?,
                        Ok
                    ),
                };
                let range = decided!(
                    BezierParameterRange2::try_new_with_policy(
                        BezierParameter2::Exact(Real::zero()),
                        end,
                        policy,
                    )?,
                    Ok
                );
                CurveParameterRange2::from_bezier_range(range)
            }
        };
        Ok(Classification::Decided(self.range.get_or_init(|| range)))
    }

    /// Compare an event in chart coordinates with the compact bounds. Finite inclusion flags
    /// refer to increasing parameter order. Both ends of an incident chart are open.
    pub(super) fn contains_component_event(
        self,
        parameter: &CurveParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        let range = decided!(self.compact_range(policy)?, Ok);
        let inclusion = if matches!(self.mapping, ParameterComponentMap2::Incident(_)) {
            [false; 2]
        } else {
            self.domain.inclusion
        };
        let after_start = match parameter.cmp_by_refinement(range.start(), policy)? {
            Classification::Decided(ordering) => {
                ordering.is_gt() || (inclusion[0] && ordering.is_eq())
            }
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
        if !after_start {
            return Ok(Classification::Decided(false));
        }
        Ok(parameter
            .cmp_by_refinement(range.end(), policy)?
            .map(|ordering| ordering.is_lt() || (inclusion[1] && ordering.is_eq())))
    }

    /// Finite roots keep their original ownership. Overlapping ray events
    /// still partition selector signs, but only the finite chart publishes
    /// those contacts. This rule follows the actual domain, not the unit span.
    pub(super) fn owned_original_parameter(
        self,
        parameter: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<BezierParameter2>>> {
        match self.contains_component_event(&parameter.clone().into(), policy)? {
            Classification::Decided(true) => {}
            Classification::Decided(false) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
        let mapped = match self.mapping {
            ParameterComponentMap2::Identity => {
                return Ok(Classification::Decided(Some(parameter.clone())));
            }
            ParameterComponentMap2::Affine(mapping) => {
                return Ok(parameter
                    .affine_image_unbounded(&mapping.scale, &mapping.offset, policy)?
                    .map(Some));
            }
            ParameterComponentMap2::Incident(extension) => {
                decided!(
                    parameter.incident_ray_parameter(
                        extension.anchor,
                        extension.direction,
                        policy,
                    )?,
                    Ok
                )
            }
        };
        Ok(self
            .domain
            .contains_finite_parameter(&mapped.clone().into(), policy)?
            .map(|inside| (!inside).then_some(mapped)))
    }

    /// Transport an owned event while retaining its exact parameter representation. A ray
    /// maps a selected root projectively and yields the event only outside the finite owner.
    pub(super) fn owned_retained_parameter(
        self,
        parameter: &CurveParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<CurveParameter2>>> {
        if let Some(parameter) = parameter.as_bezier_parameter() {
            return Ok(self
                .owned_original_parameter(parameter, policy)?
                .map(|parameter| parameter.map(CurveParameter2::from)));
        }
        match self.contains_component_event(parameter, policy)? {
            Classification::Decided(true) => {}
            Classification::Decided(false) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
        let mapped = match self.mapping {
            ParameterComponentMap2::Identity => {
                return Ok(Classification::Decided(Some(parameter.clone())));
            }
            ParameterComponentMap2::Affine(mapping) => {
                return Ok(parameter
                    .affine_image_unbounded(&mapping.scale, &mapping.offset, policy)?
                    .map(Some));
            }
            ParameterComponentMap2::Incident(extension) => {
                let direction = match extension.direction {
                    BezierParameterRayDirection2::Increasing => Real::one(),
                    BezierParameterRayDirection2::Decreasing => -Real::one(),
                };
                decided!(
                    parameter.projective_image_unbounded(
                        &[extension.anchor.clone(), direction - extension.anchor],
                        &[Real::one(), -Real::one()],
                        policy,
                    )?,
                    Ok
                )
            }
        };
        Ok(self
            .domain
            .contains_finite_parameter(&mapped, policy)?
            .map(|inside| (!inside).then_some(mapped)))
    }
}

/// Substitute the incident ray on one axis and clear its denominator using the degree on
/// that axis. The denominator is positive inside the open chart. A refused
/// power table, product or output grid gives storage uncertainty.
/// An inconclusive exact trim gives sign uncertainty.
pub(super) fn bivariate_compose_incident_parameter(
    polynomial: &BivariatePolynomial,
    axis: CurveResultantParameter,
    anchor: &Real,
    direction: BezierParameterRayDirection2,
) -> Classification<BivariatePolynomial> {
    let direction_sign = match direction {
        BezierParameterRayDirection2::Decreasing => -Real::one(),
        BezierParameterRayDirection2::Increasing => Real::one(),
    };
    // t = anchor +/- x/(1-x)
    let numerator = [anchor.clone(), &direction_sign - anchor];
    let denominator = [Real::one(), -Real::one()];
    let transformed = decided!(coefficient_storage(polynomial.substitute_projective_axis(
        axis,
        &numerator,
        &denominator
    )));
    match bivariate_trim_exact(transformed) {
        Some(value) => Classification::Decided(value),
        None => Classification::Uncertain(UncertaintyReason::RealSign),
    }
}

/// Pull an equation or sign selector back along both compact charts, first axis then second.
/// Identity charts borrow the original. Preserve sign uncertainty on a
/// failed trim and storage uncertainty from either affine or incident substitution.
pub(super) fn transform_parameter_component_chart_polynomial<'a>(
    polynomial: &'a BivariatePolynomial,
    first_chart: ParameterComponentChart2<'_>,
    second_chart: ParameterComponentChart2<'_>,
) -> Classification<Cow<'a, BivariatePolynomial>> {
    let mut transformed = Cow::Borrowed(polynomial);
    for (axis, chart) in [
        (CurveResultantParameter::First, first_chart),
        (CurveResultantParameter::Second, second_chart),
    ] {
        match chart.mapping {
            ParameterComponentMap2::Identity => {}
            ParameterComponentMap2::Affine(mapping) => {
                let polynomial = match axis {
                    CurveResultantParameter::First => transformed.substitute_affine(
                        &mapping.scale,
                        &mapping.offset,
                        &Real::one(),
                        &Real::zero(),
                    ),
                    CurveResultantParameter::Second => transformed.substitute_affine(
                        &Real::one(),
                        &Real::zero(),
                        &mapping.scale,
                        &mapping.offset,
                    ),
                };
                let polynomial = decided!(coefficient_storage(polynomial));
                let Some(trimmed) = bivariate_trim_exact(polynomial) else {
                    return Classification::Uncertain(UncertaintyReason::RealSign);
                };
                transformed = Cow::Owned(trimmed);
            }
            ParameterComponentMap2::Incident(extension) => {
                transformed = Cow::Owned(decided!(bivariate_compose_incident_parameter(
                    &transformed,
                    axis,
                    extension.anchor,
                    extension.direction,
                )));
            }
        }
    }
    Classification::Decided(transformed)
}

/// Transform the incidence and branch-selection polynomials together, carrying both signed
/// distances unchanged. Two identity charts can reuse the complete source system.
pub(super) fn transform_parallel_pair_system_for_component_chart<'a>(
    system: &'a BezierParallelPairEquationSystem2,
    first_chart: ParameterComponentChart2<'_>,
    second_chart: ParameterComponentChart2<'_>,
) -> Classification<Cow<'a, BezierParallelPairEquationSystem2>> {
    if matches!(first_chart.mapping, ParameterComponentMap2::Identity)
        && matches!(second_chart.mapping, ParameterComponentMap2::Identity)
    {
        return Classification::Decided(Cow::Borrowed(system));
    }
    let transform = |polynomial: &BivariatePolynomial| {
        transform_parameter_component_chart_polynomial(polynomial, first_chart, second_chart)
            .map(Cow::into_owned)
    };
    Classification::Decided(Cow::Owned(BezierParallelPairEquationSystem2 {
        first_equation: decided!(transform(&system.first_equation)),
        second_equation: decided!(transform(&system.second_equation)),
        norm_equation: decided!(transform(&system.norm_equation)),
        first_projection: decided!(transform(&system.first_projection)),
        second_projection: decided!(transform(&system.second_projection)),
        tangent_cross: decided!(transform(&system.tangent_cross)),
        tangent_dot: decided!(transform(&system.tangent_dot)),
        norm_residual: decided!(transform(&system.norm_residual)),
        first_normal_projection: decided!(transform(&system.first_normal_projection)),
        first_distance: system.first_distance.clone(),
        second_distance: system.second_distance.clone(),
        first_distance_sign: system.first_distance_sign,
        second_distance_sign: system.second_distance_sign,
        weight_product: decided!(transform(&system.weight_product)),
    }))
}

/// Controls which correspondences survive component discovery and whether the original
/// contact curves must satisfy a normal-sheet selection at each candidate.
#[derive(Clone, Copy)]
pub(crate) enum ParameterComponentQuery2<'a> {
    /// Stop at the first selected component; contacts and other components
    /// are intentionally not enumerated after that point. Optional constraints
    /// select the original contact curves' normal sheets.
    FirstComponent(
        /// Optional orientation predicates for the two original parallels in operand order.
        Option<&'a [BezierParallelDerivativeConstraint2; 2]>,
    ),
    /// Retain every finite or incident component together with residual contacts.
    AllComponents(
        /// Optional orientation predicates for the two original parallels in operand order.
        Option<&'a [BezierParallelDerivativeConstraint2; 2]>,
    ),
    /// Finite intersections retain every correspondence and residual contact.
    RetainFinite,
}

impl<'a> ParameterComponentQuery2<'a> {
    /// Borrow the original parallel constraints supplied by a component query.
    pub(super) fn normal_constraints(self) -> Option<&'a [BezierParallelDerivativeConstraint2; 2]> {
        match self {
            Self::FirstComponent(constraints) | Self::AllComponents(constraints) => constraints,
            Self::RetainFinite => None,
        }
    }

    /// Omit both predicates when both requested signs are positive and the caller's
    /// policy resolves both signed distances to zero. Preserve the enumeration mode.
    pub(super) fn without_identity_constraints(self, policy: &CurveContext) -> Self {
        let identity = self.normal_constraints().is_some_and(|constraints| {
            constraints.iter().all(|constraint| {
                constraint.expected == RealSign::Positive
                    && real_sign(constraint.parallel.distance(), policy) == Some(RealSign::Zero)
            })
        });
        if !identity {
            return self;
        }
        match self {
            Self::FirstComponent(_) => Self::FirstComponent(None),
            Self::AllComponents(_) => Self::AllComponents(None),
            Self::RetainFinite => self,
        }
    }
}

/// Polynomial sign evidence for the orientation of one original parallel.
/// The center support's own derivative does not select the fillet normal.
pub(crate) struct BezierParallelDerivativeConstraint2 {
    /// Original contact curve whose offset orientation selects the fillet sheet.
    pub(in crate::bezier_offset) parallel: BezierParallel2,
    /// Pair parameter belonging to that curve.
    pub(in crate::bezier_offset) axis: CurveResultantParameter,
    /// Required derivative multiplier sign, positive or negative.
    pub(in crate::bezier_offset) expected: RealSign,
    /// Incident parameter direction used to resolve a parallel cusp, when supplied.
    pub(in crate::bezier_offset) side: Option<BezierParameterRayDirection2>,
    /// Shared result of deriving the sign polynomials, including any construction error.
    pub(in crate::bezier_offset) polynomials:
        OnceLock<CurveResult<BezierParallelDerivativePolynomials2>>,
}

impl BezierParallelDerivativeConstraint2 {
    /// Replays the constant orientation on a source cell already partitioned
    /// at every source singularity and original-parallel cusp. The cell's
    /// endpoints use its one-sided orientation, including a stationary seam.
    pub(crate) fn selects_regular_range(
        &self,
        range: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        let strict = policy.strict_counterpart();
        let interior = decided!(range.strict_interior_scalar(&strict)?, Ok);
        Ok(self
            .parallel
            .parallel_derivative_scale_sign(&interior.into(), &strict)?
            .map(|sign| sign == self.expected))
    }

    /// Derive the coefficients once on the original axis and borrow them for repeated queries.
    pub(super) fn polynomials(&self) -> CurveResult<&BezierParallelDerivativePolynomials2> {
        match self.polynomials.get_or_init(|| {
            self.parallel
                .derivative_scale_polynomials(self.axis, self.expected, self.side)
        }) {
            Ok(polynomials) => Ok(polynomials),
            Err(error) => Err(error.clone()),
        }
    }
}

/// Univariate orientation predicates embedded on one axis of a parameter pair.
/// A structurally zero offset uses the constant signs of the identity map.
/// The formulas below use the source parameter. On an incident chart each
/// polynomial clears its own power of the positive chart denominator 1 − x,
/// preserving its sign for x < 1. The endpoint x = 1 represents infinity.
pub(super) struct BezierParallelDerivativePolynomials2 {
    /// Axis carrying every nonconstant coefficient.
    pub(super) axis: CurveResultantParameter,
    /// Signed left distance, retained to distinguish an identity offset at zero speed.
    pub(super) offset_distance: Real,
    /// Original rational denominator on this axis, used to exclude poles before sheet replay.
    pub(super) source_weight: Option<BivariatePolynomial>,
    /// Squared homogeneous tangent numerator S, equal to squared source speed times W⁴.
    pub(super) speed_squared: BivariatePolynomial,
    /// K = d W² (H′ₓ Hᵧ − H′ᵧ Hₓ) for tangent numerator H and weight W.
    pub(super) signed_curvature: BivariatePolynomial,
    /// K² − S³, whose sign selects the scale only after checking the unsquared sign of K.
    pub(super) cusp_norm: BivariatePolynomial,
    /// Requested positive or negative orientation relative to the source traversal.
    pub(super) expected: RealSign,
    /// Direction in the current parameter chart for one-sided replay at a cusp.
    pub(super) side: Option<BezierParameterRayDirection2>,
}

impl BezierParallelDerivativePolynomials2 {
    /// Partition candidates at zeros of the orientation predicates before replaying their signs.
    pub(super) fn boundary_polynomials(&self) -> impl Iterator<Item = &BivariatePolynomial> {
        [&self.speed_squared, &self.signed_curvature, &self.cusp_norm]
            .into_iter()
            .chain(&self.source_weight)
    }

    /// Select the requested sheet at this pair. At zero source speed only the identity
    /// offset can select a positive sheet. At a regular-source cusp an incident direction
    /// selects the one-sided sign using strict polynomial derivatives.
    pub(super) fn selected_at(
        &self,
        first: &BezierParameter2,
        second: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        let distance_sign = real_sign(&self.offset_distance, policy);
        if distance_sign == Some(RealSign::Zero) {
            return Ok(Classification::Decided(self.expected == RealSign::Positive));
        }
        let sign =
            |polynomial| signed_bivariate_at_parameter_pair(polynomial, first, second, policy);
        let speed = decided!(sign(&self.speed_squared)?, Ok);
        if speed == RealSign::Negative {
            return Err(CurveError::Topology(
                "parallel source speed squared was certified negative".into(),
            ));
        }
        if let Some(weight) = &self.source_weight
            && decided!(sign(weight)?, Ok) == RealSign::Zero
        {
            return Ok(Classification::Decided(false));
        }
        if speed == RealSign::Zero {
            // Neither possible stationary result selects a negative sheet.
            if self.expected == RealSign::Negative {
                return Ok(Classification::Decided(false));
            }
            return Ok(
                stationary_parallel_scale(&self.offset_distance, distance_sign)
                    .map(|scale| scale == self.expected),
            );
        }
        let scale =
            parallel_derivative_scale_from_curvature_sign(sign(&self.signed_curvature)?, || {
                sign(&self.cusp_norm)
            })?;
        if scale != Classification::Decided(RealSign::Zero) || self.side.is_none() {
            return Ok(scale.map(|scale| scale == self.expected));
        }
        let side_sign = |polynomial: &BivariatePolynomial| {
            // These normal predicates depend on only the original source
            // axis. Separate affine/incident charts preserve that structure.
            let (parameter, coefficients) = match self.axis {
                CurveResultantParameter::First => {
                    debug_assert!(polynomial.coefficients.iter().all(|row| row.len() <= 1));
                    (
                        first,
                        Cow::Owned(
                            polynomial
                                .coefficients
                                .iter()
                                .map(|row| row.first().cloned().unwrap_or_else(Real::zero))
                                .collect::<Vec<_>>(),
                        ),
                    )
                }
                CurveResultantParameter::Second => {
                    debug_assert!(polynomial.coefficients.len() <= 1);
                    (
                        second,
                        Cow::Borrowed(
                            polynomial
                                .coefficients
                                .first()
                                .map(Vec::as_slice)
                                .unwrap_or(&[]),
                        ),
                    )
                }
            };
            parameter_polynomial_side_sign(
                &coefficients,
                &parameter.clone().into(),
                self.side.unwrap(),
                &policy.strict_counterpart(),
            )
        };
        Ok(parallel_derivative_scale_from_curvature_sign(
            side_sign(&self.signed_curvature)?,
            || side_sign(&self.cusp_norm),
        )?
        .map(|scale| scale == self.expected))
    }

    /// Substitute the pair charts and transport an incident direction through the original
    /// axis mapping. Preserve a refused chart substitution separately
    /// from an unresolved or zero scale that prevents direction transport.
    pub(super) fn in_charts(
        &self,
        first: ParameterComponentChart2<'_>,
        second: ParameterComponentChart2<'_>,
    ) -> Classification<Self> {
        let transform = |polynomial| {
            transform_parameter_component_chart_polynomial(polynomial, first, second)
                .map(Cow::into_owned)
        };
        let side = if let Some(side) = self.side {
            let chart = match self.axis {
                CurveResultantParameter::First => first,
                CurveResultantParameter::Second => second,
            };
            let reversed = match chart.mapping {
                ParameterComponentMap2::Identity => false,
                ParameterComponentMap2::Affine(mapping) => {
                    match real_sign(&mapping.scale, &CurveContext::STRICT) {
                        Some(RealSign::Positive) => false,
                        Some(RealSign::Negative) => true,
                        Some(RealSign::Zero) | None => {
                            return Classification::Uncertain(UncertaintyReason::RealSign);
                        }
                    }
                }
                ParameterComponentMap2::Incident(ray) => {
                    ray.direction == BezierParameterRayDirection2::Decreasing
                }
            };
            Some(
                if (side == BezierParameterRayDirection2::Increasing) != reversed {
                    BezierParameterRayDirection2::Increasing
                } else {
                    BezierParameterRayDirection2::Decreasing
                },
            )
        } else {
            None
        };
        Classification::Decided(Self {
            axis: self.axis,
            side,
            offset_distance: self.offset_distance.clone(),
            source_weight: match &self.source_weight {
                Some(weight) => Some(decided!(transform(weight))),
                None => None,
            },
            speed_squared: decided!(transform(&self.speed_squared)),
            signed_curvature: decided!(transform(&self.signed_curvature)),
            cusp_norm: decided!(transform(&self.cusp_norm)),
            expected: self.expected,
        })
    }
}

/// Output of selecting component cells in one chart pair. First-component queries
/// may return as soon as one positive-length correspondence has been proved.
pub(super) struct ParameterComponentSelection2 {
    /// Positive-length correspondences on the retained parameter domains, including incident charts.
    pub(super) components: Vec<CurveParameterComponent2>,
    /// Finite overlap records carrying the branch correspondence back to the source parameters.
    pub(super) component_overlaps: Vec<BezierParameterComponentOverlap2>,
    /// Selected parameter pairs mapped from component events to the two source axes.
    pub(super) selected_pairs: Vec<BezierParallelIntersectionParameterPair2>,
    /// Isolated closed-boundary contacts retaining their exact source parameter evidence.
    pub(super) retained_contacts: Vec<BezierParallelPairIntersectionContact2>,
}

impl ParameterComponentSelection2 {
    /// True when either representation contains a positive-length correspondence.
    pub(super) fn has_components(&self) -> bool {
        !self.components.is_empty() || !self.component_overlaps.is_empty()
    }
}

/// Shared compact charts and the intervals each still owns after subtracting any finite owner.
pub(super) type RetainedComponentDomains2 = (
    Arc<[ComponentParameterChart2; 2]>,
    [Vec<ComponentParameterInterval2>; 2],
);

/// Materialize both charts and their owned intervals once for this chart pair. The caller
/// keeps the slot local to one discovery. An unresolved endpoint or construction error
/// returns before publication, so the slot remains available for another attempt.
pub(super) fn retained_component_domains<'a>(
    slot: &'a std::cell::OnceCell<RetainedComponentDomains2>,
    charts: [ParameterComponentChart2<'_>; 2],
    policy: &CurveContext,
) -> CurveResult<Classification<&'a RetainedComponentDomains2>> {
    if let Some(retained) = slot.get() {
        return Ok(Classification::Decided(retained));
    }
    let charts = decided!(retain_component_charts(charts, policy)?, Ok);
    let mut owned = [Vec::new(), Vec::new()];
    for (chart, owned) in charts.iter().zip(&mut owned) {
        match chart.owned_intervals(policy)? {
            Classification::Decided(intervals) => *owned = intervals,
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
    }
    Ok(Classification::Decided(
        slot.get_or_init(|| (charts, owned)),
    ))
}

#[allow(clippy::too_many_arguments)]
/// Isolate the fixed-coordinate roots on the compact unit chart. For each owned root,
/// split the other coordinate at every selector boundary. Replay endpoints separately
/// from the open sign cells and clip each selected cell to both operands’ owned intervals.
/// Append owned event pairs even when they are isolated. A true return indicates a
/// positive-length cell. Finite-only queries report its existence without storing it.
/// The caller discards accumulated output on a failed classification, construction
/// or reservation, including when earlier events have already supplied pairs.
pub(super) fn select_axis_parameter_components_on_chart(
    factor: &[Real],
    fixed_axis: CurveResultantParameter,
    selector: &ParameterComponentSelector2<'_>,
    first_chart: ParameterComponentChart2<'_>,
    second_chart: ParameterComponentChart2<'_>,
    selected_pairs: &mut Vec<BezierParallelIntersectionParameterPair2>,
    components: &mut Vec<CurveParameterComponent2>,
    query: ParameterComponentQuery2<'_>,
    retained_charts: &std::cell::OnceCell<RetainedComponentDomains2>,
    policy: &CurveContext,
) -> CurveResult<Classification<bool>> {
    if factor.len() <= 1 {
        return Ok(Classification::Decided(false));
    }
    let polynomial =
        match polynomial_from_coefficients(decided!(crate::storage::copy(factor), Ok), policy)? {
            Classification::Decided(Some(polynomial)) => polynomial,
            Classification::Decided(None) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
    let fixed_parameters = decided!(
        polynomial.isolate_unit_interval_roots_with_policy(policy)?,
        Ok
    );
    let fixed_chart = match fixed_axis {
        CurveResultantParameter::First => first_chart,
        CurveResultantParameter::Second => second_chart,
    };
    let mut found = false;
    for fixed in fixed_parameters {
        match fixed_chart.contains_component_event(&fixed.clone().into(), policy)? {
            Classification::Decided(true) => {}
            Classification::Decided(false) => continue,
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
        // Select complete sign cells before clipping. An arbitrary retained
        // domain end inside one cell inherits that cell's certified signs;
        // it must not need a standalone root reconstruction.
        let mut events = decided!(crate::storage::workspace(2), Ok);
        events.extend([
            BezierParameter2::Exact(Real::zero()),
            BezierParameter2::Exact(Real::one()),
        ]);
        for boundary in decided!(selector.boundary_polynomials(), Ok) {
            let boundary = match fixed_axis {
                CurveResultantParameter::First => boundary,
                CurveResultantParameter::Second => decided!(
                    coefficient_storage(bivariate_swap_parameters(&boundary)),
                    Ok
                ),
            };
            let projection = decided!(
                selected_parameter_fiber_parameters(
                    &boundary,
                    &fixed,
                    MAX_PARALLEL_INTERSECTION_RESULTANT_DEGREE,
                    MAX_SELECTED_FIBER_QUOTIENT_DEGREE,
                    &CurveParameterRange2::unit(),
                    policy,
                )?,
                Ok
            );
            let roots = match projection {
                BezierAlgebraicFiberProjection2::Parameters(roots) => roots,
                BezierAlgebraicFiberProjection2::IdenticallyZero => continue,
                BezierAlgebraicFiberProjection2::Degenerate => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
            };
            for root in roots {
                match insert_ordered_parameter_component_boundary(&mut events, root, policy)? {
                    Classification::Decided(()) => {}
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
        }

        let pair = |free: BezierParameter2| match fixed_axis {
            CurveResultantParameter::First => BezierParallelIntersectionParameterPair2 {
                parallel_parameter: fixed.clone(),
                other_parameter: free,
            },
            CurveResultantParameter::Second => BezierParallelIntersectionParameterPair2 {
                parallel_parameter: free,
                other_parameter: fixed.clone(),
            },
        };
        let mut event_inclusion = decided!(crate::storage::workspace(events.len()), Ok);
        for event in &events {
            let event_pair = pair(event.clone());
            let selected = decided!(
                selector.selected_at(
                    CurveResultantParameter::First,
                    &event_pair.parallel_parameter,
                    &event_pair.other_parameter,
                    policy,
                )?,
                Ok
            );
            event_inclusion.push(selected);
            if selected {
                let mapped = match owned_parameter_component_pair_from_chart(
                    &event_pair,
                    first_chart,
                    second_chart,
                    policy,
                )? {
                    Classification::Decided(Some(pair)) => pair,
                    Classification::Decided(None) => continue,
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                };
                if !selected_pairs.contains(&mapped) {
                    decided!(crate::storage::push(selected_pairs, mapped), Ok);
                }
            }
        }

        let mut boundaries = decided!(crate::storage::workspace(events.len()), Ok);
        boundaries.extend(events.into_iter().map(CurveParameter2::from));
        for (boundaries, inclusion) in boundaries.windows(2).zip(event_inclusion.windows(2)) {
            match boundaries[0].cmp_by_refinement(&boundaries[1], policy)? {
                Classification::Decided(std::cmp::Ordering::Less) => {}
                Classification::Decided(std::cmp::Ordering::Equal) => continue,
                Classification::Decided(std::cmp::Ordering::Greater) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Ordering));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
            let sample = decided!(
                boundaries[0].strict_scalar_between_ordered(&boundaries[1], policy)?,
                Ok
            );
            let sample_pair = pair(BezierParameter2::Exact(sample));
            match selector.selected_at(
                CurveResultantParameter::First,
                &sample_pair.parallel_parameter,
                &sample_pair.other_parameter,
                policy,
            )? {
                Classification::Decided(true) => {
                    let (charts, owned) = decided!(
                        retained_component_domains(
                            retained_charts,
                            [first_chart, second_chart],
                            policy,
                        )?,
                        Ok
                    );
                    let fixed_axis_index = match fixed_axis {
                        CurveResultantParameter::First => 0,
                        CurveResultantParameter::Second => 1,
                    };
                    let free_axis_index = 1 - fixed_axis_index;
                    let free_interval = ComponentParameterInterval2 {
                        range: CurveParameterRange2::new_validated(
                            boundaries[0].clone(),
                            boundaries[1].clone(),
                        ),
                        inclusion: [inclusion[0], inclusion[1]],
                    };
                    for fixed_interval in &owned[fixed_axis_index] {
                        match fixed_interval.contains(&fixed.clone().into(), policy)? {
                            Classification::Decided(true) => {}
                            Classification::Decided(false) => continue,
                            Classification::Uncertain(reason) => {
                                return Ok(Classification::Uncertain(reason));
                            }
                        }
                        for owned_free in &owned[free_axis_index] {
                            let free_interval =
                                match free_interval.intersection(owned_free, policy)? {
                                    Classification::Decided(Some(interval)) => interval,
                                    Classification::Decided(None) => continue,
                                    Classification::Uncertain(reason) => {
                                        return Ok(Classification::Uncertain(reason));
                                    }
                                };
                            if matches!(query, ParameterComponentQuery2::RetainFinite) {
                                return Ok(Classification::Decided(true));
                            }
                            let intervals = if fixed_axis_index == 0 {
                                [fixed_interval.clone(), free_interval]
                            } else {
                                [free_interval, fixed_interval.clone()]
                            };
                            let fixed = if fixed_axis_index == 0 {
                                [Some(fixed.clone().into()), None]
                            } else {
                                [None, Some(fixed.clone().into())]
                            };
                            decided!(
                                crate::storage::push(
                                    components,
                                    CurveParameterComponent2::product(
                                        fixed,
                                        Arc::clone(charts),
                                        intervals,
                                    )
                                ),
                                Ok
                            );
                            found = true;
                            if matches!(query, ParameterComponentQuery2::FirstComponent(_)) {
                                return Ok(Classification::Decided(true));
                            }
                        }
                    }
                }
                Classification::Decided(false) => {}
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
    }
    Ok(Classification::Decided(found))
}

/// Map both coordinates back to the source parameters, checking first-axis ownership
/// before the second. An excluded coordinate yields no pair; an undecided boundary
/// comparison propagates its reason.
pub(super) fn owned_parameter_component_pair_from_chart(
    pair: &BezierParallelIntersectionParameterPair2,
    first_chart: ParameterComponentChart2<'_>,
    second_chart: ParameterComponentChart2<'_>,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<BezierParallelIntersectionParameterPair2>>> {
    let first = match first_chart.owned_original_parameter(&pair.parallel_parameter, policy)? {
        Classification::Decided(Some(parameter)) => parameter,
        Classification::Decided(None) => return Ok(Classification::Decided(None)),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    let second = match second_chart.owned_original_parameter(&pair.other_parameter, policy)? {
        Classification::Decided(Some(parameter)) => parameter,
        Classification::Decided(None) => return Ok(Classification::Decided(None)),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    Ok(Classification::Decided(Some(
        BezierParallelIntersectionParameterPair2 {
            parallel_parameter: first,
            other_parameter: second,
        },
    )))
}

/// Select support branches and isolated events on the finite and incident parameter charts.
/// Transform the selector with the support, then clip positive-length pieces to intervals
/// owned by both source domains. Closed-boundary contacts carry their original parameters.
/// First-component queries return at the first owned positive-length piece. Finite replay
/// requires a branch correspondence and reports `Boundary` for a positive-length axis
/// component. Undecided predicates and construction errors discard the local accumulation.
pub(super) fn select_parameter_component_in_domain(
    support: &BivariatePolynomial,
    selector: &ParameterComponentSelector2<'_>,
    domains: [CurveParameterDomain2<'_>; 2],
    query: ParameterComponentQuery2<'_>,
    policy: &CurveContext,
    config: CurveIntersectionResultantConfig,
) -> CurveResult<Classification<ParameterComponentSelection2>> {
    debug_assert!(
        !matches!(query, ParameterComponentQuery2::RetainFinite)
            || domains.iter().all(|domain| domain.extension.is_none())
    );
    let mut components = Vec::new();
    let mut component_overlaps = Vec::new();
    let mut selected_pairs = Vec::new();
    let mut retained_contacts = Vec::new();
    // Each query has one policy and at most four chart domains. Retain only
    // decided ranges, on demand: a finite selected component must not force
    // an unused extension's barrier conversion or refinement.
    let ranges: [[_; 2]; 2] =
        std::array::from_fn(|_| std::array::from_fn(|_| std::cell::OnceCell::new()));
    let finite_maps: [_; 2] = std::array::from_fn(|_| std::cell::OnceCell::new());
    let chart = |axis: usize,
                 extended: bool|
     -> CurveResult<Classification<Option<ParameterComponentChart2<'_>>>> {
        if extended {
            let Some(extension) = domains[axis].extension else {
                return Ok(Classification::Decided(None));
            };
            match extension.is_empty(policy)? {
                Classification::Decided(true) => return Ok(Classification::Decided(None)),
                Classification::Decided(false) => {}
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
            Ok(Classification::Decided(Some(ParameterComponentChart2 {
                domain: domains[axis],
                mapping: ParameterComponentMap2::Incident(extension),
                range: &ranges[axis][1],
            })))
        } else {
            Ok(ParameterComponentChart2::authored(
                domains[axis],
                &finite_maps[axis],
                &ranges[axis][0],
                policy,
            )?
            .map(Some))
        }
    };
    for second_extended in [false, true] {
        let second_chart = match chart(1, second_extended)? {
            Classification::Decided(Some(chart)) => chart,
            Classification::Decided(None) => continue,
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
        for first_extended in [false, true] {
            let first_chart = match chart(0, first_extended)? {
                Classification::Decided(Some(chart)) => chart,
                Classification::Decided(None) => continue,
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            };
            let chart_support = decided!(
                transform_parameter_component_chart_polynomial(support, first_chart, second_chart),
                Ok
            );
            let normal_constraints = match query.normal_constraints() {
                Some(constraints) => {
                    Some([constraints[0].polynomials()?, constraints[1].polynomials()?])
                }
                None => selector
                    .normal_constraints()
                    .map(|constraints| constraints.each_ref()),
            };
            let chart_constraints = if let Some(constraints) = normal_constraints {
                let first = decided!(constraints[0].in_charts(first_chart, second_chart), Ok);
                let second = decided!(constraints[1].in_charts(first_chart, second_chart), Ok);
                Some([first, second])
            } else {
                None
            };
            let chart_branch;
            let chart_system;
            let chart_filter;
            let selector = match selector {
                ParameterComponentSelector2::Positive(branch, _) => {
                    chart_branch = decided!(
                        transform_parameter_component_chart_polynomial(
                            branch,
                            first_chart,
                            second_chart,
                        ),
                        Ok
                    );
                    ParameterComponentSelector2::Positive(&chart_branch, chart_constraints.as_ref())
                }
                ParameterComponentSelector2::ParallelPair {
                    normal_constraints: _,
                    system,
                    parameter_filter,
                } => {
                    chart_system = decided!(
                        transform_parallel_pair_system_for_component_chart(
                            system,
                            first_chart,
                            second_chart,
                        ),
                        Ok
                    );
                    chart_filter = match parameter_filter {
                        Some(filter) => Some(decided!(
                            transform_parameter_component_chart_polynomial(
                                filter,
                                first_chart,
                                second_chart
                            ),
                            Ok
                        )),
                        None => None,
                    };
                    ParameterComponentSelector2::ParallelPair {
                        normal_constraints: chart_constraints.as_ref(),
                        system: &chart_system,
                        parameter_filter: chart_filter.as_deref(),
                    }
                }
            };
            let retained_charts = std::cell::OnceCell::new();
            let axis_report =
                extract_bivariate_polynomial_system_axis_factors(&chart_support, &chart_support);
            if axis_report.status == BivariatePolynomialAxisFactorStatus::StorageUnavailable {
                return Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable,
                ));
            }
            if axis_report.status == BivariatePolynomialAxisFactorStatus::BudgetExhausted {
                return Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted,
                ));
            }
            let chart_support = if axis_report.status
                == BivariatePolynomialAxisFactorStatus::Reduced
            {
                for (factor, axis) in [
                    (
                        &axis_report.first_parameter_factor,
                        CurveResultantParameter::First,
                    ),
                    (
                        &axis_report.second_parameter_factor,
                        CurveResultantParameter::Second,
                    ),
                ] {
                    match select_axis_parameter_components_on_chart(
                        factor,
                        axis,
                        &selector,
                        first_chart,
                        second_chart,
                        &mut selected_pairs,
                        &mut components,
                        query,
                        &retained_charts,
                        policy,
                    )? {
                        Classification::Decided(true) => {
                            // Full finite rational queries remove constant
                            // images first and exclude poles in the selector.
                            // An axis component here has no bijective map.
                            if matches!(query, ParameterComponentQuery2::RetainFinite) {
                                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                            }
                            if matches!(query, ParameterComponentQuery2::FirstComponent(_)) {
                                return Ok(Classification::Decided(ParameterComponentSelection2 {
                                    components,
                                    component_overlaps,
                                    selected_pairs,
                                    retained_contacts,
                                }));
                            }
                        }
                        Classification::Decided(false) => {}
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                }
                let Some([reduced, _]) = axis_report.reduced_equations else {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                };
                Cow::Owned(reduced)
            } else {
                chart_support
            };
            if bivariate_unit_square_has_strict_bernstein_sign(&chart_support, policy)? {
                continue;
            }
            let component = match parameter_component_system_with_selector(
                [chart_support.as_ref(); 2],
                &selector,
                policy,
                config,
            )? {
                Classification::Decided(Some(component)) => component,
                Classification::Decided(None) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            };
            let component = component.evidence;
            if component.overlaps.iter().any(|overlap| {
                !component
                    .component_overlaps
                    .iter()
                    .any(|evidence| evidence.overlap() == overlap)
            }) {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            let first_range = decided!(first_chart.compact_range(policy)?, Ok);
            let second_range = decided!(second_chart.compact_range(policy)?, Ok);
            for overlap in component.component_overlaps.iter() {
                match overlap.has_positive_overlap(first_range, second_range, policy)? {
                    Classification::Decided(true) => {
                        if !matches!(query, ParameterComponentQuery2::RetainFinite) {
                            let (charts, owned) = decided!(
                                retained_component_domains(
                                    &retained_charts,
                                    [first_chart, second_chart],
                                    policy,
                                )?,
                                Ok
                            );
                            for first in &owned[0] {
                                for second in &owned[1] {
                                    match overlap.has_positive_overlap(
                                        &first.range,
                                        &second.range,
                                        policy,
                                    )? {
                                        Classification::Decided(true) => {}
                                        Classification::Decided(false) => continue,
                                        Classification::Uncertain(reason) => {
                                            return Ok(Classification::Uncertain(reason));
                                        }
                                    }
                                    decided!(
                                        crate::storage::push(
                                            &mut components,
                                            CurveParameterComponent2::implicit(
                                                overlap.clone(),
                                                Arc::clone(charts),
                                                [first.clone(), second.clone()],
                                            )
                                        ),
                                        Ok
                                    );
                                    if matches!(query, ParameterComponentQuery2::FirstComponent(_))
                                    {
                                        return Ok(Classification::Decided(
                                            ParameterComponentSelection2 {
                                                components,
                                                component_overlaps,
                                                selected_pairs,
                                                retained_contacts,
                                            },
                                        ));
                                    }
                                }
                            }
                            continue;
                        }
                        let maps = [first_chart, second_chart].map(|chart| match chart.mapping {
                            ParameterComponentMap2::Identity => ParameterComponentAffineMap2 {
                                scale: Real::one(),
                                offset: Real::zero(),
                            },
                            ParameterComponentMap2::Affine(map) => map.clone(),
                            ParameterComponentMap2::Incident(_) => {
                                unreachable!("finite component discovery has no incident chart")
                            }
                        });
                        match overlap.clone().in_parameter_charts(maps, policy)? {
                            Classification::Decided(overlap) => {
                                decided!(crate::storage::push(&mut component_overlaps, overlap), Ok)
                            }
                            Classification::Uncertain(reason) => {
                                return Ok(Classification::Uncertain(reason));
                            }
                        }
                        continue;
                    }
                    Classification::Decided(false) => {}
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
                let contacts = decided!(
                    overlap.closed_boundary_contacts(first_range, second_range, policy)?,
                    Ok
                );
                for mut contact in contacts {
                    let mut owned = [None, None];
                    for ((chart, parameter), slot) in [
                        (first_chart, &contact.first_parameter),
                        (second_chart, &contact.second_parameter),
                    ]
                    .into_iter()
                    .zip(&mut owned)
                    {
                        match chart.owned_retained_parameter(parameter, policy)? {
                            Classification::Decided(Some(parameter)) => *slot = Some(parameter),
                            Classification::Decided(None) => break,
                            Classification::Uncertain(reason) => {
                                return Ok(Classification::Uncertain(reason));
                            }
                        }
                    }
                    let [Some(first), Some(second)] = owned else {
                        continue;
                    };
                    contact.first_parameter = first;
                    contact.second_parameter = second;
                    match parallel_pair_contact_parameters_are_retained(
                        &retained_contacts,
                        &contact.first_parameter,
                        &contact.second_parameter,
                        policy,
                    )? {
                        Classification::Decided(true) => continue,
                        Classification::Decided(false) => {
                            decided!(crate::storage::push(&mut retained_contacts, contact), Ok)
                        }
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                }
            }
            for pair in &component.selected_pairs {
                let pair = match owned_parameter_component_pair_from_chart(
                    pair,
                    first_chart,
                    second_chart,
                    policy,
                )? {
                    Classification::Decided(Some(pair)) => pair,
                    Classification::Decided(None) => continue,
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                };
                if !selected_pairs.contains(&pair) {
                    decided!(crate::storage::push(&mut selected_pairs, pair), Ok);
                }
            }
        }
    }
    Ok(Classification::Decided(ParameterComponentSelection2 {
        components,
        component_overlaps,
        selected_pairs,
        retained_contacts,
    }))
}

/// A geometric blocker permits another projection. A refused work or storage request
/// must reach the caller before an incomplete or alternate result can be published.
fn optional_projection_blocker<T>(reason: UncertaintyReason) -> Classification<Option<T>> {
    if reason.is_resource_failure() {
        Classification::Uncertain(reason)
    } else {
        crate::policy::classification_after_work(Classification::Decided(None))
    }
}

/// Project the offset pair after removing certified source correspondences. Select positive-
/// dimensional components on the supplied domains and retain isolated residual candidates
/// for replay. A geometric miss permits fallback. Resource failures stop this attempt.
pub(super) fn project_parallel_pair_without_components_in_domain(
    system: &BezierParallelPairEquationSystem2,
    first: &BezierParallel2,
    second: &BezierParallel2,
    source_overlap: &Classification<CertifiedParallelSourceOverlap2>,
    domains: [CurveParameterDomain2<'_>; 2],
    query: ParameterComponentQuery2<'_>,
    parameter_filter: Option<&BivariatePolynomial>,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<BezierParallelPairDomainProjection2>>> {
    let source = match source_overlap {
        Classification::Decided(source) => source,
        Classification::Uncertain(reason) => return Ok(optional_projection_blocker(*reason)),
    };
    let original_equations = [
        decided!(crate::storage::copy_bivariate(&system.first_equation), Ok),
        decided!(crate::storage::copy_bivariate(&system.second_equation), Ok),
    ];
    let source_residual = decided!(
        parallel_pair_equations_without_source_components(&original_equations, first, second)?,
        Ok
    );
    let source_component_removed = source_residual.is_some();
    let mut residual_equations = source_residual.unwrap_or(original_equations);
    let project = |equations: &[BivariatePolynomial; 2]| {
        project_parallel_intersection_system(&equations[0], &equations[1], domains, policy)
    };
    let config = CurveIntersectionResultantConfig {
        min_precision: PARALLEL_INTERSECTION_RESULTANT_PRECISION,
        max_resultant_degree: MAX_PARALLEL_INTERSECTION_RESULTANT_DEGREE,
    };
    let mut pair_component_support = None;
    let mut residual_was_saturated = false;
    match extract_bivariate_axis_components(&residual_equations) {
        Classification::Decided(Some(axis)) => {
            pair_component_support = decided!(
                coefficient_storage(parameter_component_union_support(&axis.supports)),
                Ok
            );
            residual_equations = axis.residual_equations;
            residual_was_saturated = true;
        }
        Classification::Decided(None) => {}
        Classification::Uncertain(reason) => return Ok(optional_projection_blocker(reason)),
    }
    let initial_candidates = match project(&residual_equations)? {
        Classification::Decided(candidates) => candidates,
        Classification::Uncertain(reason) => return Ok(optional_projection_blocker(reason)),
    };
    let candidates = if matches!(
        initial_candidates,
        CurveIntersectionCandidates2::DegenerateResultant
    ) {
        let extracted = match extract_bivariate_system_components(residual_equations, config) {
            Classification::Decided(extracted) => extracted,
            Classification::Uncertain(reason) => return Ok(optional_projection_blocker(reason)),
        };
        if extracted.support.is_none() {
            return Ok(Classification::Decided(None));
        }
        pair_component_support = decided!(
            coefficient_storage(merge_parameter_component_support(
                pair_component_support,
                extracted.support
            )),
            Ok
        );
        residual_equations = extracted.residual_equations;
        residual_was_saturated = true;
        match project(&residual_equations)? {
            Classification::Decided(candidates)
                if !matches!(
                    candidates,
                    CurveIntersectionCandidates2::DegenerateResultant
                ) =>
            {
                candidates
            }
            Classification::Decided(_) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => return Ok(optional_projection_blocker(reason)),
        }
    } else {
        initial_candidates
    };
    let mut retained_contacts = Vec::new();
    let mut components = Vec::new();
    let mut component_overlaps = Vec::new();
    let radical_component_projection = if let Some(support) = pair_component_support {
        let constraint = match parameter_domain_constraint(
            support,
            &system.norm_equation,
            domains,
            policy,
            config,
        )? {
            Classification::Decided(constraint) => constraint,
            Classification::Uncertain(reason) => return Ok(optional_projection_blocker(reason)),
        };
        let mut selected_pairs = Vec::new();
        if let Some(component_support) = constraint.component_support {
            let selection = match select_parameter_component_in_domain(
                &component_support,
                &ParameterComponentSelector2::ParallelPair {
                    normal_constraints: None,
                    system,
                    parameter_filter,
                },
                domains,
                query,
                policy,
                config,
            )? {
                Classification::Decided(selection) => selection,
                Classification::Uncertain(reason) => {
                    return Ok(optional_projection_blocker(reason));
                }
            };
            if selection.has_components()
                && matches!(query, ParameterComponentQuery2::FirstComponent(_))
            {
                return Ok(Classification::Decided(Some(
                    BezierParallelPairDomainProjection2::Components(selection.components),
                )));
            }
            decided!(
                crate::storage::append(&mut components, selection.components),
                Ok
            );
            selected_pairs = selection.selected_pairs;
            component_overlaps = selection.component_overlaps;
            decided!(
                crate::storage::append(&mut retained_contacts, selection.retained_contacts),
                Ok
            );
        }
        match decided!(
            retain_parameter_component_pairs(
                constraint.isolated_projection,
                selected_pairs,
                Vec::new()
            ),
            Ok
        ) {
            Some(projection) => Some(decided!(crate::storage::boxed(projection), Ok)),
            None => None,
        }
    } else {
        None
    };
    let residual_equations = if source_component_removed || residual_was_saturated {
        Some(decided!(crate::storage::boxed(residual_equations), Ok))
    } else {
        None
    };
    Ok(Classification::Decided(Some(
        BezierParallelPairDomainProjection2::Enumerated {
            projection: BezierParallelPairProjection2 {
                candidates,
                basis: BezierParallelPairProjectionBasis2::ProjectionEquations,
                overlap: source.selected_overlap().cloned(),
                component_overlap_evidence: component_overlaps,
                selected_pairs: decided!(crate::storage::copy(&source.contacts), Ok),
                residual_equations,
                radical_component_projection,
            },
            retained_contacts,
            components,
        },
    )))
}

/// Project intersections over the two closed unit charts. Sampled fibers guide the order of
/// component discovery. A shared source still requires replay of the residual intersections.
/// If the original resultant degenerates, try component removal and then the first equation
/// with the norm equation. The returned basis identifies which equations produced the candidates.
pub(super) fn project_unit_parallel_pair_intersection_system(
    system: &BezierParallelPairEquationSystem2,
    first: &BezierParallel2,
    second: &BezierParallel2,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierParallelPairDomainProjection2>> {
    let unit = CurveParameterRange2::unit();
    let domains = [CurveParameterDomain2::new(&unit, None); 2];
    let project_without_components =
        |source_overlap: &Classification<CertifiedParallelSourceOverlap2>| {
            project_parallel_pair_without_components_in_domain(
                system,
                first,
                second,
                source_overlap,
                domains,
                ParameterComponentQuery2::RetainFinite,
                None,
                policy,
            )
        };
    let enumerated = |projection| BezierParallelPairDomainProjection2::Enumerated {
        projection,
        retained_contacts: Vec::new(),
        components: Vec::new(),
    };
    let may_component = decided!(
        sampled_fibers_suggest_component([&system.first_equation, &system.second_equation]),
        Ok
    );
    // A source correspondence certifies its component, not the absence of
    // other contacts. Unit and retained domains share axis extraction,
    // component selection and residual projection before claiming completeness.
    let structural_overlap = may_component
        .then(|| structural_parallel_overlap(first, second, policy))
        .transpose()?
        .flatten();
    let mut source_overlap = if let Some(overlap) = structural_overlap {
        Some(Classification::Decided(
            CertifiedParallelSourceOverlap2::without_contacts(
                CertifiedParallelSourceOverlapKind2::Selected(overlap),
            ),
        ))
    } else {
        may_component
            .then(|| certified_parallel_source_overlap(first, second, policy))
            .transpose()?
    };
    if let Some(source_overlap) = source_overlap.as_ref()
        && let Some(projection) = decided!(project_without_components(source_overlap)?, Ok)
    {
        return Ok(Classification::Decided(projection));
    }

    let projected = decided!(
        project_parallel_intersection_system(
            &system.first_equation,
            &system.second_equation,
            domains,
            policy,
        )?,
        Ok
    );
    if !matches!(projected, CurveIntersectionCandidates2::DegenerateResultant) {
        return Ok(Classification::Decided(enumerated(
            BezierParallelPairProjection2 {
                candidates: projected,
                basis: BezierParallelPairProjectionBasis2::ProjectionEquations,
                overlap: None,
                component_overlap_evidence: Vec::new(),
                selected_pairs: Vec::new(),
                residual_equations: None,
                radical_component_projection: None,
            },
        )));
    }
    if source_overlap.is_none() {
        source_overlap = Some(certified_parallel_source_overlap(first, second, policy)?);
    }
    let source_overlap = source_overlap.expect("degenerate projection classified its source");
    if let Some(projection) = decided!(project_without_components(&source_overlap)?, Ok) {
        return Ok(Classification::Decided(projection));
    }
    let fallback = decided!(
        project_parallel_intersection_system(
            &system.first_equation,
            &system.norm_equation,
            domains,
            policy,
        )?,
        Ok
    );
    if matches!(fallback, CurveIntersectionCandidates2::DegenerateResultant)
        && let Classification::Uncertain(reason) = source_overlap
    {
        return Ok(Classification::Uncertain(reason));
    }
    Ok(Classification::Decided(enumerated(
        BezierParallelPairProjection2 {
            candidates: fallback,
            basis: BezierParallelPairProjectionBasis2::FirstAndNorm,
            overlap: None,
            component_overlap_evidence: Vec::new(),
            selected_pairs: match source_overlap {
                Classification::Decided(source) => source.contacts,
                Classification::Uncertain(_) => Vec::new(),
            },
            residual_equations: None,
            radical_component_projection: None,
        },
    )))
}

/// Build the squared-distance polynomial of the two rational **sources**. Callers use this
/// when both signed offsets are certified zero. The first coordinate is the center parameter,
/// the second is the candidate parameter. Clear both source denominators after checking their
/// weights at the center and throughout the candidate range. No source velocity enters the
/// relation, so a stationary parameter with finite coordinates is admissible.
pub(super) fn parallel_source_fixed_distance_incidence(
    center: &BezierParallel2,
    candidate: &BezierParallel2,
    radius_squared: &Real,
    center_parameter: &CurveParameter2,
    candidate_range: &CurveParameterRange2,
    policy: &CurveContext,
) -> CurveResult<Classification<BivariatePolynomial>> {
    let center_source = center.source_power_basis()?;
    let candidate_source = candidate.source_power_basis()?;
    if let Some(weight) = center_source.weight {
        match policy.strict_predicate_pass(|| center_parameter.polynomial_sign(weight, policy))? {
            Classification::Decided(RealSign::Positive | RealSign::Negative) => {}
            Classification::Decided(RealSign::Zero) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
    }
    if let Some(weight) = candidate_source.weight {
        match polynomial_is_nonzero_on_parameter_range(weight, candidate_range, policy)? {
            Classification::Decided(true) => {}
            Classification::Decided(false) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
    }
    let unit = [Real::one()];
    let center_weight = center_source.weight.unwrap_or(&unit);
    let candidate_weight = candidate_source.weight.unwrap_or(&unit);
    let delta_x = bivariate_parameter_difference(
        center_weight,
        candidate_source.x_numerator,
        center_source.x_numerator,
        candidate_weight,
    )?;
    let delta_y = bivariate_parameter_difference(
        center_weight,
        candidate_source.y_numerator,
        center_source.y_numerator,
        candidate_weight,
    )?;
    let weight_product = bivariate_outer_product(center_weight, candidate_weight)?;
    Ok(Classification::Decided(bivariate_subtract(
        &bivariate_add(
            &bivariate_multiply(&delta_x, &delta_x),
            &bivariate_multiply(&delta_y, &delta_y),
        ),
        &bivariate_scale(
            bivariate_multiply(&weight_product, &weight_product),
            radius_squared,
        ),
    )))
}

/// Constructs the polynomial candidate relation for points on two selected
/// analytic parallels at a prescribed squared distance.
///
/// The first parameter is the retained center and the second is the candidate.
/// With source-point numerator difference `Delta`, speed squares `Su,St`,
/// source-weight product `W`, signed offset distances `du,dv`, and target
/// square `r2`, the exact relation after multiplying by both positive speeds
/// is
///
/// `A sqrt(Su St) + B sqrt(Su) + C sqrt(St) + E = 0`.
///
/// Squaring first in `sqrt(St)` gives `F0 + F1 sqrt(Su) = 0`; squaring once
/// more gives the projected incidence `F0^2-Su F1^2=0`. The returned radical
/// expressions retain both unsquared relations for selected-branch replay.
/// When a signed offset is zero its speed radical drops out of the candidate polynomial.
/// This general path still requires a defined center frame and a regular candidate range.
pub(super) fn parallel_fixed_distance_system(
    center: &BezierParallel2,
    candidate: &BezierParallel2,
    radius_squared: &Real,
    candidate_range: &CurveParameterRange2,
    center_parameter: &CurveParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierParallelFixedDistanceSystem2>> {
    let center_source = center.source_power_basis()?;
    let candidate_source = candidate.source_power_basis()?;
    let center_differential = center.differential()?;
    let candidate_differential = candidate.differential()?;
    // Distance replay needs a finite selected source frame, not a whole
    // native source or a nonzero parallel derivative. Circle construction
    // separately certifies any oriented tangent it retains.
    if let Classification::Uncertain(reason) =
        center.certify_source_frame_at(center_parameter, policy)?
    {
        return Ok(Classification::Uncertain(reason));
    }
    let candidate_speed = parallel_speed_squared_polynomial(candidate_differential)?;
    for coefficients in candidate_source
        .weight
        .into_iter()
        .chain(Some(candidate_speed.as_slice()))
    {
        match polynomial_is_nonzero_on_parameter_range(coefficients, candidate_range, policy)? {
            Classification::Decided(true) => {}
            Classification::Decided(false) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
    }

    let unit = [Real::one()];
    let center_weight = center_source.weight.unwrap_or(&unit);
    let candidate_weight = candidate_source.weight.unwrap_or(&unit);
    let delta_x = bivariate_parameter_difference(
        center_weight,
        candidate_source.x_numerator,
        center_source.x_numerator,
        candidate_weight,
    )?;
    let delta_y = bivariate_parameter_difference(
        center_weight,
        candidate_source.y_numerator,
        center_source.y_numerator,
        candidate_weight,
    )?;
    let center_speed_squared = bivariate_outer_product(
        &parallel_speed_squared_polynomial(center_differential)?,
        &unit,
    )?;
    let candidate_speed_squared = bivariate_outer_product(&unit, &candidate_speed)?;
    let candidate_tangent_x = bivariate_outer_product(&unit, &candidate_differential.tangent_x)?;
    let candidate_tangent_y = bivariate_outer_product(&unit, &candidate_differential.tangent_y)?;
    let candidate_normal_projection = bivariate_subtract(
        &bivariate_multiply(&delta_y, &candidate_tangent_x),
        &bivariate_multiply(&delta_x, &candidate_tangent_y),
    );
    let center_normal_projection = bivariate_subtract(
        &bivariate_multiply_first_parameter(&delta_y, &center_differential.tangent_x),
        &bivariate_multiply_first_parameter(&delta_x, &center_differential.tangent_y),
    );
    let tangent_dot = bivariate_add(
        &bivariate_outer_product(
            &center_differential.tangent_x,
            &candidate_differential.tangent_x,
        )?,
        &bivariate_outer_product(
            &center_differential.tangent_y,
            &candidate_differential.tangent_y,
        )?,
    );
    let weight = bivariate_outer_product(center_weight, candidate_weight)?;
    let weight_squared = bivariate_multiply(&weight, &weight);
    let squared_delta = bivariate_add(
        &bivariate_multiply(&delta_x, &delta_x),
        &bivariate_multiply(&delta_y, &delta_y),
    );
    let a = bivariate_add(
        &squared_delta,
        &bivariate_scale(
            weight_squared.clone(),
            &(center.distance() * center.distance() + candidate.distance() * candidate.distance()
                - radius_squared),
        ),
    );
    let b = bivariate_scale(
        bivariate_multiply(&weight, &candidate_normal_projection),
        &(Real::from(2_u8) * candidate.distance()),
    );
    let c = bivariate_scale(
        bivariate_multiply(&weight, &center_normal_projection),
        &(Real::from(-2_i8) * center.distance()),
    );
    let e = bivariate_scale(
        bivariate_multiply(&weight_squared, &tangent_dot),
        &(Real::from(-2_i8) * center.distance() * candidate.distance()),
    );

    let f0 = bivariate_subtract(
        &bivariate_add(
            &bivariate_multiply(&e, &e),
            &bivariate_multiply(&bivariate_multiply(&b, &b), &center_speed_squared),
        ),
        &bivariate_add(
            &bivariate_multiply(&candidate_speed_squared, &bivariate_multiply(&c, &c)),
            &bivariate_multiply(
                &bivariate_multiply(&candidate_speed_squared, &bivariate_multiply(&a, &a)),
                &center_speed_squared,
            ),
        ),
    );
    let f1 = bivariate_scale(
        bivariate_subtract(
            &bivariate_multiply(&e, &b),
            &bivariate_multiply(&candidate_speed_squared, &bivariate_multiply(&c, &a)),
        ),
        &Real::from(2_u8),
    );
    // A zero displacement removes its speed radical. Isolate the smaller
    // norm directly; squaring it again only adds multiplicity and carries an
    // irrelevant source-speed factor into every later selected-fiber replay.
    // Both source speeds have already been certified nonzero on their domains.
    let center_is_zero =
        real_sign(center.distance(), &CurveContext::STRICT) == Some(RealSign::Zero);
    let candidate_is_zero =
        real_sign(candidate.distance(), &CurveContext::STRICT) == Some(RealSign::Zero);
    let incidence = match (center_is_zero, candidate_is_zero) {
        (true, true) => a.clone(),
        (true, false) => bivariate_subtract(
            &bivariate_multiply(&bivariate_multiply(&a, &a), &candidate_speed_squared),
            &bivariate_multiply(&b, &b),
        ),
        (false, true) => bivariate_subtract(
            &bivariate_multiply(&bivariate_multiply(&a, &a), &center_speed_squared),
            &bivariate_multiply(&c, &c),
        ),
        (false, false) => bivariate_subtract(
            &bivariate_multiply(&f0, &f0),
            &bivariate_multiply(&bivariate_multiply(&f1, &f1), &center_speed_squared),
        ),
    };
    Ok(Classification::Decided(
        BezierParallelFixedDistanceSystem2 {
            incidence,
            center_speed_squared,
            candidate_speed_squared,
            squared_branch: BezierAlgebraicCuspTwoTermExpression2 {
                rational: f0,
                radical: f1,
            },
            circle: BezierParallelTwoNormalExpression2 {
                product: a,
                center: b,
                candidate: c,
                rational: e,
            },
        },
    ))
}

/// Form contact equations for two nonzero signed offsets using their original source
/// tangent fields. The unit-domain option checks full-chart regularity and allows a
/// disjoint-bounds result. Other domains require the caller's local guards and replay.
pub(super) fn parallel_pair_equation_system(
    first: &BezierParallel2,
    second: &BezierParallel2,
    unit_domain: bool,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<BezierParallelPairEquationSystem2>>> {
    parallel_pair_equation_system_with_tangent_fields(
        first,
        second,
        None,
        None,
        unit_domain,
        policy,
    )
}
