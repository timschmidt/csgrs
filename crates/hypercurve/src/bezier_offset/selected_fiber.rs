//! Keep a selected base root, a bivariate equation and one fiber isolator
//! together. Transport that choice through chart changes. A global
//! projection supplies candidates only. An independent observation
//! must account for the source policy even when it reuses an exact image.

use super::*;

/// Work-denial, retry and shared-field regressions.
#[cfg(test)]
mod budget_tests;
/// Finite-image, pole, conjugate and ordering regressions.
#[cfg(test)]
mod image_tests;

/// A projection can depend on the fibers of two finite boundaries
/// and one shared candidate fiber. Each entry shares the original
/// equation, selected base and policy. No comparison result is stored.
type AdmittedFibers = [Option<BezierAlgebraicSelectedFiberAuthority2>; 3];

thread_local! {
    /// Scoped to a synchronous projection on this thread. An independent
    /// observation must consume its own inputs before using this evidence.
    static ADMITTED_FIBERS: std::cell::RefCell<AdmittedFibers> =
        const { std::cell::RefCell::new([None, None, None]) };
}

/// Restore the enclosing projection even when an inner call unwinds.
struct FiberScope(
    /// Authorities that were active before this projection started.
    AdmittedFibers,
);

impl Drop for FiberScope {
    /// Reinstate the enclosing projection’s authorities.
    fn drop(&mut self) {
        ADMITTED_FIBERS.replace(std::mem::take(&mut self.0));
    }
}

/// Charge qualified boundaries and any candidate fiber before strict comparisons.
/// The isolator can then compare against the same selected roots without
/// another terminal decision. A strict caller cannot open this scope.
pub(crate) fn with_admitted_fibers<T>(
    range: &CurveParameterRange2,
    candidate: Option<&BezierAlgebraicSelectedFiberParameter2>,
    policy: &CurveContext,
    evaluate: impl FnOnce() -> CurveResult<Classification<T>>,
) -> CurveResult<Classification<T>> {
    with_admitted_fiber_inputs(
        [
            range.start().as_selected_fiber(),
            range.end().as_selected_fiber(),
            candidate,
        ],
        policy,
        evaluate,
    )
}

/// Charge up to two selected inputs before strict comparison or
/// incidence replay. An ordinary scalar needs no fiber admission. The
/// comparison cannot authorize a new approximate decision.
pub(super) fn strict_fiber_comparison<T>(
    first: Option<&BezierAlgebraicSelectedFiberParameter2>,
    second: Option<&BezierAlgebraicSelectedFiberParameter2>,
    policy: &CurveContext,
    evaluate: impl FnOnce() -> CurveResult<Classification<T>>,
) -> CurveResult<Classification<T>> {
    with_admitted_fiber_inputs([first, second, None], policy, || {
        policy.strict_predicate_pass(evaluate)
    })
}

/// Admit precisely the authorities used by one strict comparison. A
/// projection can use the two range boundaries and one candidate, or
/// compare a source and its image after clipping. Restore the previous
/// set on return or unwinding, including nested projections. Check
/// work before entering even an uncharged callback and after it returns.
/// An error from the callback remains distinct from a blocked decision.
fn with_admitted_fiber_inputs<T>(
    roots: [Option<&BezierAlgebraicSelectedFiberParameter2>; 3],
    policy: &CurveContext,
    evaluate: impl FnOnce() -> CurveResult<Classification<T>>,
) -> CurveResult<Classification<T>> {
    crate::policy::classify_result_with_work(|| {
        if !policy.permits_approximate_512() {
            return evaluate();
        }
        let inputs = roots.map(|input| {
            input
                .map(|root| &root.data.authority)
                .filter(|authority| authority.data.policy.selects_approximate_512())
        });
        if inputs.iter().all(Option::is_none) {
            return evaluate();
        }
        for input in inputs.iter().flatten() {
            policy.validate_retained_policy(input.data.policy)?;
            decided!(policy.consume_retained_policy(input.data.policy), Ok);
        }
        let _scope =
            FiberScope(ADMITTED_FIBERS.replace(inputs.map(|authority| authority.cloned())));
        evaluate()
    })
}

impl BezierAlgebraicSelectedFiberAuthority2 {
    /// Reuse only a charge for this very authority in an already qualified
    /// observation. Sharing identifies the receipt, never equality of roots.
    /// An unrelated selection and a fresh observation follow normal admission.
    pub(super) fn consume_policy(&self, policy: &CurveContext) -> Classification<()> {
        if self.data.policy.selects_approximate_512()
            && !policy.permits_approximate_512()
            && policy.retained_object_policy() == self.data.policy
            && ADMITTED_FIBERS.with_borrow(|inputs| {
                inputs
                    .iter()
                    .flatten()
                    .any(|input| triomphe::Arc::ptr_eq(&self.data, &input.data))
            })
        {
            return Classification::Decided(());
        }
        policy.consume_retained_policy(self.data.policy)
    }

    /// Share the incidence, retained base and construction policy among roots.
    /// A refused owner leaves no authority or reusable proof slots.
    pub(super) fn new(
        incidence: BivariatePolynomial,
        retained_parameter: BezierAlgebraicParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Self> {
        Self::from_retained_policy(
            incidence,
            retained_parameter,
            policy.retained_object_policy(),
        )
    }

    /// Start a fresh proof cache for an incidence equation with an already
    /// determined construction policy. Exact chart transport keeps the
    /// source policy across independent observations.
    fn from_retained_policy(
        incidence: BivariatePolynomial,
        retained_parameter: BezierAlgebraicParameter2,
        policy: CurveContext,
    ) -> CurveResult<Self> {
        let data = crate::storage::share(BezierAlgebraicSelectedFiberAuthorityData2 {
            incidence,
            retained_parameter,
            policy,
            retained_refinement_64: once_cell::sync::OnceCell::new(),
            incidence_has_parameter_diagonal: once_cell::sync::OnceCell::new(),
            root_refiner: Mutex::new(None),
        })?;
        crate::policy::check_curve_work()?;
        Ok(Self { data })
    }

    /// Decide whether substituting the base variable for the fiber variable
    /// annihilates every coefficient. One strictly nonzero coefficient refutes
    /// the identity. Only completed proofs are shared across roots and clones.
    /// Each root must separately prove its isolator selects the diagonal branch.
    /// A refused diagonal row leaves the proof slot empty and retryable.
    pub(super) fn parameter_diagonal_identity(&self) -> Classification<bool> {
        use crate::policy::classification_after_work;
        if hypersolve::work_budget::exhaustion().is_some() {
            return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
        }
        let result = self
            .data
            .incidence_has_parameter_diagonal
            .get_or_try_init(|| {
                let coefficients = bivariate_substitute_second_equal_first(&self.data.incidence)
                    .map_err(|_| UncertaintyReason::StorageUnavailable)?;
                match classification_after_work(polynomial_coefficients_are_identically_zero(
                    &coefficients,
                    &CurveContext::STRICT,
                )) {
                    Classification::Decided(identity) => Ok(identity),
                    Classification::Uncertain(reason) => Err(reason),
                }
            });
        classification_after_work(match result {
            Ok(identity) => Classification::Decided(*identity),
            Err(reason) => Classification::Uncertain(reason),
        })
    }

    /// Share a completed strict 64-step enclosure for requests up to that
    /// depth. Larger requests start from the original selection. A denied
    /// lookup cannot consume a warm slot. A failed refinement or reservation
    /// leaves the slot empty for the next caller.
    pub(super) fn retained_parameter_refined(
        &self,
        refinement_steps: usize,
    ) -> CurveResult<Classification<BezierParameter2>> {
        let refine = |steps| {
            BezierParameter2::Algebraic(self.data.retained_parameter.clone())
                .refined_isolating_interval(steps, &CurveContext::STRICT)
        };
        if refinement_steps > 64 {
            return refine(refinement_steps);
        }
        crate::policy::classify_result_with_work(|| {
            let cached = self.data.retained_refinement_64.get_or_try_init(|| {
                let refined = crate::storage::require_slots(refine(64)?)?;
                let value = crate::storage::share(refined)?;
                crate::policy::check_curve_work()?;
                Ok(value)
            });
            match cached {
                Ok(value) => Ok(Classification::Decided(value.as_ref().clone())),
                Err(CurveError::StorageUnavailable) => Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable,
                )),
                Err(CurveError::Blocked { reason }) => Ok(Classification::Uncertain(reason)),
                Err(error) => Err(error),
            }
        })
    }

    /// Attach an already isolated root without rechecking its equation.
    /// Reserve fresh alternate proof slots and a root record. If either
    /// allocation fails or work stops, drop both and retain the authority.
    pub(super) fn parameter(
        &self,
        root: IsolatedRootInterval,
    ) -> CurveResult<BezierAlgebraicSelectedFiberParameter2> {
        let representations =
            crate::storage::share(BezierSelectedFiberRepresentations2::default())?;
        let data = crate::storage::share(BezierAlgebraicSelectedFiberParameterData2 {
            authority: self.clone(),
            root,
            representations,
            affine_form: None,
        })?;
        crate::policy::check_curve_work()?;
        Ok(BezierAlgebraicSelectedFiberParameter2 { data })
    }

    /// Embed an exact value as the point root of u − value over the supplied base.
    /// A refused incidence grid prevents creation of the authority.
    pub(super) fn exact_parameter(
        retained_parameter: BezierAlgebraicParameter2,
        value: Real,
        policy: &CurveContext,
    ) -> CurveResult<BezierAlgebraicSelectedFiberParameter2> {
        Self::new(
            bivariate_outer_product(&[Real::one()], &[(-value.clone()), Real::one()])?,
            retained_parameter,
            policy,
        )?
        .parameter(IsolatedRootInterval {
            lower: value.clone(),
            upper: value.clone(),
            exact_root: Some(value),
            distinct_root_count: 1,
        })
    }

    /// Retains an ordinary exact scalar as a root of an equation over the selected
    /// base. Its isolator can select a root outside that base field.
    ///
    /// The univariate root relation is independent of `alpha`, but keeping it
    /// under the selected authority lets later point and tangent predicates
    /// evaluate the scalar together with the already-selected circle frame.
    /// A refused row leaves no cached selection on either path.
    pub(super) fn from_bezier_parameter(
        retained_parameter: BezierAlgebraicParameter2,
        parameter: BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<BezierAlgebraicSelectedFiberParameter2> {
        match parameter {
            BezierParameter2::Exact(value) => {
                Self::exact_parameter(retained_parameter, value, policy)
            }
            BezierParameter2::Algebraic(parameter) => {
                let root = IsolatedRootInterval {
                    lower: parameter.interval().start().clone(),
                    upper: parameter.interval().end().clone(),
                    exact_root: None,
                    distinct_root_count: 1,
                };
                let selected = Self::new(
                    bivariate_outer_product(&[Real::one()], parameter.polynomial().coefficients())?,
                    retained_parameter,
                    policy,
                )?
                .parameter(root)?;
                selected.retain_certified_parameter(BezierParameter2::Algebraic(parameter));
                Ok(selected)
            }
        }
    }
}

impl BezierAlgebraicSelectedFiberParameter2 {
    /// Borrow the retained affine construction when the caller supplied one.
    pub(crate) fn affine_form_source(&self) -> Option<&crate::CurvePointAffineForm2> {
        self.data.affine_form.as_deref()
    }

    /// Attach the canonical affine source, retaining the isolator and proof slots.
    /// Only a shared root needs a new record. Refusing either owner leaves
    /// other handles and their previous definitions unchanged.
    pub(crate) fn with_affine_form_identity(
        mut self,
        form: crate::CurvePointAffineForm2,
    ) -> CurveResult<Self> {
        let form =
            crate::storage::share(super::affine_form::canonical_affine_form_definition(form)?)?;
        if !self.data.is_unique() {
            self.data = crate::storage::share((*self.data).clone())?;
        }
        crate::policy::check_curve_work()?;
        triomphe::Arc::get_mut(&mut self.data)
            .expect("exclusive selected root")
            .affine_form = Some(form);
        Ok(self)
    }

    /// Selects one finite rational image in the same coefficient field.
    /// The local norm only enumerates candidates. Outward enclosures of this
    /// particular source select the unique image. A point enclosure still
    /// requires a checked root. A refused candidate or result list stops
    /// before publication. A pole on this source gives a division error.
    pub(crate) fn rational_image_in_retained_field(
        &self,
        numerator: &BivariatePolynomial,
        denominator: &BivariatePolynomial,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        self.validate_policy(policy)?;
        let strict = policy.strict_counterpart();
        policy.strict_predicate_pass(|| {
            match self.predicate_sign(denominator, &strict)? {
                Classification::Decided(RealSign::Positive | RealSign::Negative) => {}
                Classification::Decided(RealSign::Zero) => {
                    return Err(hyperreal::Problem::DivideByZero.into());
                }
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
            let retained = &self.data.authority.data.retained_parameter;
            let report = hypersolve::project_algebraic_fiber_rational_image_relation(
                &self.data.authority.data.incidence,
                CurveResultantParameter::First,
                numerator,
                denominator,
                &parameter_representation(retained, &strict)?,
                AlgebraicFiberPolynomialImageProjectionConfig {
                    max_fiber_degree: usize::MAX,
                    max_retained_degree: usize::MAX,
                    max_image_degree_bound: usize::MAX,
                },
                hypersolve::PredicatePolicy::STRICT,
            );
            if report.status == AlgebraicFiberPolynomialImageProjectionStatus::StorageUnavailable {
                return Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable,
                ));
            }
            if report.status == AlgebraicFiberPolynomialImageProjectionStatus::BudgetExhausted {
                return Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted,
                ));
            }
            if report.status == AlgebraicFiberPolynomialImageProjectionStatus::InvalidEvidence {
                return Err(CurveError::InvalidBezierAlgebraicParameter);
            }
            if report.certainty != PredicateCertainty::Exact {
                return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
            }
            if let Some(factor) = report.identically_zero_fiber_factor {
                match self.predicate_sign(&factor, &strict)? {
                    Classification::Decided(RealSign::Positive | RealSign::Negative) => {}
                    Classification::Decided(RealSign::Zero) => {
                        return Err(CurveError::InvalidBezierAlgebraicParameter);
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            let Some(incidence) = report.retained_relation else {
                return Ok(Classification::Uncertain(match report.status {
                    AlgebraicFiberPolynomialImageProjectionStatus::UnsupportedCoefficient
                    | AlgebraicFiberPolynomialImageProjectionStatus::DegreeLimitExceeded => {
                        UncertaintyReason::Unsupported
                    }
                    _ => UncertaintyReason::Predicate,
                }));
            };
            let mut steps = 0_usize;
            loop {
                let source = decided!(self.refined(steps, &strict)?, Ok);
                let base = decided!(
                    BezierParameter2::Algebraic(retained.clone())
                        .refined_isolating_interval(steps, &strict)?,
                    Ok
                );
                let base_bounds = real_interval_from_parameter(&base);
                let (lower, upper) = source.isolating_bounds();
                let fiber_bounds = RealInterval {
                    lower: lower.clone(),
                    upper: upper.clone(),
                };
                let enclose = |polynomial| {
                    RealInterval::evaluate_bivariate_power_basis(
                        polynomial,
                        &base_bounds,
                        &fiber_bounds,
                    )
                };
                let numerator_bounds = enclose(numerator);
                let denominator_bounds = enclose(denominator);
                let image_bounds = numerator_bounds
                    .zip(denominator_bounds)
                    .and_then(|(n, d)| n.divide(&d));
                if let Some(bounds) = image_bounds {
                    let roots = if bounds.lower == bounds.upper {
                        decided!(
                            crate::storage::singleton(IsolatedRootInterval {
                                lower: bounds.lower.clone(),
                                upper: bounds.upper,
                                exact_root: Some(bounds.lower),
                                distinct_root_count: 1,
                            }),
                            Ok
                        )
                    } else {
                        match selected_fiber_root_intervals_in_interval(
                            &incidence,
                            base,
                            &bounds.lower,
                            &bounds.upper,
                            &strict,
                        )? {
                            Classification::Decided(Some(roots)) => roots,
                            Classification::Decided(None) => {
                                return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
                            }
                            Classification::Uncertain(reason) => {
                                return Ok(Classification::Uncertain(reason));
                            }
                        }
                    };
                    if roots.len() == 1 {
                        // Check the singleton against the new equation as well.
                        // A serialized count or interval alone never suffices.
                        return Ok(Self::from_checked_roots(
                            incidence,
                            retained.clone(),
                            &roots,
                            &strict,
                        )?
                        .map(|mut roots| roots.pop().expect("one checked image")));
                    }
                    if roots.is_empty() {
                        return Err(CurveError::InvalidBezierAlgebraicParameter);
                    }
                }
                if hypersolve::work_budget::exhaustion().is_some() {
                    return Ok(Classification::Uncertain(
                        UncertaintyReason::BudgetExhausted,
                    ));
                }
                steps = steps
                    .checked_mul(2)
                    .and_then(|steps| steps.checked_add(1))
                    .ok_or_else(|| {
                        CurveError::Topology("selected-fiber image refinement overflow".into())
                    })?;
            }
        })
    }

    /// Replay each supplied isolator at zero refinement steps and share one
    /// defining equation and coefficient field among the admitted roots.
    /// Invalid input fails the batch. Reserve all result slots before
    /// replay. A refused list, unresolved proof or exhausted scope returns
    /// uncertainty without a prefix. The authority is shared by the batch.
    /// Each root has independent alternate proofs. Refusal of any of
    /// these owners also discards the entire batch.
    pub(crate) fn from_checked_roots(
        incidence: BivariatePolynomial,
        retained_parameter: BezierAlgebraicParameter2,
        roots: &[IsolatedRootInterval],
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<Self>>> {
        let root = parameter_representation(&retained_parameter, policy)?;
        let mut refiner = match hypersolve::AlgebraicFiberRootRefiner::try_new(
            &incidence,
            CurveResultantParameter::First,
            &root,
            policy.predicate_policy(),
        ) {
            Ok(refiner) => refiner,
            Err(report) => {
                if matches!(
                    report.status,
                    AlgebraicFiberRootIsolationStatus::InvalidEvidence
                        | AlgebraicFiberRootIsolationStatus::InvalidInterval
                        | AlgebraicFiberRootIsolationStatus::NoRoots
                        | AlgebraicFiberRootIsolationStatus::IdenticallyZeroFiber
                ) {
                    return Err(CurveError::InvalidBezierAlgebraicParameter);
                }
                return Ok(Classification::Uncertain(
                    if report.status == AlgebraicFiberRootIsolationStatus::StorageUnavailable {
                        UncertaintyReason::StorageUnavailable
                    } else if report.status == AlgebraicFiberRootIsolationStatus::BudgetExhausted {
                        UncertaintyReason::BudgetExhausted
                    } else {
                        UncertaintyReason::Predicate
                    },
                ));
            }
        };
        let authority = decided!(
            crate::policy::classify_resource_errors(
                BezierAlgebraicSelectedFiberAuthority2::new(incidence, retained_parameter, policy)
                    .map(Classification::Decided),
            )?,
            Ok
        );
        let mut parameters = decided!(crate::storage::workspace(roots.len()), Ok);
        for root in roots {
            let mut report = refiner.refine(root, 0);
            if matches!(
                report.status,
                AlgebraicFiberRootIsolationStatus::InvalidEvidence
                    | AlgebraicFiberRootIsolationStatus::InvalidInterval
                    | AlgebraicFiberRootIsolationStatus::NoRoots
                    | AlgebraicFiberRootIsolationStatus::IdenticallyZeroFiber
            ) {
                return Err(CurveError::InvalidBezierAlgebraicParameter);
            }
            if report.status != AlgebraicFiberRootIsolationStatus::Isolated
                || report.certainty != PredicateCertainty::Exact
            {
                return Ok(Classification::Uncertain(
                    if report.status == AlgebraicFiberRootIsolationStatus::StorageUnavailable {
                        UncertaintyReason::StorageUnavailable
                    } else if report.status == AlgebraicFiberRootIsolationStatus::BudgetExhausted {
                        UncertaintyReason::BudgetExhausted
                    } else {
                        UncertaintyReason::Predicate
                    },
                ));
            }
            let root = report
                .intervals
                .pop()
                .ok_or(CurveError::InvalidBezierAlgebraicParameter)?;
            parameters.push(decided!(
                crate::policy::classify_resource_errors(
                    authority.parameter(root).map(Classification::Decided),
                )?,
                Ok
            ));
        }
        Ok(crate::policy::decided_after_work(parameters))
    }

    /// Borrow the incidence in (base, fiber) order and the base selection it depends on.
    pub(crate) fn defining_fiber(&self) -> (&BivariatePolynomial, &BezierAlgebraicParameter2) {
        (
            &self.data.authority.data.incidence,
            &self.data.authority.data.retained_parameter,
        )
    }

    /// Check that the requested evaluation can consume the stored construction policy.
    pub(super) fn validate_policy(&self, policy: &CurveContext) -> CurveResult<()> {
        policy.validate_retained_policy(self.data.authority.data.policy)
    }

    /// Admit a result that depends on this selection. A reached work limit
    /// takes precedence over cached evidence and the selection's certainty.
    fn consume_selection(&self, policy: &CurveContext) -> Classification<()> {
        decided!(crate::policy::classification_after_work(
            Classification::Decided(())
        ));
        self.data.authority.consume_policy(policy)
    }

    /// Borrow the isolator and any exact point witness for this selected fiber root.
    pub(crate) fn root(&self) -> &IsolatedRootInterval {
        &self.data.root
    }

    /// Retains an alternate scalar representation after a strict equality
    /// proof. The defining fiber and singleton remain the primary authority.
    pub(super) fn retain_certified_parameter(&self, parameter: BezierParameter2) {
        let _ = self.data.representations.bezier.set(parameter);
    }

    /// Whether this fiber is defined over exactly `parameter`, so a predicate
    /// in (that parameter, this root) signs in this fiber's own field.
    pub(super) fn retains_parameter(&self, parameter: &BezierAlgebraicParameter2) -> bool {
        self.data.authority.data.retained_parameter == *parameter
    }

    /// Returns the represented scalar when exact fiber isolation recovered one.
    pub(crate) fn represented_value(&self) -> Option<&Real> {
        self.data.root.exact_root.as_ref()
    }

    /// Reuses an already proved native representation without projecting the
    /// fiber. Bounded consumers may import this evidence even when constructing
    /// a new global parameter would exceed their budget.
    pub(super) fn retained_bezier_parameter(&self) -> Option<BezierParameter2> {
        self.data.representations.bezier.get().cloned().or_else(|| {
            self.represented_value()
                .cloned()
                .map(BezierParameter2::Exact)
        })
    }

    /// Imports a linear or quadratic fiber root into a projective representation
    /// over the retained base, adjoining a square root when necessary.
    /// The original certified singleton selects the branch.
    /// Neither the base root nor this scalar needs an independent global image.
    /// Successful imports are shared across clones and interval refinements.
    /// No unique usable root leaves the cache cold. Work and storage
    /// refusals are errors and permit a fresh attempt. The analytic
    /// point caller admits the source selection before this strict
    /// field import. A denied lookup cannot return a cached field.
    pub(super) fn recursive_projective_parameter(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Option<BezierRecursiveProjectiveParameter2>> {
        self.validate_policy(policy)?;
        crate::policy::check_curve_work()?;
        if let Some(parameter) = self.data.representations.projective.get() {
            return Ok(Some(parameter.clone()));
        }
        if self.represented_value().is_some() || self.data.representations.bezier.get().is_some() {
            return Ok(None);
        }
        let incidence = &self.data.authority.data.incidence;
        let degree = incidence
            .coefficients
            .iter()
            .filter_map(|row| {
                row.iter()
                    .rposition(|coefficient| coefficient.zero_status() != ZeroKnowledge::Zero)
            })
            .max()
            .unwrap_or(0);
        if !(1..=2).contains(&degree) {
            return Ok(None);
        }
        // A geometric decline leaves global projection available. A resource
        // refusal must reach the caller without installing a cache entry.
        use crate::storage::{require_slots, singleton, workspace};
        let attempt = policy.bounded_exact_predicate_pass(|| -> CurveResult<Option<_>> {
            let source = certified_parameter_representation(
                &self.data.authority.data.retained_parameter,
                policy,
            )?;
            let sources = require_slots(singleton(source))?;
            let Some(field) = require_slots(recursive_rational_base(sources))? else {
                return Ok(None);
            };
            let RecursiveQuadraticField::Base(base) = &field else {
                unreachable!("a selected fiber begins at its retained base");
            };
            let mut coefficients = require_slots(workspace(degree + 1))?;
            let mut column = require_slots(workspace(incidence.coefficients.len()))?;
            for power in 0..=degree {
                column.clear();
                column.extend(
                    incidence
                        .coefficients
                        .iter()
                        .map(|row| row.get(power).cloned().unwrap_or_else(Real::zero)),
                );
                // Positive fiber degree guarantees a nonempty column.
                // Rank one with axis zero is valid, so only the extent
                // or coefficient allocation can fail here.
                let tensor = DenseTensorPolynomial::from_axis_polynomial(1, 0, &column)
                    .ok_or(CurveError::StorageUnavailable)?;
                let Some(value) = crate::storage::require_slots(optional_recursive_image(
                    recursive_quadratic_rational_value(base, tensor),
                ))?
                else {
                    return Ok(None);
                };
                coefficients.push(value);
            }
            let Some(roots) = recursive_quadratic_polynomial_projective_roots(
                &field,
                &coefficients,
                None,
                policy,
            )?
            else {
                return Ok(None);
            };
            let mut selected = None;
            for root in roots {
                let lower = root.order_to_real(&self.data.root.lower, policy)?;
                let upper = root.order_to_real(&self.data.root.upper, policy)?;
                let (Some(lower), Some(upper)) = (
                    require_slots(crate::policy::optional_predicate(lower))?,
                    require_slots(crate::policy::optional_predicate(upper))?,
                ) else {
                    return Ok(None);
                };
                if lower != std::cmp::Ordering::Less && upper != std::cmp::Ordering::Greater {
                    if selected.is_some() {
                        return Ok(None);
                    }
                    selected = Some(root);
                }
            }
            let Some(selected) = selected else {
                return Ok(None);
            };
            require_slots(crate::policy::optional_coordinate_proof(
                BezierRecursiveProjectiveParameter2::new_with_certified_bounds(
                    selected,
                    Some((self.data.root.lower.clone(), self.data.root.upper.clone())),
                    policy,
                ),
            ))
        });
        let outcome = attempt
            .map(Classification::Decided)
            .unwrap_or_else(crate::policy::projection_failure);
        let Some(parameter) = require_slots(crate::policy::optional_specialization(outcome))?
        else {
            return Ok(None);
        };
        crate::policy::check_curve_work()?;
        let _ = self.data.representations.projective.set(parameter);
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "selected-fiber-parameter",
            "retained-projective-root",
        );
        Ok(self.data.representations.projective.get().cloned())
    }

    /// Materializes a rational function of this selected scalar when its
    /// exact fiber residue belongs to the retained base field.
    ///
    /// If `u` is selected by `F(alpha, u) = 0`, Hypersolve first reduces the
    /// numerator and denominator in `Q(alpha)[u] / (F)`. A fiber-independent
    /// residue is then represented directly as a rational image of `alpha`,
    /// avoiding both the global projection of `u` and subsequent degree
    /// multiplication by the source expression.
    ///
    /// The caller must prove the denominator nonzero at the selection.
    /// Transfer each reduced row to an axis of shape `[length, 1]`.
    /// An ordinary decline permits projection. Refused shape storage,
    /// quotient storage or work stops the attempt before that fallback.
    /// An already exhausted scope returns uncertainty before copying the
    /// retained selection. Failure to lift the input coefficients stops the
    /// strict pass with a curve storage error before solver reduction.
    pub(super) fn represented_retained_field_rational_value(
        &self,
        numerator: &[Real],
        denominator: &[Real],
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<AlgebraicRootRepresentation>>> {
        self.validate_policy(policy)?;
        decided!(crate::policy::decided_after_work(()), Ok);
        let retained_root = policy.strict_predicate_pass(|| {
            parameter_representation(&self.data.authority.data.retained_parameter, policy)
        })?;
        let report = policy.strict_predicate_pass(|| -> CurveResult<_> {
            Ok(reduce_bivariate_rational_function_at_algebraic_parameter(
                &self.data.authority.data.incidence,
                &bivariate_outer_product(&[Real::one()], numerator)?,
                &bivariate_outer_product(&[Real::one()], denominator)?,
                CurveResultantParameter::First,
                &retained_root,
                policy.predicate_policy(),
            ))
        })?;
        if report.status == AlgebraicFiberRationalReductionStatus::StorageUnavailable {
            return Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable,
            ));
        }
        if report.status == AlgebraicFiberRationalReductionStatus::BudgetExhausted {
            return Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
        }
        if report.certainty == PredicateCertainty::Approximate
            || report.status != AlgebraicFiberRationalReductionStatus::ReducedToRetainedField
        {
            return Ok(Classification::Decided(None));
        }
        let tensor = |coefficients: Vec<Real>| {
            let dimensions = decided!(crate::storage::copy(&[coefficients.len(), 1]));
            Classification::Decided(DenseTensorPolynomial::try_new(dimensions, coefficients))
        };
        let (Some(numerator), Some(denominator)) = (
            decided!(tensor(report.numerator_coefficients), Ok),
            decided!(tensor(report.denominator_coefficients), Ok),
        ) else {
            return Ok(Classification::Decided(None));
        };
        Ok(crate::policy::optional_predicate(represented_tensor_ratio(
            &numerator,
            &denominator,
            std::slice::from_ref(&retained_root),
        )))
    }

    /// Projects one final polynomial image of the selected scalar without
    /// first constructing the degree-multiplied global scalar itself.
    ///
    /// `relation(u, z) = 0` may contain a squared radical branch; the caller
    /// must isolate `z` from bounds that retain the authored branch. This
    /// method supplies only exact construction evidence and deliberately
    /// treats degree-limited or approximate outcomes as a declined fast path.
    /// A factor removed during saturation must be strictly nonzero at
    /// this selection. A zero or unresolved sign declines the eliminant.
    /// Refused sign storage or exhausted work stops before any fallback.
    pub(super) fn represented_polynomial_image_eliminant(
        &self,
        relation: &BivariatePolynomial,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<(Vec<Real>, AlgebraicRootRepresentation)>>> {
        self.validate_policy(policy)?;
        let retained_root = policy.strict_predicate_pass(|| {
            parameter_representation(&self.data.authority.data.retained_parameter, policy)
        })?;
        let report = policy.strict_predicate_pass(|| {
            project_algebraic_fiber_polynomial_image(
                &self.data.authority.data.incidence,
                CurveResultantParameter::First,
                relation,
                CurveResultantParameter::Second,
                &retained_root,
                AlgebraicFiberPolynomialImageProjectionConfig {
                    max_fiber_degree: MAX_SELECTED_FIBER_POLYNOMIAL_IMAGE_FIBER_DEGREE,
                    max_retained_degree: MAX_SELECTED_FIBER_POLYNOMIAL_IMAGE_RETAINED_DEGREE,
                    max_image_degree_bound: MAX_SELECTED_FIBER_POLYNOMIAL_IMAGE_DEGREE,
                },
                policy.predicate_policy(),
            )
        });
        if report.status == AlgebraicFiberPolynomialImageProjectionStatus::StorageUnavailable {
            return Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable,
            ));
        }
        if report.status == AlgebraicFiberPolynomialImageProjectionStatus::BudgetExhausted {
            return Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
        }
        if report.certainty == PredicateCertainty::Approximate {
            return Ok(Classification::Decided(None));
        }
        if let Some(factor) = &report.identically_zero_fiber_factor {
            let sign = self.predicate_sign(factor, &policy.strict_counterpart())?;
            if !matches!(
                decided!(crate::policy::optional_predicate(sign), Ok),
                Some(RealSign::Positive | RealSign::Negative)
            ) {
                return Ok(Classification::Decided(None));
            }
        }
        match report.status {
            AlgebraicFiberPolynomialImageProjectionStatus::Constructed
                if report.coefficients.len() > 1 =>
            {
                Ok(Classification::Decided(Some((
                    report.coefficients,
                    retained_root,
                ))))
            }
            AlgebraicFiberPolynomialImageProjectionStatus::StorageUnavailable => Ok(
                Classification::Uncertain(UncertaintyReason::StorageUnavailable),
            ),
            AlgebraicFiberPolynomialImageProjectionStatus::BudgetExhausted => Ok(
                Classification::Uncertain(UncertaintyReason::BudgetExhausted),
            ),
            AlgebraicFiberPolynomialImageProjectionStatus::InvalidEvidence => {
                Err(CurveError::InvalidBezierAlgebraicParameter)
            }
            AlgebraicFiberPolynomialImageProjectionStatus::Constructed
            | AlgebraicFiberPolynomialImageProjectionStatus::IdenticallyZeroFiber
            | AlgebraicFiberPolynomialImageProjectionStatus::ConstantNonzeroFiber
            | AlgebraicFiberPolynomialImageProjectionStatus::IdenticallyZeroImageRelation
            | AlgebraicFiberPolynomialImageProjectionStatus::UnsupportedCoefficient
            | AlgebraicFiberPolynomialImageProjectionStatus::DegreeLimitExceeded
            | AlgebraicFiberPolynomialImageProjectionStatus::Undecided => {
                Ok(Classification::Decided(None))
            }
        }
    }

    /// Retains one polynomial image as another exact fiber over the same
    /// selected base root.
    ///
    /// The local norm eliminates the fiber coordinate. For small degree products
    /// the solver also attempts a global eliminant to schedule candidate roots.
    /// The retained relation can survive an undecided global projection. Callers
    /// must replay the authored equation at the selected source in either case.
    pub(super) fn retained_polynomial_image_relation(
        &self,
        relation: &BivariatePolynomial,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<BezierSelectedPolynomialImage2>>> {
        self.validate_policy(policy)?;
        let retained_root = policy.strict_predicate_pass(|| {
            parameter_representation(&self.data.authority.data.retained_parameter, policy)
        })?;
        let fiber_degree = self
            .data
            .authority
            .data
            .incidence
            .coefficients
            .iter()
            .map(Vec::len)
            .max()
            .unwrap_or_default()
            .saturating_sub(1);
        let image_degree = relation
            .coefficients
            .iter()
            .map(Vec::len)
            .max()
            .unwrap_or_default()
            .saturating_sub(1);
        let local_image_degree = fiber_degree.checked_mul(image_degree);
        let global_image_degree = local_image_degree.and_then(|degree| {
            degree.checked_mul(
                self.data
                    .authority
                    .data
                    .retained_parameter
                    .polynomial()
                    .degree(),
            )
        });
        let construct_global_schedule = global_image_degree
            .is_some_and(|degree| degree <= MAX_SELECTED_FIBER_GLOBAL_IMAGE_SCHEDULE_DEGREE);
        let project = |config| {
            policy.strict_predicate_pass(|| {
                if construct_global_schedule {
                    project_algebraic_fiber_polynomial_image(
                        &self.data.authority.data.incidence,
                        CurveResultantParameter::First,
                        relation,
                        CurveResultantParameter::Second,
                        &retained_root,
                        config,
                        hypersolve::PredicatePolicy::STRICT,
                    )
                } else {
                    project_algebraic_fiber_polynomial_image_relation(
                        &self.data.authority.data.incidence,
                        CurveResultantParameter::First,
                        relation,
                        CurveResultantParameter::Second,
                        &retained_root,
                        config,
                        hypersolve::PredicatePolicy::STRICT,
                    )
                }
            })
        };
        let mut report = project(AlgebraicFiberPolynomialImageProjectionConfig {
            max_fiber_degree: MAX_SELECTED_FIBER_POLYNOMIAL_IMAGE_FIBER_DEGREE,
            max_retained_degree: MAX_SELECTED_FIBER_POLYNOMIAL_IMAGE_RETAINED_DEGREE,
            max_image_degree_bound: MAX_SELECTED_FIBER_POLYNOMIAL_IMAGE_DEGREE,
        });
        if report.status == AlgebraicFiberPolynomialImageProjectionStatus::DegreeLimitExceeded {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "selected-fiber-polynomial-image-relation",
                "unbounded-cold-continuation",
            );
            report = project(AlgebraicFiberPolynomialImageProjectionConfig {
                max_fiber_degree: usize::MAX,
                max_retained_degree: usize::MAX,
                max_image_degree_bound: usize::MAX,
            });
        }
        if report.certainty == PredicateCertainty::Approximate {
            return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
        }
        match report.status {
            AlgebraicFiberPolynomialImageProjectionStatus::StorageUnavailable => Ok(
                Classification::Uncertain(UncertaintyReason::StorageUnavailable),
            ),
            AlgebraicFiberPolynomialImageProjectionStatus::BudgetExhausted => Ok(
                Classification::Uncertain(UncertaintyReason::BudgetExhausted),
            ),
            AlgebraicFiberPolynomialImageProjectionStatus::Constructed => {
                // A degree-zero global norm is a certified nonzero constant:
                // it has no roots to schedule.  Let the retained relation
                // take the ordinary local-isolation path instead of trying to
                // construct a root polynomial from that constant.
                let schedule = (report.coefficients.len() > 1).then_some(report.coefficients);
                Ok(Classification::Decided(Some(
                    BezierSelectedPolynomialImage2 {
                        relation: report.retained_relation,
                        global_schedule: schedule,
                        identically_zero_source_factor: report.identically_zero_fiber_factor,
                        identically_zero_image_relation: false,
                    },
                )))
            }
            AlgebraicFiberPolynomialImageProjectionStatus::InvalidEvidence => {
                Err(CurveError::InvalidBezierAlgebraicParameter)
            }
            AlgebraicFiberPolynomialImageProjectionStatus::IdenticallyZeroImageRelation => Ok(
                Classification::Decided(Some(BezierSelectedPolynomialImage2 {
                    relation: None,
                    global_schedule: None,
                    identically_zero_source_factor: report.identically_zero_fiber_factor,
                    identically_zero_image_relation: true,
                })),
            ),
            AlgebraicFiberPolynomialImageProjectionStatus::IdenticallyZeroFiber
            | AlgebraicFiberPolynomialImageProjectionStatus::ConstantNonzeroFiber => {
                Ok(Classification::Decided(None))
            }
            AlgebraicFiberPolynomialImageProjectionStatus::UnsupportedCoefficient
            | AlgebraicFiberPolynomialImageProjectionStatus::DegreeLimitExceeded => {
                Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
            }
            AlgebraicFiberPolynomialImageProjectionStatus::Undecided => {
                Ok(report.retained_relation.map_or_else(
                    || Classification::Uncertain(UncertaintyReason::Predicate),
                    |relation| {
                        Classification::Decided(Some(BezierSelectedPolynomialImage2 {
                            relation: Some(relation),
                            global_schedule: None,
                            identically_zero_source_factor: report.identically_zero_fiber_factor,
                            identically_zero_image_relation: false,
                        }))
                    },
                ))
            }
        }
    }

    /// Promotes this compact local scalar only when an exact construction
    /// requires an ordinary Bezier parameter.
    ///
    /// Boolean splitting and traversal deliberately keep the selected-fiber
    /// representation: it avoids the degree-multiplied projection polynomial.
    /// A true carrier switch can, however, need the scalar as the center or
    /// endpoint of another exact carrier. In that case the existing complete
    /// resultant/quotient projection enumerates the ordinary algebraic roots
    /// and this local authority selects the one identical root. No isolating
    /// midpoint or APPROXIMATE_512 value becomes construction evidence.
    pub(crate) fn promoted_bezier_parameter(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierParameter2>> {
        self.project_bezier_parameter(
            MAX_PARALLEL_INTERSECTION_RESULTANT_DEGREE,
            MAX_SELECTED_FIBER_QUOTIENT_DEGREE,
            policy,
        )
    }

    /// Completes exact scalar promotion after the bounded hot schedule declines.
    /// The cold continuation removes degree limits while retaining the original
    /// selected fiber and its finite isolator. No compact chart is constructed.
    /// Work and storage failures stop promotion before the cold continuation.
    pub(crate) fn promoted_bezier_parameter_complete(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierParameter2>> {
        match self.promoted_bezier_parameter(policy)? {
            decided @ Classification::Decided(_) => return Ok(decided),
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                return Ok(Classification::Uncertain(reason));
            }
            Classification::Uncertain(_) => {}
        }
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "selected-scalar-promotion",
            "complete-projection",
        );
        self.project_bezier_parameter(
            usize::MAX,
            self.data
                .authority
                .data
                .retained_parameter
                .polynomial()
                .degree()
                .max(MAX_SELECTED_FIBER_QUOTIENT_DEGREE),
            policy,
        )
    }

    /// Admit the source policy and check work before reusing a native
    /// representation. Otherwise charge one promotion and project into
    /// the current isolator under the supplied degree limits. Select
    /// the image by strict comparison against the original root.
    pub(super) fn project_bezier_parameter(
        &self,
        max_resultant_degree: usize,
        max_quotient_degree: usize,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierParameter2>> {
        self.validate_policy(policy)?;
        decided!(self.consume_selection(policy), Ok);
        if let Some(parameter) = self.retained_bezier_parameter() {
            return Ok(crate::policy::decided_after_work(parameter));
        }
        if hypersolve::work_budget::consume(
            hypersolve::work_budget::WorkKind::AlgebraicPromotion,
            1,
        )
        .is_err()
        {
            return Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
        }
        let range = CurveParameterRange2::new_validated(
            CurveParameter2::from(BezierParameter2::Exact(self.data.root.lower.clone())),
            CurveParameter2::from(BezierParameter2::Exact(self.data.root.upper.clone())),
        );
        let retained = &self.data.authority.data.retained_parameter;
        let represented = decided!(
            crate::policy::optional_specialization(
                retained.represented_exact_point_with_policy(policy)?
            ),
            Ok
        );
        let projection = policy.strict_predicate_pass(|| match represented {
            Some(value) => selected_parameter_fiber_parameters(
                &self.data.authority.data.incidence,
                &BezierParameter2::Exact(value),
                max_resultant_degree,
                max_quotient_degree,
                &range,
                policy,
            ),
            None => algebraic_selected_fiber_parameters_with_resultant_limit(
                &self.data.authority.data.incidence,
                retained,
                max_resultant_degree,
                max_quotient_degree,
                &range,
                policy,
            ),
        })?;
        let candidates = match projection {
            Classification::Decided(BezierAlgebraicFiberProjection2::Parameters(candidates)) => {
                candidates
            }
            Classification::Decided(_) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
        self.select_promoted_bezier_parameter(candidates, policy)
    }

    /// Compare projected candidates with the selected root. Two proved matches are
    /// a topology error. Stop on the first resource failure, even if
    /// another candidate matches. With no match, propagate the last
    /// geometric uncertainty or report a boundary. Admit this selection
    /// before suppressing approximate comparisons. A denied scan cannot
    /// report a boundary even when the candidate list is empty.
    pub(super) fn select_promoted_bezier_parameter(
        &self,
        candidates: Vec<BezierParameter2>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierParameter2>> {
        strict_fiber_comparison(Some(self), None, policy, || {
            let mut selected = None;
            let mut uncertainty = None;
            for candidate in candidates {
                match self.cmp_bezier_parameter(&candidate, policy)? {
                    Classification::Decided(std::cmp::Ordering::Equal) => {
                        if selected.is_some() {
                            return Err(CurveError::Topology(
                                "one selected-fiber scalar matched multiple projected roots".into(),
                            ));
                        }
                        selected = Some(candidate);
                    }
                    Classification::Decided(
                        std::cmp::Ordering::Less | std::cmp::Ordering::Greater,
                    ) => {}
                    Classification::Uncertain(reason) if reason.is_resource_failure() => {
                        return Ok(Classification::Uncertain(reason));
                    }
                    Classification::Uncertain(reason) => uncertainty = Some(reason),
                }
            }
            Ok(match selected {
                Some(parameter) => Classification::Decided(parameter),
                None => {
                    Classification::Uncertain(uncertainty.unwrap_or(UncertaintyReason::Boundary))
                }
            })
        })
    }

    /// Transport the selection by the decreasing affine map `u ↦ 1 − u`, reversing its bounds.
    /// A refused inverse chart returns a storage error before reversal.
    pub(crate) fn unit_complement(&self) -> CurveResult<Self> {
        crate::storage::require_slots(self.affine_chart(&Real::from(-1_i8), &Real::one())?)
    }

    /// Applies `scale * parameter + offset` without constructing the selected
    /// scalar's global resultant.
    ///
    /// If `u` is selected by `F(alpha, u) = 0` and `v = scale*u + offset`,
    /// the returned authority selects `v` through
    /// `F(alpha, (v-offset)/scale) = 0`.  The represented affine coefficients
    /// and transformed isolator are exact construction evidence; an
    /// `APPROXIMATE_512` terminal equality decision is never used to choose
    /// this chart. Failure to reserve the inverse relation blocks the image.
    pub(crate) fn affine_image_unbounded(
        &self,
        scale: &Real,
        offset: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        self.validate_policy(policy)?;
        decided!(self.consume_selection(policy), Ok);
        self.affine_chart(scale, offset)
            .map(crate::policy::classification_after_work)
    }

    /// Transport the defining relation, isolator and construction policy together.
    /// Translation and unit complement have known nonzero scales and need no
    /// new decision about the selected coordinate. A refused inverse chart
    /// leaves the original authority intact and returns storage uncertainty.
    fn affine_chart(&self, scale: &Real, offset: &Real) -> CurveResult<Classification<Self>> {
        let scale_sign = match real_sign(scale, &CurveContext::STRICT) {
            Some(sign @ (RealSign::Positive | RealSign::Negative)) => sign,
            Some(RealSign::Zero) => return Err(CurveError::InvalidBezierRange),
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        };
        if scale == &Real::one() && offset.zero_status() == ZeroKnowledge::Zero {
            return Ok(Classification::Decided(self.clone()));
        }
        let inverse_scale = (Real::one() / scale)?;
        let inverse_offset = ((-offset.clone()) / scale)?;
        let authority = BezierAlgebraicSelectedFiberAuthority2::from_retained_policy(
            decided!(
                coefficient_storage(self.data.authority.data.incidence.substitute_affine(
                    &Real::one(),
                    &Real::zero(),
                    &inverse_scale,
                    &inverse_offset,
                )),
                Ok
            ),
            self.data.authority.data.retained_parameter.clone(),
            self.data.authority.data.policy,
        )?;
        let first = scale * &self.data.root.lower + offset;
        let second = scale * &self.data.root.upper + offset;
        let (lower, upper) = match scale_sign {
            RealSign::Positive => (first, second),
            RealSign::Negative => (second, first),
            RealSign::Zero => unreachable!(),
        };
        let result = authority.parameter(IsolatedRootInterval {
            lower,
            upper,
            exact_root: self
                .data
                .root
                .exact_root
                .as_ref()
                .map(|root| scale * root + offset),
            distinct_root_count: self.data.root.distinct_root_count,
        })?;
        Ok(Classification::Decided(match self.affine_form_source() {
            Some(form) => {
                let [a, b, c] = form.coefficients();
                result.with_affine_form_identity(form.source().affine_form(
                    scale * a,
                    scale * b,
                    scale * c + offset,
                ))?
            }
            None => result,
        }))
    }

    /// Applies `(n0 + n1*u) / (d0 + d1*u)` without constructing the selected
    /// scalar's global resultant.
    ///
    /// The forward denominator and constant derivative sign are certified
    /// under a strict predicate pass.  The local incidence is composed with
    /// the exact inverse chart and its denominator is cleared symbolically;
    /// refined isolating endpoints provide an outward interval only, never a
    /// representative construction value. Refused inverse chart rows
    /// block the new parameter before its authority is published.
    pub(crate) fn projective_image_unbounded(
        &self,
        numerator: &[Real; 2],
        denominator: &[Real; 2],
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        self.validate_policy(policy)?;
        decided!(self.consume_selection(policy), Ok);
        let result = policy.strict_predicate_pass(|| {
            let derivative = &numerator[1] * &denominator[0] - &numerator[0] * &denominator[1];
            let derivative_sign = match real_sign(&derivative, &CurveContext::STRICT) {
                Some(sign @ (RealSign::Positive | RealSign::Negative)) => sign,
                Some(RealSign::Zero) => return Err(CurveError::InvalidBezierRange),
                None => {
                    return Ok(Classification::Uncertain(UncertaintyReason::RealSign));
                }
            };
            let denominator_predicate =
                bivariate_outer_product(&[Real::one()], denominator.as_slice())?;
            match crate::policy::classification_after_work(sign_at_admitted_fiber_root(
                &self.data.authority,
                &denominator_predicate,
                self.root(),
                policy,
            )?) {
                Classification::Decided(RealSign::Positive | RealSign::Negative) => {}
                Classification::Decided(RealSign::Zero) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }

            let mut refinement_steps = 0_usize;
            let (refined, first, second) = loop {
                let refined = decided!(
                    algebraic_selected_fiber_root_interval_refined(
                        &self.data.authority,
                        self.root(),
                        refinement_steps,
                        policy
                    )?,
                    Ok
                );
                let map = |source: &Real| -> CurveResult<Option<(RealSign, Real)>> {
                    let mapped_denominator = &denominator[0] + &denominator[1] * source;
                    let Some(sign @ (RealSign::Positive | RealSign::Negative)) =
                        real_sign(&mapped_denominator, &CurveContext::STRICT)
                    else {
                        return Ok(None);
                    };
                    Ok(Some((
                        sign,
                        ((&numerator[0] + &numerator[1] * source) / mapped_denominator)?,
                    )))
                };
                if let (Some((first_sign, first)), Some((second_sign, second))) =
                    (map(&refined.lower)?, map(&refined.upper)?)
                    && first_sign == second_sign
                {
                    break (refined, first, second);
                }
                refinement_steps = refinement_steps
                    .checked_mul(2)
                    .and_then(|steps| steps.checked_add(1))
                    .ok_or_else(|| {
                        CurveError::Topology("selected-fiber projective refinement overflow".into())
                    })?;
            };
            let (lower, upper) = match derivative_sign {
                RealSign::Positive => (first, second),
                RealSign::Negative => (second, first),
                RealSign::Zero => unreachable!(),
            };
            let exact_root = refined
                .exact_root
                .as_ref()
                .map(|source| {
                    let mapped_denominator = &denominator[0] + &denominator[1] * source;
                    (&numerator[0] + &numerator[1] * source) / mapped_denominator
                })
                .transpose()?;
            let inverse_numerator = [numerator[0].clone(), -denominator[0].clone()];
            let inverse_denominator = [-numerator[1].clone(), denominator[1].clone()];
            let authority = BezierAlgebraicSelectedFiberAuthority2::from_retained_policy(
                decided!(
                    coefficient_storage(
                        self.data
                            .authority
                            .data
                            .incidence
                            .substitute_projective_axis(
                                CurveResultantParameter::Second,
                                &inverse_numerator,
                                &inverse_denominator,
                            )
                    ),
                    Ok
                ),
                self.data.authority.data.retained_parameter.clone(),
                self.data.authority.data.policy,
            )?;
            Ok(Classification::Decided(authority.parameter(
                IsolatedRootInterval {
                    lower,
                    upper,
                    exact_root,
                    distinct_root_count: refined.distinct_root_count,
                },
            )?))
        })?;
        Ok(crate::policy::classification_after_work(result))
    }

    /// Translates this exact local scalar without constructing its global
    /// resultant. If `u` is selected by `F(alpha, u) = 0`, the returned scalar
    /// `v = u + offset` is selected by `F(alpha, v - offset) = 0`.
    /// A refused coefficient table or row withholds the translated selector.
    pub(super) fn translated(&self, offset: &Real) -> CurveResult<Self> {
        crate::storage::require_slots(self.affine_chart(&Real::one(), offset)?)
    }

    /// Refine the singleton over the retained base. The new parameter shares its
    /// authority, alternate representations and affine identity with the input.
    /// If the new record cannot be allocated, report storage uncertainty
    /// without changing the original isolator.
    pub(crate) fn refined(
        &self,
        refinement_steps: usize,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        self.validate_policy(policy)?;
        decided!(self.consume_selection(policy), Ok);
        let root = decided!(
            algebraic_selected_fiber_root_interval_refined(
                &self.data.authority,
                &self.data.root,
                refinement_steps,
                policy,
            )?,
            Ok
        );
        let data = crate::storage::share(BezierAlgebraicSelectedFiberParameterData2 {
            authority: self.data.authority.clone(),
            root,
            representations: self.data.representations.clone(),
            affine_form: self.data.affine_form.clone(),
        });
        crate::policy::classify_resource_errors(
            data.map(|data| crate::policy::decided_after_work(Self { data })),
        )
    }

    /// Borrow the current lower and upper fiber-coordinate bounds, including a possible singleton.
    pub(crate) fn isolating_bounds(&self) -> (&Real, &Real) {
        (&self.data.root.lower, &self.data.root.upper)
    }

    /// Sign a bivariate predicate at the retained base and this particular fiber root
    /// under a compatible policy, preserving the local solver’s uncertainty.
    pub(crate) fn predicate_sign(
        &self,
        predicate: &BivariatePolynomial,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        self.validate_policy(policy)?;
        algebraic_selected_fiber_root_predicate_sign(
            &self.data.authority,
            predicate,
            &self.data.root,
            policy,
        )
    }

    /// Sign `A + B/sqrt(S)` at this selection for the supplied positive squared speed `S`.
    /// Opposite signs require comparing `A²*S` with `B²` on the selected branch.
    pub(super) fn radical_sum_sign(
        &self,
        expression: &BezierAlgebraicCuspTwoTermExpression2,
        speed_squared: &BivariatePolynomial,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        self.validate_policy(policy)?;
        algebraic_selected_fiber_root_radical_sum_sign(
            &self.data.authority,
            expression,
            speed_squared,
            &self.data.root,
            policy,
        )
    }

    /// Sign `A + B*sqrt(R)` for the supplied positive radicand, using coefficient
    /// signs before comparing squared magnitudes at this selection.
    pub(super) fn square_root_sum_sign(
        &self,
        expression: &BezierAlgebraicCuspTwoTermExpression2,
        radicand: &BivariatePolynomial,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        self.validate_policy(policy)?;
        algebraic_selected_fiber_root_square_root_sum_sign(
            &self.data.authority,
            expression,
            radicand,
            &self.data.root,
            policy,
        )
    }

    /// Sign a sum involving the two positive speeds and their product. The local
    /// predicates retain both principal roots when comparing opposite-sign terms.
    pub(super) fn two_normal_sum_sign(
        &self,
        expression: &BezierParallelTwoNormalExpression2,
        center_speed_squared: &BivariatePolynomial,
        candidate_speed_squared: &BivariatePolynomial,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        self.validate_policy(policy)?;
        algebraic_selected_fiber_root_two_normal_sum_sign(
            &self.data.authority,
            expression,
            center_speed_squared,
            candidate_speed_squared,
            &self.data.root,
            policy,
        )
    }

    /// Compare with a represented scalar, using disjoint bounds or known identities
    /// before asking for the sign of the fiber coordinate minus that scalar.
    pub(crate) fn order_to_real(
        &self,
        value: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<std::cmp::Ordering>> {
        self.validate_policy(policy)?;
        decided!(self.consume_selection(policy), Ok);
        let strict = CurveContext::STRICT;
        if compare_reals(&self.data.root.upper, value, &strict) == Some(std::cmp::Ordering::Less) {
            return Ok(Classification::Decided(std::cmp::Ordering::Less));
        }
        if compare_reals(value, &self.data.root.lower, &strict) == Some(std::cmp::Ordering::Less) {
            return Ok(Classification::Decided(std::cmp::Ordering::Greater));
        }
        if self.data.root.exact_root.as_ref() == Some(value) {
            return Ok(Classification::Decided(std::cmp::Ordering::Equal));
        }
        if let Some(order) = decided!(
            self.order_positive_rational_tower_branch(value, policy)?,
            Ok
        ) {
            return Ok(Classification::Decided(order));
        }
        let predicate = bivariate_outer_product(&[Real::one()], &[(-value.clone()), Real::one()])?;
        Ok(self
            .predicate_sign(&predicate, policy)?
            .map(|sign| match sign {
                RealSign::Negative => std::cmp::Ordering::Less,
                RealSign::Zero => std::cmp::Ordering::Equal,
                RealSign::Positive => std::cmp::Ordering::Greater,
            }))
    }

    /// Compare by a rational annihilator and the strict branch test u > shift.
    /// An unrecognized tower or inconclusive geometric test permits the general
    /// comparison to proceed. A work or storage refusal terminates the comparison.
    fn order_positive_rational_tower_branch(
        &self,
        value: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<std::cmp::Ordering>>> {
        let Some(shift) = value.quadratic_tower_positive_rational_branch() else {
            return Ok(Classification::Decided(None));
        };
        let Some(polynomial) = value.quadratic_tower_annihilating_polynomial() else {
            return Ok(Classification::Decided(None));
        };
        let mut coefficients = decided!(crate::storage::workspace(polynomial.len()), Ok);
        coefficients.extend(polynomial.into_iter().map(Real::from));
        let annihilator = bivariate_outer_product(&[Real::one()], &coefficients)?;
        let root_sign =
            crate::policy::optional_predicate(self.predicate_sign(&annihilator, policy)?);
        if decided!(root_sign, Ok) != Some(RealSign::Zero) {
            return Ok(Classification::Decided(None));
        }
        let above_center =
            bivariate_outer_product(&[Real::one()], &[Real::from(-shift), Real::one()])?;
        Ok(
            crate::policy::optional_predicate(self.predicate_sign(&above_center, policy)?).map(
                |sign| (sign == Some(RealSign::Positive)).then_some(std::cmp::Ordering::Equal),
            ),
        )
    }

    /// Returns a finite-boundary isolating interval and representative.
    ///
    /// After bounded refinement use the exact witness if present,
    /// otherwise the midpoint of the certified interval. The representative
    /// is for explicit IO or display only. Keep the selected root for
    /// topology and further construction.
    pub(crate) fn finite_projection_interval(
        &self,
        refinement_steps: usize,
        policy: &CurveContext,
    ) -> CurveResult<Classification<(Real, Real, Real)>> {
        let parameter = decided!(self.refined(refinement_steps, policy)?, Ok);
        let lower = parameter.root().lower.clone();
        let upper = parameter.root().upper.clone();
        let representative = parameter
            .root()
            .exact_root
            .clone()
            .map_or_else(|| (&lower + &upper) / Real::from(2_u8), Ok)?;
        Ok(Classification::Decided((lower, representative, upper)))
    }

    /// Compare selected roots using shared incidence, singleton containment and
    /// separation. For distinct bases with overlapping brackets, try bounded exact
    /// projection before using any policy-permitted terminal equality.
    pub(crate) fn cmp_by_refinement(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<std::cmp::Ordering>> {
        self.validate_policy(policy)?;
        other.validate_policy(policy)?;
        decided!(self.consume_selection(policy), Ok);
        decided!(other.data.authority.consume_policy(policy), Ok);
        if self == other {
            return Ok(Classification::Decided(std::cmp::Ordering::Equal));
        }
        let shares_retained_parameter = self.data.authority.data.retained_parameter
            == other.data.authority.data.retained_parameter;
        let is_other_root = if !shares_retained_parameter {
            false
        } else if self.data.authority == other.data.authority {
            true
        } else {
            match self.predicate_sign(&other.data.authority.data.incidence, policy)? {
                Classification::Decided(RealSign::Zero) => true,
                Classification::Decided(RealSign::Negative | RealSign::Positive) => false,
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        };
        let mut refinement_steps = 0_usize;
        loop {
            let first = decided!(self.refined(refinement_steps, policy)?, Ok);
            let second = decided!(other.refined(refinement_steps, policy)?, Ok);
            // A shared polynomial root is not yet a shared selected root.
            // Prove containment in the other original singleton isolator;
            // mere overlap can cover two different roots. Keeping that
            // original isolator also lets equal roots with independently
            // refined brackets converge to this certificate.
            let inside_other = is_other_root
                && matches!(
                    compare_reals(
                        &other.root().lower,
                        &first.root().lower,
                        &CurveContext::STRICT
                    ),
                    Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal)
                )
                && matches!(
                    compare_reals(
                        &first.root().upper,
                        &other.root().upper,
                        &CurveContext::STRICT
                    ),
                    Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal)
                );
            if first == second || inside_other {
                return Ok(Classification::Decided(std::cmp::Ordering::Equal));
            }
            if compare_reals(
                &first.root().upper,
                &second.root().lower,
                &CurveContext::STRICT,
            ) == Some(std::cmp::Ordering::Less)
            {
                return Ok(Classification::Decided(std::cmp::Ordering::Less));
            }
            if compare_reals(
                &second.root().upper,
                &first.root().lower,
                &CurveContext::STRICT,
            ) == Some(std::cmp::Ordering::Less)
            {
                return Ok(Classification::Decided(std::cmp::Ordering::Greater));
            }
            if refinement_steps == 0 {
                // An isolator can converge to an exact singleton without
                // ever fitting inside it. Consume an already certified
                // native scalar before further refinement. Keep the existing
                // interval proofs first, and retain the fiber fallback when
                // this optional comparison cannot decide.
                for (known, selected, reverse) in [(self, other, true), (other, self, false)] {
                    let Some(parameter) = known.retained_bezier_parameter() else {
                        continue;
                    };
                    match selected.cmp_bezier_parameter(&parameter, policy)? {
                        Classification::Decided(order) => {
                            return Ok(Classification::Decided(if reverse {
                                order.reverse()
                            } else {
                                order
                            }));
                        }
                        Classification::Uncertain(reason) if reason.is_resource_failure() => {
                            return Ok(Classification::Uncertain(reason));
                        }
                        Classification::Uncertain(_) => {}
                    }
                }
            }
            if !shares_retained_parameter && refinement_steps >= 512 {
                break;
            }
            // On a shared base, membership and the isolators suffice. Continue
            // until the selected roots coincide or their brackets separate.
            refinement_steps = refinement_steps
                .checked_mul(2)
                .and_then(|steps| steps.checked_add(1))
                .ok_or_else(|| {
                    CurveError::Topology("selected-fiber scalar refinement overflow".into())
                })?;
        }

        // Distinct retained fields usually separate from their certified
        // local isolators without constructing either degree-multiplied norm.
        // Equality is the only case for which interval refinement cannot
        // decide. Exhaust the existing exact projection only at that terminal
        // boundary; it remains construction-independent and selects the same
        // already-isolated roots under STRICT.
        let first = strict_fiber_comparison(Some(self), None, policy, || {
            self.promoted_bezier_parameter(policy)
        })?;
        if let Classification::Uncertain(reason) = first
            && reason.is_resource_failure()
        {
            return Ok(Classification::Uncertain(reason));
        }
        let second = strict_fiber_comparison(Some(other), None, policy, || {
            other.promoted_bezier_parameter(policy)
        })?;
        let reason = match (first, second) {
            (Classification::Decided(first), Classification::Decided(second)) => {
                match policy.strict_predicate_pass(|| {
                    first.cmp_by_refinement_with_policy(&second, policy)
                })? {
                    Classification::Decided(order) => return Ok(Classification::Decided(order)),
                    Classification::Uncertain(reason) => reason,
                }
            }
            (_, Classification::Uncertain(reason)) | (Classification::Uncertain(reason), _) => {
                reason
            }
        };
        if !reason.is_resource_failure() && policy.permits_approximate_512() {
            policy.observe_approximate_512();
            Ok(Classification::Decided(std::cmp::Ordering::Equal))
        } else {
            Ok(Classification::Uncertain(reason))
        }
    }

    /// Compare with a native parameter and record the fiber's construction
    /// policy even when a cached native representation decides the order.
    /// Retain a new native representation only after certified equality.
    pub(crate) fn cmp_bezier_parameter(
        &self,
        other: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<std::cmp::Ordering>> {
        self.validate_policy(policy)?;
        decided!(self.consume_selection(policy), Ok);
        if let Some(parameter) = self.data.representations.bezier.get() {
            return parameter.cmp_by_refinement_with_policy(other, policy);
        }
        let outcome = crate::policy::resolve_certified_value(policy, |attempt| {
            self.cmp_bezier_parameter_uncached(other, attempt)
        });
        let order = outcome.value?;
        // An exact fiber root already is the native representation; only
        // proofs for otherwise unrepresented roots are worth retaining.
        if order == Classification::Decided(std::cmp::Ordering::Equal)
            && self.represented_value().is_none()
            && outcome.certainty == crate::CurveCertainty::Certified
            && policy
                .strict_counterpart()
                .accepts_retained_policy(self.data.authority.data.policy)
        {
            self.retain_certified_parameter(other.clone());
        }
        Ok(order)
    }

    /// Use separated enclosures, a retained projective chart if available, and
    /// then polynomial membership and singleton isolation to identify the selected root.
    /// A refused chart row, sign proof or refinement ends the comparison.
    /// Only an inconclusive geometric test can use the polynomial fallback.
    pub(super) fn cmp_bezier_parameter_uncached(
        &self,
        other: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<std::cmp::Ordering>> {
        let BezierParameter2::Algebraic(other_algebraic) = other else {
            return self.order_to_real(
                other
                    .scalar()
                    .expect("an exact Bezier parameter exposes its Real"),
                policy,
            );
        };
        // Separated certified intervals already decide order. In particular,
        // a selected spline boundary need not evaluate an unrelated contact
        // polynomial in its high-degree field just to reject a distant root.
        let strict = policy.strict_counterpart();
        let separated_order = |lower: &Real, upper: &Real, other: &BezierAlgebraicParameter2| {
            if compare_reals(upper, other.interval().start(), &strict)
                == Some(std::cmp::Ordering::Less)
            {
                Some(std::cmp::Ordering::Less)
            } else if compare_reals(other.interval().end(), lower, &strict)
                == Some(std::cmp::Ordering::Less)
            {
                Some(std::cmp::Ordering::Greater)
            } else {
                None
            }
        };
        if let Some(order) =
            separated_order(&self.root().lower, &self.root().upper, other_algebraic)
        {
            return Ok(Classification::Decided(order));
        }
        if let Some((numerator, denominator)) =
            other_algebraic.projective_map_from(&self.data.authority.data.retained_parameter)
        {
            // The chart retains beta = N(alpha)/D(alpha). Compare u with beta
            // through u*D(alpha)-N(alpha), including D's sign, rather than
            // evaluating beta's global polynomial in the selected fiber.
            let difference = decided!(
                crate::storage::bivariate_rows(
                    [
                        &[-numerator[0].clone(), denominator[0].clone()][..],
                        &[-numerator[1].clone(), denominator[1].clone()][..],
                    ]
                    .into_iter()
                ),
                Ok
            );
            match self.predicate_sign(&difference, policy)? {
                // Invertible chart construction already certified D(alpha)
                // nonzero. Equality does not need to rediscover its sign.
                Classification::Decided(RealSign::Zero) => {
                    return Ok(Classification::Decided(std::cmp::Ordering::Equal));
                }
                Classification::Decided(sign) => match signed_coefficients_at_parameter(
                    &denominator,
                    &BezierParameter2::Algebraic(
                        self.data.authority.data.retained_parameter.clone(),
                    ),
                    &strict,
                )? {
                    Classification::Decided(RealSign::Zero) => {
                        return Err(CurveError::InvalidBezierAlgebraicParameter);
                    }
                    Classification::Decided(denominator_sign) => {
                        return Ok(Classification::Decided(if sign == denominator_sign {
                            std::cmp::Ordering::Greater
                        } else {
                            std::cmp::Ordering::Less
                        }));
                    }
                    Classification::Uncertain(reason) if reason.is_resource_failure() => {
                        return Ok(Classification::Uncertain(reason));
                    }
                    Classification::Uncertain(_) => {}
                },
                Classification::Uncertain(reason) if reason.is_resource_failure() => {
                    return Ok(Classification::Uncertain(reason));
                }
                Classification::Uncertain(_) => {}
            }
            // A retained chart is an additional replay route. Arbitrary
            // exact coefficients may defeat this local predicate while the
            // original polynomial still provides a usable zero certificate.
        }
        let other_predicate =
            bivariate_outer_product(&[Real::one()], other_algebraic.polynomial().coefficients())?;
        let is_other_root = match self.predicate_sign(&other_predicate, policy)? {
            Classification::Decided(RealSign::Zero) => true,
            Classification::Decided(RealSign::Negative | RealSign::Positive) => false,
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let mut refinement_steps = 0_usize;
        loop {
            let selected = decided!(self.refined(refinement_steps, policy)?, Ok);
            let other = decided!(
                BezierParameter2::Algebraic(other_algebraic.clone())
                    .refined_isolating_interval(refinement_steps, &CurveContext::STRICT)?,
                Ok
            );
            let BezierParameter2::Algebraic(other) = other else {
                return selected.order_to_real(
                    other
                        .scalar()
                        .expect("a refined root may become represented"),
                    policy,
                );
            };
            if let Some(order) =
                separated_order(&selected.root().lower, &selected.root().upper, &other)
            {
                return Ok(Classification::Decided(order));
            }
            let strict = &CurveContext::STRICT;
            if is_other_root
                && matches!(
                    compare_reals(
                        other_algebraic.interval().start(),
                        &selected.root().lower,
                        strict
                    ),
                    Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal)
                )
                && matches!(
                    compare_reals(
                        &selected.root().upper,
                        other_algebraic.interval().end(),
                        strict
                    ),
                    Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal)
                )
            {
                return Ok(Classification::Decided(std::cmp::Ordering::Equal));
            }
            refinement_steps = refinement_steps
                .checked_mul(2)
                .and_then(|steps| steps.checked_add(1))
                .ok_or_else(|| {
                    CurveError::Topology("selected-fiber/Bezier refinement overflow".into())
                })?;
        }
    }

    /// Given two strictly increasing roots, return the midpoint of the first
    /// certified gap. Overlapping enclosures on distinct bases can require projection.
    pub(crate) fn strict_scalar_between_ordered(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Real>> {
        self.validate_policy(policy)?;
        other.validate_policy(policy)?;
        let shares_retained_parameter = self.data.authority.data.retained_parameter
            == other.data.authority.data.retained_parameter;
        let mut refinement_steps = 0_usize;
        loop {
            let first = decided!(self.refined(refinement_steps, policy)?, Ok);
            let second = decided!(other.refined(refinement_steps, policy)?, Ok);
            if compare_reals(
                &first.root().upper,
                &second.root().lower,
                &CurveContext::STRICT,
            ) == Some(std::cmp::Ordering::Less)
            {
                return Ok(Classification::Decided(
                    ((&first.root().upper + &second.root().lower) / Real::from(2_i8))?,
                ));
            }
            if !shares_retained_parameter && refinement_steps >= 512 {
                break;
            }
            refinement_steps = refinement_steps
                .checked_mul(2)
                .and_then(|steps| steps.checked_add(1))
                .ok_or_else(|| {
                    CurveError::Topology("selected-fiber separation refinement overflow".into())
                })?;
        }

        let first = decided!(
            strict_fiber_comparison(Some(self), None, policy, || self
                .promoted_bezier_parameter(policy))?,
            Ok
        );
        let second = decided!(
            strict_fiber_comparison(Some(other), None, policy, || other
                .promoted_bezier_parameter(policy))?,
            Ok
        );
        policy.strict_predicate_pass(|| first.strict_scalar_between_ordered(&second, policy))
    }
}
