//! Certified prefix composition with explicit outward endpoint transport.
use super::*;

/// A native one-segment search and its admitted outward continuation box.
///
/// The native request can stop at its deliberate one-segment limit. Only its
/// certified prefix is consumed, explicitly; that native report is never relabeled
/// complete. The outer evolution must concatenate all prefixes to the exact end.
#[derive(Clone, Debug)]
pub struct ReachabilityStep<const N: usize> {
    /// Native one-segment invocation, including its local status and any endpoint proof.
    native: EvolutionReport<N>,
    /// Outward endpoint installed after inclusion, time progress and horizon checks succeed.
    carried: Option<BoxN<DyadicInterval, N>>,
}
impl<const N: usize> ReachabilityStep<N> {
    /// Full native request, search attempts, prefix proofs and local status.
    pub fn native(&self) -> &EvolutionReport<N> {
        &self.native
    }
    /// Outward continuation box, after exact inclusion was checked.
    pub fn carried(&self) -> Option<&BoxN<DyadicInterval, N>> {
        self.carried.as_ref()
    }
}

/// Whole-cell evolution composed from certified prefixes and outward transport.
///
/// Endpoint rounding uses the recorded enclosure policy's grid. It does not
/// modify the exact field or original initial set. Rounding is included in every
/// subsequent proof and in the final endpoint diameter; no loss is discarded.
#[derive(Clone, Debug)]
pub struct ReachabilityEvolution<const N: usize> {
    /// Exact source bound to each native step.
    identity: FieldIdentity,
    /// Original cell and both exact endpoints of the requested interval.
    request: EvolutionRequest<N>,
    /// Whole-cell segment count and native cap, expansion and halving limits.
    options: EvolutionOptions,
    /// Outward regridding precision and shared resource configuration.
    policy: EnclosurePolicy,
    /// One record per native invocation, including a final failed search or transfer.
    steps: Vec<ReachabilityStep<N>>,
    /// Outcome after joining admitted prefixes or encountering a stopping condition.
    status: EvolutionStatus,
}
impl<const N: usize> ReachabilityEvolution<N> {
    /// Source shared by every native prefix.
    pub fn identity(&self) -> &FieldIdentity {
        &self.identity
    }
    /// Original cell and whole horizon.
    pub fn request(&self) -> &EvolutionRequest<N> {
        &self.request
    }
    /// Whole-cell limits; maximum_steps counts transported positive segments.
    pub fn options(&self) -> &EvolutionOptions {
        &self.options
    }
    /// Shared arithmetic configuration, including outward transport grid.
    pub fn policy(&self) -> EnclosurePolicy {
        self.policy
    }
    /// All native invocations, including unsuccessful final attempts.
    pub fn steps(&self) -> &[ReachabilityStep<N>] {
        &self.steps
    }
    /// Positive-duration proofs whose endpoints passed transport, in time order. If transport
    /// fails after certification, the native proof remains available through [`Self::steps`].
    pub fn segments(&self) -> impl Iterator<Item = &super::super::picard::PicardReport<N>> {
        self.steps
            .iter()
            .filter(|s| s.carried.is_some())
            .filter_map(|s| s.native.segment(0))
    }
    /// Whole-cell status; local one-segment limits remain in their native reports.
    pub fn status(&self) -> &EvolutionStatus {
        &self.status
    }
    /// Endpoint only after whole-cell completion, identity or successful empty.
    pub fn end_enclosure(&self) -> Option<&BoxN<DyadicInterval, N>> {
        match self.status {
            EvolutionStatus::Completed => self.steps.last().and_then(|s| s.carried.as_ref()),
            EvolutionStatus::Identity | EvolutionStatus::Empty => Some(&self.request.initial),
            EvolutionStatus::Stopped(_) => None,
        }
    }
}

/// Bind the cell request to the field and retain the native steps even if continuation fails.
pub(super) fn integrate_cell<const N: usize>(
    field: &ExpressionField<N>,
    request: EvolutionRequest<N>,
    options: EvolutionOptions,
    records: &mut CoverRecords,
    b: &mut EnclosureBudget,
) -> ReachabilityEvolution<N> {
    let mut r = ReachabilityEvolution {
        identity: field.identity(),
        request,
        options,
        policy: b.policy(),
        steps: Vec::new(),
        status: EvolutionStatus::Identity,
    };
    r.status = match run(field, &mut r, records, b) {
        Ok(status) => status,
        Err(reason) => EvolutionStatus::Stopped(reason),
    };
    r
}
/// Validate through the native one-segment search. Carry each certified endpoint outward
/// and use the accepted duration as the next cap until reaching the exact end time.
fn run<const N: usize>(
    field: &ExpressionField<N>,
    r: &mut ReachabilityEvolution<N>,
    records: &mut CoverRecords,
    b: &mut EnclosureBudget,
) -> Result<EvolutionStatus, EvolutionFailure> {
    let mut start = r.request.start.checked_pow(1, &mut b.arithmetic)?;
    let mut initial = copy_state(&r.request.initial, b)?;
    let mut cap = r
        .options
        .maximum_step
        .as_ref()
        .map(|cap| cap.checked_pow(1, &mut b.arithmetic))
        .transpose()?;
    loop {
        b.graph.charge(0)?;
        // The first invocation still validates empty/identity requests even at
        // maximum_steps=0. Later invocations require actual remaining capacity.
        if !r.steps.is_empty() && r.steps.len() == r.options.maximum_steps {
            return Err(EvolutionFailure::StepLimit {
                limit: r.options.maximum_steps,
            });
        }
        records.retain(1, b)?;
        b.graph.charge(1)?;
        let request = EvolutionRequest {
            start,
            end: r.request.end.checked_pow(1, &mut b.arithmetic)?,
            initial,
        };
        let options = EvolutionOptions {
            maximum_step: cap,
            maximum_steps: r.options.maximum_steps.min(1),
            maximum_halvings: r.options.maximum_halvings,
            maximum_expansions: r.options.maximum_expansions,
        };
        // Without a step cap the first proposal spans the whole horizon.
        // Reserve a single report for that case, then grow geometrically
        // if the native search actually needs a shorter duration.
        if r.steps.is_empty() && options.maximum_step.is_none() {
            r.steps
                .try_reserve_exact(1)
                .map_err(ExpressionError::from)?;
            b.graph.charge(0)?;
        } else {
            b.reserve_record(&mut r.steps)?;
        }
        let native = field.integrate_displacement(request, options, b);
        r.steps.push(ReachabilityStep {
            native,
            carried: None,
        });
        let step = r.steps.last_mut().expect("retained invocation");
        // Keep a terminal native failure as the first cause. Only successful
        // or retryable reports can enter the next outer search stage.
        match step.native.status() {
            EvolutionStatus::Stopped(
                EvolutionFailure::StepLimit { .. } | EvolutionFailure::HalvingLimit { .. },
            )
            | EvolutionStatus::Completed => {}
            EvolutionStatus::Stopped(reason) => return Err(reason.clone()),
            // Neither outcome invokes the verifier or retains native attempts.
            EvolutionStatus::Empty => {
                b.graph.charge(0)?;
                return Ok(EvolutionStatus::Empty);
            }
            EvolutionStatus::Identity => {
                b.graph.charge(0)?;
                return Ok(EvolutionStatus::Identity);
            }
        }
        let native_count = step
            .native
            .attempts()
            .len()
            .checked_add(step.native.segments().len())
            .ok_or(ExpressionError::SizeExhausted)?;
        records.retain(native_count, b)?;
        if let EvolutionStatus::Stopped(reason) = step.native.status()
            && !(matches!(reason, EvolutionFailure::StepLimit { limit: 1 })
                && step.native.segments().len() == 1)
        {
            return Err(reason.clone());
        }
        let proof = step.native.segment(0).expect("one certified segment");
        let endpoint = proof.end_enclosure().expect("certified endpoint");
        b.graph
            .charge(N.checked_mul(2).ok_or(ExpressionError::SizeExhausted)?)?;
        let carried = endpoint.regrid(b.policy.precision, &mut b.arithmetic)?;
        if !endpoint.subset_of(&carried, &mut b.arithmetic)? {
            return Err(EvolutionFailure::NonProgress);
        }
        if proof
            .proposal()
            .start
            .compare_singleton(&proof.proposal().end, &mut b.arithmetic)?
            != Ordering::Less
        {
            return Err(EvolutionFailure::NonProgress);
        }
        let order = proof
            .proposal()
            .end
            .compare_singleton(&r.request.end, &mut b.arithmetic)?;
        if order == Ordering::Greater {
            return Err(EvolutionFailure::NonProgress);
        }
        // Final transport and its consumed inclusion proof precede success.
        b.graph.charge(0)?;
        step.carried = Some(carried);
        if order == Ordering::Equal {
            return Ok(EvolutionStatus::Completed);
        }
        start = proof.proposal().end.checked_pow(1, &mut b.arithmetic)?;
        initial = copy_state(step.carried.as_ref().expect("admitted transport"), b)?;
        cap = Some(
            proof
                .evidence()
                .duration()
                .expect("positive duration")
                .checked_pow(1, &mut b.arithmetic)?,
        );
    }
}
