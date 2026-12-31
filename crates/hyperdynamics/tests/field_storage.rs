//! Refuse field storage one request at a time on the calling thread.
//! Use small scalar data and graphs with no active boxed derivative rules.
#![cfg(feature = "field")]

use hyperdynamics::field::{
    EnclosedVectorField, EnclosureBudget, ExpressionField, FieldDefinition,
};
use hyperinterval::DyadicInterval;
use hyperlattice_interval::BoxN;
use hypersolve::{
    SymbolId, SymbolRef,
    expression_program::{ExpressionDefinition, ExpressionError, ExpressionNode},
    work_budget::CancellationToken,
};
use std::{
    alloc::{GlobalAlloc, Layout, System},
    cell::Cell,
    error::Error,
};

thread_local! {
    /// Select just the report buffer when the operation also performs scalar arithmetic.
    static BUFFER: Cell<Option<Layout>> = const { Cell::new(None) };
    /// Remaining successful requests before the selected event, or a count
    /// starting at usize::MAX for an uninterrupted pass.
    static REMAINING: Cell<Option<usize>> = const { Cell::new(None) };
    /// Turn one refusal into a cancellation with successful allocation.
    static CANCEL: Cell<Option<CancellationToken>> = const { Cell::new(None) };
}

/// Delegate all but the selected ordinal to the system allocator.
struct FieldAllocator;

/// Only this integration executable uses the injection sites.
#[global_allocator]
static ALLOCATOR: FieldAllocator = FieldAllocator;

// SAFETY: Forward all successful allocations and deallocations with their
// original layouts. Report refusal with null before requesting system storage.
unsafe impl GlobalAlloc for FieldAllocator {
    /// Take a one-shot event without allocating or touching another test's counters.
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        if BUFFER
            .try_with(Cell::get)
            .ok()
            .flatten()
            .is_some_and(|target| target != layout)
        {
            // SAFETY: This request is outside the selected buffer class.
            return unsafe { System.alloc(layout) };
        }
        let refuse = REMAINING
            .try_with(|slot| match slot.get() {
                None => false,
                Some(n) => {
                    slot.set(n.checked_sub(1));
                    n == 0
                }
            })
            .unwrap_or(false);
        if refuse {
            if let Some(token) = CANCEL.try_with(Cell::take).ok().flatten() {
                token.cancel();
            } else {
                return std::ptr::null_mut();
            }
        }
        // SAFETY: The caller supplies a valid nonempty allocation layout.
        unsafe { System.alloc(layout) }
    }
    /// Return successful allocations to their original allocator.
    unsafe fn dealloc(&self, pointer: *mut u8, layout: Layout) {
        // SAFETY: Only System supplied live pointers from this allocator.
        unsafe { System.dealloc(pointer, layout) }
    }
}

/// Start a fresh allowance for each independent attempt.
fn budget() -> EnclosureBudget {
    EnclosureBudget::new(Default::default())
}

/// Use a single named time root for every output. Interleave time
/// with sparse state bindings in reverse coordinate order.
fn definition(n: usize) -> FieldDefinition {
    let state: Vec<_> = (0..n).map(|i| SymbolId((i * 17 + 3) as u32)).collect();
    let time = SymbolId(u32::MAX);
    let mut variables: Vec<_> = state.iter().copied().rev().collect();
    variables.insert(n / 2, time);
    FieldDefinition {
        time,
        state,
        source: ExpressionDefinition {
            variables,
            nodes: vec![ExpressionNode::Variable(SymbolRef::new(
                time,
                Some("τ".into()),
            ))],
            outputs: vec![0; n],
        },
    }
}

/// Run preparation before arming the allocator. Verify that the actual
/// adapter chain retains the graph cause at every refused or cancelled
/// request. Return the successful retry for independent result checks.
fn interrupt<T, E: Error + 'static, F: FnOnce(&mut EnclosureBudget) -> Result<T, E>>(
    prepare: impl Fn() -> F,
) -> T {
    let mut b = budget();
    let run = prepare();
    REMAINING.set(Some(usize::MAX));
    let result = run(&mut b);
    let count = usize::MAX - REMAINING.take().unwrap();
    drop(result.unwrap());
    assert!(count > 0);
    for at in 0..count {
        for cancel in [false, true] {
            let run = prepare();
            let mut b = budget();
            let token = CancellationToken::new();
            b.set_cancellation(Some(token.clone()));
            if cancel {
                CANCEL.set(Some(token.clone()));
            }
            REMAINING.set(Some(at));
            let result = run(&mut b);
            let pending = REMAINING.take();
            let unspent = CANCEL.take();
            assert!(pending.is_none() && unspent.is_none(), "{at}/{count}");
            assert_eq!(token.is_cancelled(), cancel);
            let Err(e) = result else {
                panic!("published at {at}/{count} with cancellation={cancel}")
            };
            let mut cause: &(dyn Error + 'static) = &e;
            while let Some(next) = cause.source() {
                cause = next;
            }
            assert!(
                matches!(
                    (cancel, cause.downcast_ref::<ExpressionError>()),
                    (true, Some(ExpressionError::Cancelled))
                        | (false, Some(ExpressionError::StorageUnavailable))
                ),
                "{at}/{count}: {e:?}"
            );
        }
    }
    prepare()(&mut budget()).unwrap()
}

/// Check the complete binding order and retained name after every construction retry.
fn construction<const N: usize>() {
    let expected = definition(N);
    let field = interrupt(|| {
        let input = expected.clone();
        move |b: &mut EnclosureBudget| ExpressionField::<N>::from_definition(input, b)
    });
    let identity = field.identity();
    assert_eq!(identity.source(), &expected.source);
    assert_eq!(identity.state(), expected.state);
    assert_eq!(identity.time(), expected.time);
    assert!(std::ptr::eq(
        identity.source(),
        field.clone().identity().source()
    ));
}

/// Exercise the ordinary and wide state tables.
#[test]
fn field_owners() {
    construction::<2>();
    construction::<19>();
}

/// Even zero outputs require a validated time slot and field identity.
#[test]
fn unit_field() {
    construction::<0>();
}

/// Make the only nonempty dyadic point with zero numerator.
fn zero() -> DyadicInterval {
    DyadicInterval::point(0.into(), 0).unwrap()
}

/// Keep repeated time outputs, zero state derivatives and canonical emptiness distinct.
#[test]
fn images() {
    let field = ExpressionField::<3>::from_definition(definition(3), &mut budget()).unwrap();
    let time = zero();
    let state = BoxN::new([zero(), zero(), zero()]).unwrap();
    let image = interrupt(|| |b: &mut EnclosureBudget| field.image(&time, &state, b));
    assert_eq!(image.lanes().unwrap(), &[zero(), zero(), zero()]);
    let matrix = interrupt(|| |b: &mut EnclosureBudget| field.jacobian(&time, &state, b));
    for row in matrix.rows().unwrap() {
        assert_eq!(row, &[zero(), zero(), zero()]);
    }
    let empty = BoxN::empty().unwrap();
    assert!(
        field
            .image(&time, &empty, &mut budget())
            .unwrap()
            .lanes()
            .is_none()
    );
    assert!(
        field
            .jacobian(&time, &empty, &mut budget())
            .unwrap()
            .rows()
            .is_none()
    );
}

/// Retain the original identity and regenerated field for a unit physical horizon.
#[test]
fn clock() {
    use hyperreal::Rational;
    let field = ExpressionField::<1>::from_definition(definition(1), &mut budget()).unwrap();
    let span = interrupt(|| {
        |b: &mut EnclosureBudget| field.on_time_span(Rational::zero(), Rational::one(), b)
    });
    assert_eq!(span.original_identity(), &field.identity());
    assert_eq!(span.clock().duration(), &Rational::one());
}

/// A scalar identity chart has one strict inverse receipt and the original state order.
#[cfg(feature = "coordinates")]
#[test]
fn chart() {
    use hypersolve::expression_program::CoordinateChange;
    let field = ExpressionField::<1>::from_definition(definition(1), &mut budget()).unwrap();
    let result = interrupt(|| {
        let spec = CoordinateChange {
            variables: field.identity().state().to_vec(),
            origin: vec![0.into()],
            to_source: vec![vec![1.into()]],
            from_source: vec![vec![1.into()]],
        };
        let field = &field;
        move |b: &mut EnclosureBudget| field.in_coordinates(spec, b)
    });
    assert_eq!(result.transformation().inverse_evidence().len(), 1);
    assert_eq!(result.original_field().identity(), field.identity());
    assert_eq!(
        result.transformed_field().identity().state(),
        field.identity().state()
    );
}

/// A normalized unit column still requires its complete reconstruction proof.
#[cfg(feature = "qr-coordinates")]
#[test]
fn frame() {
    use hyperreal::Real;
    assert_eq!(Real::one().inverse().unwrap(), Real::one());
    let field = ExpressionField::<1>::from_definition(definition(1), &mut budget()).unwrap();
    let result = interrupt(|| {
        let basis = vec![vec![1.into()]];
        let origin = vec![0.into()];
        let field = &field;
        move |b: &mut EnclosureBudget| field.in_qr_coordinates(basis, origin, b)
    });
    assert_eq!(result.factorization().norm_evidence().len(), 1);
    assert_eq!(result.factorization().reconstruction_evidence().len(), 1);
    assert_eq!(result.chart().original_field().identity(), field.identity());
}

/// Retaining a failed request must itself work without allocating.
#[cfg(feature = "rk-proposal")]
#[test]
fn failed_proposal() {
    use hyperdynamics::field::{evolution::EvolutionRequest, proposal::Rk4Error};
    let field = ExpressionField::<1>::from_definition(definition(1), &mut budget()).unwrap();
    let proposer = field.rk4_proposer(&mut budget()).unwrap();
    let request = EvolutionRequest {
        start: DyadicInterval::empty(),
        end: zero(),
        initial: BoxN::new([zero()]).unwrap(),
    };
    let mut b = budget();
    REMAINING.set(Some(usize::MAX));
    let result = proposer.propose(request, Default::default(), &mut b);
    let count = usize::MAX - REMAINING.take().unwrap();
    let failure = result.unwrap_err();
    assert!(matches!(failure.error(), Rk4Error::NonPointTime));
    assert!(failure.request().start.is_empty());
    assert_eq!(failure.proposer().field().identity(), field.identity());
    assert!(failure.trace().stages().is_empty());
    assert_eq!(count, 0);
}

use hyperdynamics::field::{
    FieldError,
    evolution::{EvolutionAttempt, EvolutionFailure, EvolutionRequest, EvolutionStatus},
};

/// Keep all derivative columns distinct from their row indices, including
/// a repeated output and an unused input. Time occupies a middle slot.
#[test]
fn jacobian_order() {
    let mut input = definition(3);
    input.source.nodes = input
        .state
        .iter()
        .map(|&id| ExpressionNode::Variable(SymbolRef::new(id, None)))
        .collect();
    input.source.outputs = vec![2, 0, 0];
    let field = ExpressionField::<3>::from_definition(input, &mut budget()).unwrap();
    let one = || DyadicInterval::point(1.into(), 0).unwrap();
    let state = BoxN::new([zero(), zero(), one()]).unwrap();
    assert_eq!(
        field.image(&zero(), &state, &mut budget()).unwrap().lanes(),
        Some(&[one(), zero(), zero()])
    );
    let jac = field.jacobian(&zero(), &state, &mut budget()).unwrap();
    assert_eq!(
        jac.rows(),
        Some(&[
            [zero(), zero(), one()],
            [one(), zero(), zero()],
            [one(), zero(), zero()]
        ])
    );
}

/// Wide bindings must report the earliest collision in authored order.
#[test]
fn first_collision() {
    let mut input = definition(6);
    input.state[3] = input.state[0];
    input.state[4] = input.time;
    let first = input.state[0];
    assert!(
        matches!(ExpressionField::<6>::from_definition(input.clone(),&mut budget()), Err(FieldError::DuplicateState(id)) if id==first)
    );
    input.state[1] = input.time;
    assert!(matches!(
        ExpressionField::<6>::from_definition(input, &mut budget()),
        Err(FieldError::TimeIsState(_))
    ));
}

/// A stationary state certifies on the first attempt with no retries.
fn stationary() -> ExpressionField<1> {
    let mut input = definition(1);
    input.source.nodes[0] = ExpressionNode::Constant(hyperreal::Real::zero());
    ExpressionField::from_definition(input, &mut budget()).unwrap()
}

/// Request a single unit interval with a point initial condition.
fn request() -> EvolutionRequest<1> {
    EvolutionRequest {
        start: zero(),
        end: DyadicInterval::point(1.into(), 0).unwrap(),
        initial: BoxN::new([zero()]).unwrap(),
    }
}

/// Derive the first growth layout with the current target's vector policy.
fn first_growth<T>() -> Layout {
    let mut v = Vec::<T>::new();
    v.try_reserve(1).unwrap();
    Layout::array::<T>(v.capacity()).unwrap()
}

/// Refuse the last matching request to skip any earlier same-sized temporaries.
/// The caller checks the stopped stage and a fresh successful retry.
fn refuse_last<T>(layout: Layout, run: impl Fn() -> T) -> (T, T) {
    BUFFER.set(Some(layout));
    REMAINING.set(Some(usize::MAX));
    let success = run();
    let requests = usize::MAX - REMAINING.take().unwrap();
    drop(success);
    assert!(requests > 0);
    REMAINING.set(Some(requests - 1));
    let stopped = run();
    BUFFER.set(None);
    assert!(REMAINING.take().is_none());
    (stopped, run())
}

/// An attempt needs a slot before verification. An unindexed proof remains
/// inspectable but cannot contribute a segment to the accepted prefix.
#[test]
fn retained_attempts() {
    let field = stationary();
    for (layout, count) in [
        (first_growth::<EvolutionAttempt<1>>(), 0),
        (first_growth::<usize>(), 1),
    ] {
        let (stop, retry) = refuse_last(layout, || {
            field.integrate(request(), Default::default(), &mut budget())
        });
        assert!(
            matches!(
                stop.status(),
                EvolutionStatus::Stopped(EvolutionFailure::Field(FieldError::Expression(
                    ExpressionError::StorageUnavailable
                )))
            ),
            "{:?}",
            stop.status()
        );
        assert_eq!(stop.attempts().len(), count);
        for attempt in stop.attempts() {
            assert_eq!(attempt.report().end_enclosure(), Some(&request().initial));
        }
        assert_eq!(stop.segments().len(), 0);
        assert_eq!(stop.reached_time(), &zero());
        assert!(stop.prefix_end_enclosure().is_none() && stop.end_enclosure().is_none());
        assert_eq!(retry.segments().len(), 1);
        assert_eq!(retry.end_enclosure(), Some(&request().initial));
    }
}

/// Physical coverage starts only once the exact segment times are retained.
#[test]
fn physical_segments() {
    use hyperdynamics::field::clock::ClockError;
    use hyperreal::Rational;
    let span = stationary()
        .on_time_span(Rational::zero(), Rational::one(), &mut budget())
        .unwrap();
    let (stop, retry) = refuse_last(first_growth::<hyperinterval::RationalInterval>(), || {
        span.integrate(request().initial, Default::default(), &mut budget())
    });
    assert!(matches!(
        stop.mapping_error(),
        Some(ClockError::Field(FieldError::Expression(
            ExpressionError::StorageUnavailable
        )))
    ));
    assert_eq!(stop.normalized().segments().len(), 1);
    assert_eq!(stop.segments().len(), 0);
    assert_eq!(stop.reached_time(), &Rational::zero());
    assert!(stop.prefix_end_enclosure().is_none() && stop.end_enclosure().is_none());
    assert_eq!(retry.reached_time(), &Rational::one());
    assert_eq!(retry.end_enclosure(), Some(&request().initial));
}

/// Original-coordinate publication is atomic even with a complete native proof.
#[cfg(feature = "coordinates")]
#[test]
fn transported_segments() {
    use hyperdynamics::field::coordinates::{CoordinateEvolutionStatus, CoordinateFieldError};
    use hypersolve::expression_program::CoordinateChange;
    let field = stationary();
    let chart = field
        .in_coordinates(
            CoordinateChange {
                variables: field.identity().state().to_vec(),
                origin: vec![0.into()],
                to_source: vec![vec![1.into()]],
                from_source: vec![vec![1.into()]],
            },
            &mut budget(),
        )
        .unwrap();
    /// One transported box. Each stored segment pairs its tube and endpoint.
    type State = BoxN<DyadicInterval, 1>;
    let (stop, retry) = refuse_last(Layout::new::<(State, State)>(), || {
        chart.integrate(request(), Default::default(), &mut budget())
    });
    assert!(matches!(
        stop.status(),
        CoordinateEvolutionStatus::TransportFailed(CoordinateFieldError::Field(
            FieldError::Expression(ExpressionError::StorageUnavailable)
        ))
    ));
    assert_eq!(stop.native().segments().len(), 1);
    assert_eq!(stop.segments().len(), 0);
    assert!(stop.source_initial_enclosure().is_none() && stop.source_end_enclosure().is_none());
    assert_eq!(retry.source_end_enclosure(), Some(&request().initial));
}

/// A missing stage table records no samples. Refusing the bounds table
/// preserves all four samples and their weighted endpoint, without a candidate.
#[cfg(feature = "rk-proposal")]
#[test]
fn proposal_trace() {
    use hyperdynamics::field::proposal::{Rk4Error, Rk4Stage};
    let proposer = stationary().rk4_proposer(&mut budget()).unwrap();
    for (layout, count) in [
        (Layout::array::<Rk4Stage<1>>(4).unwrap(), 0),
        (first_growth::<hyperinterval::F64ProposalInterval>(), 4),
    ] {
        let (stop, retry) = refuse_last(layout, || {
            match proposer.propose(request(), Default::default(), &mut budget()) {
                Ok(proposal) => {
                    assert_eq!(proposal.trace().bounds().len(), 1);
                    None
                }
                Err(failure) => Some(failure),
            }
        });
        let failure = stop.unwrap();
        assert!(matches!(
            failure.error(),
            Rk4Error::Field(FieldError::Expression(ExpressionError::StorageUnavailable))
        ));
        assert_eq!(failure.trace().stages().len(), count);
        assert_eq!(failure.trace().end_estimate().is_some(), count == 4);
        assert!(failure.trace().bounds().is_empty());
        assert_eq!(failure.request().initial, request().initial);
        assert!(retry.is_none());
    }
}

/// Use identical source semantics and independently verified identity charts.
#[cfg(feature = "coordinate-transition")]
fn identity_chart() -> hyperdynamics::field::coordinates::CoordinateField<1> {
    use hypersolve::expression_program::CoordinateChange;
    let field = stationary();
    field
        .in_coordinates(
            CoordinateChange {
                variables: field.identity().state().to_vec(),
                origin: vec![0.into()],
                to_source: vec![vec![1.into()]],
                from_source: vec![vec![1.into()]],
            },
            &mut budget(),
        )
        .unwrap()
}

/// A direct transport carries both original charts. A failed graph
/// reservation cannot detach the original box or publish a partial map.
#[cfg(feature = "coordinate-transition")]
#[test]
fn direct_transport() {
    let from = identity_chart();
    let to = identity_chart();
    let relation = interrupt(|| |b: &mut EnclosureBudget| from.transition_to(&to, b));
    assert_eq!(
        relation.from().original_field().identity(),
        from.original_field().identity()
    );
    assert_eq!(
        relation.to().original_field().identity(),
        to.original_field().identity()
    );
    let output = interrupt(|| {
        let initial = request().initial;
        let relation = &relation;
        move |b: &mut EnclosureBudget| relation.enclose(initial, b)
    });
    assert_eq!(output.initial(), &request().initial);
    assert_eq!(output.enclosure(), output.initial());
}

/// Stop the second window before recording it, or after its proposed
/// chart completed but before publishing the retained chart's projection.
#[cfg(feature = "qr-evolution")]
#[test]
fn qr_window_prefix() {
    use hyperdynamics::field::coordinates::qr_evolution::{
        QrEvolutionFailure, QrEvolutionOptions, QrEvolutionStatus, QrEvolutionWindow,
    };
    /// The two boxes in each projection are the tube and its endpoint.
    type State = BoxN<DyadicInterval, 1>;
    let chart = identity_chart();
    let half = DyadicInterval::point(1.into(), -1).unwrap();
    let mut windows = Vec::<QrEvolutionWindow<1>>::new();
    windows.try_reserve(1).unwrap();
    assert_eq!(windows.capacity(), 1);
    windows.try_reserve(2).unwrap();
    let second = Layout::array::<QrEvolutionWindow<1>>(windows.capacity()).unwrap();
    for (layout, attempts) in [(second, 1), (first_growth::<(State, State)>(), 2)] {
        let (stop, retry) = refuse_last(layout, || {
            chart.integrate_qr(
                request(),
                QrEvolutionOptions {
                    window: half.clone(),
                    taylor_order: None,
                    ..Default::default()
                },
                &mut budget(),
            )
        });
        assert!(
            matches!(
                stop.status(),
                QrEvolutionStatus::Stopped(QrEvolutionFailure::Native(EvolutionFailure::Field(
                    FieldError::Expression(ExpressionError::StorageUnavailable)
                )))
            ),
            "{:?}",
            stop.status()
        );
        assert_eq!(stop.windows().len(), attempts);
        assert_eq!(stop.completed_windows().len(), 1);
        assert_eq!(stop.reached_time(), &half);
        assert_eq!(stop.prefix_source_end_enclosure(), Some(&request().initial));
        assert!(stop.source_end_enclosure().is_none());
        if let Some(window) = stop.windows().get(1) {
            assert!(window.transport().is_some());
            assert_eq!(window.proposed().unwrap().source_segments().len(), 1);
            let retained = window.retained().unwrap();
            assert!(retained.evolution().unwrap().end_enclosure().is_some());
            assert!(retained.source_segments().is_empty());
            assert!(window.choice().is_none());
        }
        assert_eq!(retry.completed_windows().len(), 2);
        assert_eq!(retry.source_end_enclosure(), Some(&request().initial));
    }
}

/// A completed Taylor refinement without a retained index remains an
/// attempt. Refusing its history slot must stop before the native search.
#[cfg(feature = "taylor-evolution")]
#[test]
fn taylor_history() {
    use hyperdynamics::field::taylor_flow::{
        FlowTaylorStatus,
        evolution::{
            FlowTaylorEvolutionAttempt, FlowTaylorEvolutionFailure, FlowTaylorEvolutionStatus,
        },
    };
    let program = stationary().flow_taylor(1, &mut budget()).unwrap();
    for (layout, count) in [
        (first_growth::<FlowTaylorEvolutionAttempt<1>>(), 0),
        (first_growth::<usize>(), 1),
    ] {
        let (stop, retry) = refuse_last(layout, || {
            program.integrate(request(), Default::default(), &mut budget())
        });
        assert!(
            matches!(
                stop.status(),
                FlowTaylorEvolutionStatus::Stopped(FlowTaylorEvolutionFailure::Search(
                    EvolutionFailure::Field(FieldError::Expression(
                        ExpressionError::StorageUnavailable
                    ))
                ))
            ),
            "{:?}",
            stop.status()
        );
        assert_eq!(stop.attempts().len(), count);
        for attempt in stop.attempts() {
            assert!(matches!(
                attempt.status(),
                Some(FlowTaylorStatus::Certified)
            ));
        }
        assert_eq!(stop.segments().len(), 0);
        assert_eq!(stop.reached_time(), &zero());
        assert!(stop.prefix_end_enclosure().is_none() && stop.end_enclosure().is_none());
        assert_eq!(retry.end_enclosure(), Some(&request().initial));
    }
}

/// An affine proof cannot enter the reusable trajectory until its
/// accepted index is stored, even after successful noise refinement.
#[cfg(feature = "flow-noise-evolution")]
#[test]
fn noise_history() {
    use hyperdynamics::field::taylor_flow::noise::{
        FlowNoiseState,
        evolution::{
            FlowNoiseEvolutionAttempt, FlowNoiseEvolutionFailure, FlowNoiseEvolutionStatus,
        },
    };
    let program = stationary().flow_taylor(1, &mut budget()).unwrap();
    let input =
        std::sync::Arc::new(FlowNoiseState::new(zero(), request().initial, &mut budget()).unwrap());
    for (layout, count) in [
        (first_growth::<FlowNoiseEvolutionAttempt<1>>(), 0),
        (first_growth::<usize>(), 1),
    ] {
        let (stop, retry) = refuse_last(layout, || {
            program.integrate_noise(
                input.clone(),
                request().end,
                Default::default(),
                &mut budget(),
            )
        });
        assert!(
            matches!(
                stop.status(),
                FlowNoiseEvolutionStatus::Stopped(FlowNoiseEvolutionFailure::Search(
                    EvolutionFailure::Field(FieldError::Expression(
                        ExpressionError::StorageUnavailable
                    ))
                ))
            ),
            "{:?}",
            stop.status()
        );
        assert_eq!(stop.attempts().len(), count);
        for attempt in stop.attempts() {
            assert!(attempt.noise().unwrap().end_state().is_some());
        }
        assert_eq!(stop.segments().len(), 0);
        assert_eq!(stop.reached_time(), &zero());
        assert!(stop.prefix_end_state().is_none() && stop.end_state().is_none());
        assert_eq!(retry.end_state().unwrap().enclosure(), &request().initial);
    }
}

/// Retain named time coordinates, normalized partials and the original
/// source outputs even when building the second degree is interrupted.
#[cfg(feature = "taylor-flow")]
#[test]
fn taylor_stages() {
    let f = ExpressionField::<1>::from_definition(definition(1), &mut budget()).unwrap();
    let program = interrupt(|| |b: &mut EnclosureBudget| f.flow_taylor(1, b));
    assert_eq!(program.identity(), f.identity());
    assert_eq!(program.stages().len(), 2);
    let stage = &program.stages()[1];
    assert_eq!(stage.degree(), 2);
    let partials = stage.derivatives().unwrap();
    assert_eq!(partials.requests().len(), 2);
    assert_eq!(partials.requests()[0].powers, [(f.identity().time(), 1)]);
    assert_eq!(
        partials.requests()[1].powers,
        [(f.identity().state()[0], 1)]
    );
    assert_eq!(
        stage.program().definition().nodes[0],
        f.identity().source().nodes[0]
    );
}

/// Restriction keeps a complete remainder stage and shares each source graph.
#[cfg(feature = "taylor-flow")]
#[test]
fn taylor_restriction() {
    let high = stationary().flow_taylor(2, &mut budget()).unwrap();
    let low = interrupt(|| |b: &mut EnclosureBudget| high.restrict_order(1, b));
    assert_eq!(low.stages().len(), 2);
    for (a, b) in low.stages().iter().zip(high.stages()) {
        assert!(std::ptr::eq(
            a.program().definition(),
            b.program().definition()
        ));
    }
    assert_eq!(high.stages().len(), 3);
}

/// Refuse the last of the two contribution tables. An unmatched
/// endpoint term must never advance the path or certify the step.
#[cfg(feature = "taylor-flow")]
#[test]
fn taylor_terms() {
    use hyperdynamics::field::{
        picard::PicardProposal,
        taylor_flow::{FlowTaylorError, FlowTaylorStatus},
    };
    let program = stationary().flow_taylor(1, &mut budget()).unwrap();
    let (stop, retry) = refuse_last(first_growth::<BoxN<DyadicInterval, 1>>(), || {
        let req = request();
        program.certify_step(
            PicardProposal {
                start: req.start,
                end: req.end,
                candidate: req.initial.clone(),
                initial: req.initial,
            },
            &mut budget(),
        )
    });
    assert!(
        matches!(
            stop.status(),
            FlowTaylorStatus::Rejected(FlowTaylorError::Field(FieldError::Expression(
                ExpressionError::StorageUnavailable
            )))
        ),
        "{:?}",
        stop.status()
    );
    assert_eq!(stop.evidence().coefficients().len(), 1);
    assert!(stop.evidence().end_terms().is_empty());
    assert!(stop.evidence().tube_terms().is_empty());
    assert!(stop.end_enclosure().is_none() && stop.tube().is_none());
    assert_eq!(retry.end_enclosure(), Some(&request().initial));
    assert_eq!(retry.evidence().end_terms().len(), 2);
    assert_eq!(retry.evidence().tube_terms().len(), 2);
}

/// Refuse each adaptive report buffer, including the final index after
/// every quality check has passed. The preceding evidence stays inspectable.
#[cfg(feature = "adaptive-taylor")]
#[test]
fn adaptive_history() {
    use hyperdynamics::field::taylor_flow::{FlowTaylorProgram, adaptive::*};
    let controller = stationary().adaptive_taylor(Default::default());
    for (layout, attempts, programs, trials, quality) in [
        (first_growth::<AdaptiveTaylorAttempt<1>>(), 0, 0, 0, None),
        (first_growth::<FlowTaylorProgram<1>>(), 1, 0, 0, None),
        (first_growth::<AdaptiveTaylorRefinement<1>>(), 1, 1, 0, None),
        (Layout::new::<DyadicInterval>(), 1, 1, 1, None),
        (first_growth::<(usize, usize)>(), 1, 1, 1, Some(true)),
    ] {
        let (stop, retry) = refuse_last(layout, || controller.integrate(request(), &mut budget()));
        assert!(
            matches!(
                stop.status(),
                AdaptiveTaylorStatus::Stopped(AdaptiveTaylorFailure::Search(
                    EvolutionFailure::Field(FieldError::Expression(
                        ExpressionError::StorageUnavailable
                    ))
                ))
            ),
            "{layout:?} {:?}",
            stop.status()
        );
        assert_eq!(stop.attempts().len(), attempts);
        assert_eq!(stop.programs().len(), programs);
        for attempt in stop.attempts() {
            assert_eq!(attempt.refinements().len(), trials);
            for refinement in attempt.refinements() {
                assert_eq!(refinement.meets_limits(), quality);
                assert_eq!(
                    refinement.remainder_magnitudes().is_some(),
                    quality.is_some()
                );
            }
        }
        assert_eq!(stop.segments().len(), 0);
        assert_eq!(stop.reached_time(), &zero());
        assert!(stop.end_enclosure().is_none() && stop.prefix_end_enclosure().is_none());
        assert_eq!(retry.end_enclosure(), Some(&request().initial));
        assert_eq!(retry.segments().len(), 1);
    }
}

/// A constant field has identity sensitivity and an exactly vanishing
/// first term even when the requested truncation is arbitrarily high.
#[cfg(feature = "flow-sensitivity")]
#[test]
fn sensitivity_storage() {
    use hyperdynamics::field::sensitivity::SensitivityOptions;
    use std::sync::Arc;
    let source = Arc::new(stationary().integrate(request(), Default::default(), &mut budget()));
    let result = interrupt(|| {
        |b: &mut EnclosureBudget| source.sensitivity(SensitivityOptions { terms: usize::MAX }, b)
    });
    assert!(Arc::ptr_eq(result.source(), &source));
    assert_eq!(result.steps().len(), 1);
    assert_eq!(result.steps()[0].terms().len(), 2);
    assert_eq!(result.steps()[0].tail_norm_bound(), &zero());
    assert_eq!(
        result.end_matrix().unwrap().rows(),
        Some(&[[request().end]])
    );
}

/// A linear time field exercises both coefficient tables, the omitted
/// degree and subdomain reuse without local derivative templates.
#[cfg(feature = "taylor-model")]
#[test]
fn centered_model() {
    use hyperdynamics::field::taylor::FieldTaylorRequest;
    let field = ExpressionField::<1>::from_definition(definition(1), &mut budget()).unwrap();
    let time = DyadicInterval::new((-1).into(), 1.into(), 0).unwrap();
    let state = BoxN::new([zero()]).unwrap();
    let model = interrupt(|| {
        let request = FieldTaylorRequest {
            time: time.clone(),
            state: state.clone(),
            order: 2,
        };
        let field = &field;
        move |b: &mut EnclosureBudget| field.taylor_model(request, b)
    });
    assert_eq!(model.identity(), field.identity());
    assert_eq!(model.image().lanes(), Some(&[time]));
    let proof = model.model().unwrap();
    assert_eq!(proof.terms().len(), 3);
    assert_eq!(
        proof.coefficient_requests()[3].powers,
        [(field.identity().time(), 3)]
    );
    assert_eq!(proof.remainder(), &[zero()]);
    let image = interrupt(|| |b: &mut EnclosureBudget| model.enclose_on(&zero(), &state, b));
    assert_eq!(image.lanes(), Some(&[zero()]));
}

/// The initial column is part of the ODE result even when degree zero
/// bypasses all source evaluations. Retry from the unmodified lanes.
#[cfg(feature = "taylor-model")]
#[test]
fn ode_initial_lanes() {
    use hypersolve::expression_program::{
        ExpressionBudget, ExpressionProgram, OdeBinding, TaylorError,
    };
    let graph = || ExpressionBudget::new(1000, 10000);
    let program = ExpressionProgram::from_definition(definition(1).source, &mut graph()).unwrap();
    let one = DyadicInterval::point(1.into(), 0).unwrap();
    let (stop, retry) = refuse_last(Layout::new::<DyadicInterval>(), || {
        program.ode_taylor_coefficients(
            &[OdeBinding::Time, OdeBinding::State(0)],
            &zero(),
            std::slice::from_ref(&one),
            0,
            -64,
            &mut graph(),
            &mut hyperinterval::DyadicBudget::new(0, 0),
        )
    });
    assert!(matches!(
        stop,
        Err(TaylorError::Expression(ExpressionError::StorageUnavailable))
    ));
    assert_eq!(retry.unwrap().unwrap(), [vec![one]]);
}

/// Six independent identity outputs require 42 distinct first partials.
/// Exercise storage and cancellation across index growth, then verify
/// every time and state column against the identity Jacobian.
#[cfg(feature = "taylor-flow")]
#[test]
fn indexed_partials() {
    use hypersolve::expression_program::ExpressionBudget;
    let mut input = definition(6);
    input.source.nodes = input
        .state
        .iter()
        .map(|&id| ExpressionNode::Variable(SymbolRef::new(id, None)))
        .collect();
    input.source.outputs = (0..6).collect();
    let field = ExpressionField::<6>::from_definition(input, &mut budget()).unwrap();
    let program = interrupt(|| |b: &mut EnclosureBudget| field.flow_taylor(1, b));
    let partials = program.stages()[1].derivatives().unwrap();
    assert_eq!(partials.requests().len(), 42);
    let values = partials
        .program()
        .eval_real(
            &vec![hyperreal::Real::zero(); 7],
            &mut ExpressionBudget::new(10000, 10000),
        )
        .unwrap();
    for (i, request) in partials.requests().iter().enumerate() {
        let row = i / 7;
        let col = i % 7;
        let variable = if col == 0 {
            field.identity().time()
        } else {
            field.identity().state()[col - 1]
        };
        assert_eq!(request.output, row);
        assert_eq!(request.powers, [(variable, 1)]);
        assert_eq!(
            values[partials.coefficient_output(i).unwrap()],
            hyperreal::Real::from(i32::from(col == row + 1))
        );
    }
}

/// Exercise every allocation in a stationary cover and retain the full
/// report for independent checks of the successful retry.
#[cfg(feature = "reachability")]
fn interrupted_cover(
    identity: bool,
    width: i32,
) -> hyperdynamics::field::reachability::ReachabilityReport<1> {
    use hyperdynamics::field::{evolution::EvolutionOptions, reachability::*};
    let field = stationary();
    interrupt(|| {
        let mut evolution = request();
        evolution.initial =
            BoxN::new([DyadicInterval::new(0.into(), width.into(), 0).unwrap()]).unwrap();
        if identity {
            evolution.end = zero();
        }
        let request = ReachabilityRequest {
            evolution,
            epsilon: DyadicInterval::point(1.into(), 0).unwrap(),
        };
        let policy = ReachabilityPolicy {
            evolution: EvolutionOptions {
                maximum_step: (!identity).then(|| DyadicInterval::point(1.into(), -1).unwrap()),
                ..Default::default()
            },
            ..Default::default()
        };
        let field = &field;
        move |b: &mut EnclosureBudget| {
            let report = field.reach(request, policy, b);
            if let ReachabilityStatus::Stopped(reason) = report.status() {
                assert!(report.end_cover().is_none());
                for (i, cell) in report.cells().iter().enumerate() {
                    assert_eq!(cell.split_axis().is_some(), cell.children().is_some());
                    if let Some([left, right]) = cell.children() {
                        assert_eq!(report.cells()[left].parent(), Some(i));
                        assert_eq!(report.cells()[right].parent(), Some(i));
                    }
                    if let Some(parent) = cell.parent() {
                        assert!(report.cells()[parent].children().unwrap().contains(&i));
                    }
                }
                for (i, attempt) in report.attempts().iter().enumerate() {
                    let cell = &report.cells()[attempt.cell()];
                    assert_eq!(cell.last_attempt(), Some(i));
                    if let Some(end) = attempt.evolution().end_enclosure() {
                        assert_eq!(end, cell.initial());
                    }
                }
                Err(reason.clone())
            } else {
                Ok(report)
            }
        }
    })
}

/// A wide identity keeps its whole initial box and requires a retained
/// native validation and acceptance index even without positive segments.
#[cfg(feature = "reachability")]
#[test]
fn cover_identity() {
    use hyperdynamics::field::reachability::ReachabilityStatus;
    let report = interrupted_cover(true, 2);
    assert!(matches!(report.status(), ReachabilityStatus::Identity));
    assert_eq!(report.cells().len(), 1);
    assert_eq!(report.attempts().len(), 1);
    let evolution = report.attempts()[0].evolution();
    assert_eq!(evolution.steps().len(), 1);
    assert_eq!(evolution.segments().count(), 0);
    assert!(
        report
            .end_cover()
            .unwrap()
            .boxes()
            .eq([&report.request().evolution.initial])
    );
}

/// A positive horizon requires both transported halves on the root and
/// each child. Every accepted leaf retains its exact stationary image.
#[cfg(feature = "reachability")]
#[test]
fn cover_partition() {
    use hyperdynamics::field::reachability::ReachabilityStatus;
    let report = interrupted_cover(false, 2);
    assert!(matches!(report.status(), ReachabilityStatus::Completed));
    assert_eq!(report.cells().len(), 3);
    assert_eq!(report.cells()[0].children(), Some([1, 2]));
    assert_eq!(report.attempts().len(), 3);
    for (index, attempt) in report.attempts().iter().enumerate() {
        assert_eq!(attempt.cell(), index);
        assert_eq!(attempt.evolution().segments().count(), 2);
        assert_eq!(
            attempt.evolution().end_enclosure(),
            Some(report.cells()[index].initial())
        );
    }
    let halves = [0, 1]
        .map(|i| BoxN::new([DyadicInterval::new(i.into(), (i + 1).into(), 0).unwrap()]).unwrap());
    assert!(report.end_cover().unwrap().boxes().eq(halves.iter()));
}

/// Grow the partition, attempt and acceptance tables beyond their initial
/// capacities. Refusal cannot orphan either half of a split or drop an
/// earlier accepted proof, even when siblings remain pending.
#[cfg(feature = "reachability")]
#[test]
fn cover_growth() {
    let report = interrupted_cover(false, 8);
    assert_eq!(report.cells().len(), 15);
    assert_eq!(report.attempts().len(), 15);
    let cover = report.end_cover().unwrap();
    assert_eq!(cover.boxes().len(), 8);
    for (i, leaf) in cover.boxes().enumerate() {
        assert_eq!(
            leaf.lanes().unwrap(),
            &[DyadicInterval::new(i.into(), (i + 1).into(), 0).unwrap()]
        );
    }
}

/// The last native segment index is refused just as its attempt alone
/// would exceed the outer history allowance. Preserve the first cause.
#[cfg(feature = "reachability")]
#[test]
fn native_refusal_precedes_cover_history_limit() {
    use hyperdynamics::field::{EnclosurePolicy, evolution::EvolutionOptions, reachability::*};
    let f = stationary();
    // Root, cell attempt, fifteen complete triples and one pending invocation.
    let graph_entries = 2 + 15 * 3 + 1;
    let (refused, short) = refuse_last(first_growth::<usize>(), || {
        f.reach(
            ReachabilityRequest {
                evolution: request(),
                epsilon: zero(),
            },
            ReachabilityPolicy {
                evolution: EvolutionOptions {
                    maximum_step: Some(DyadicInterval::point(1.into(), -4).unwrap()),
                    ..Default::default()
                },
                ..Default::default()
            },
            &mut EnclosureBudget::new(EnclosurePolicy {
                graph_entries,
                ..Default::default()
            }),
        )
    });
    for report in [&refused, &short] {
        assert!(report.end_cover().is_none());
        assert_eq!(report.attempts()[0].evolution().segments().count(), 15);
    }
    let last = refused.attempts()[0].evolution().steps()[15].native();
    assert_eq!(last.attempts().len(), 1);
    assert_eq!(last.segments().len(), 0);
    assert!(last.attempts()[0].report().end_enclosure().is_some());
    assert!(
        matches!(
            refused.status(),
            ReachabilityStatus::Stopped(ReachabilityFailure::Evolution {
                attempt: 0,
                reason: EvolutionFailure::Field(FieldError::Expression(
                    ExpressionError::StorageUnavailable
                ))
            })
        ),
        "{:?}",
        refused.status()
    );
    assert!(matches!(
        short.status(),
        ReachabilityStatus::Stopped(ReachabilityFailure::Evolution {
            attempt: 0,
            reason: EvolutionFailure::Field(FieldError::Expression(ExpressionError::SizeExhausted))
        })
    ));
}
