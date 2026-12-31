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
