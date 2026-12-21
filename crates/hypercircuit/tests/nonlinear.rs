//! Exact MNA region selection, shared-boundary evidence and Shockley proposal replay.
use std::cmp::Ordering;
use std::collections::BTreeMap;

use hypercircuit::{
    AdapterKind, Circuit, CircuitId, CircuitInstance, CircuitInstanceId, CircuitParameter,
    ComponentId, DeviceModel, DeviceModelId, DeviceModelKind, DevicePin, DiodeNewtonPolicy,
    DiodeNewtonStatus, LinearStamp, Net, NetId, PiecewiseLinearDevice, PiecewiseLinearSegment,
    PiecewiseLinearSolveError, PinBinding, PinElectricalKind, PinRef, Real, TransientPolicy,
    solve_piecewise_linear,
};
use hyperlimit::compare_reals;

/// Require a decided numerical comparison under the circuit’s strict policy.
fn real_order(left: &Real, right: &Real) -> Ordering {
    compare_reals(left, right, hyperlimit::PredicatePolicy::STRICT)
        .value()
        .expect("test comparison must be decided by the centralized predicate policy")
}

/// Drive a grounded two-segment device with an exact integer current.
fn fixture(current: i64) -> (NetId, Vec<LinearStamp>, PiecewiseLinearDevice) {
    let output = NetId::new("OUT").unwrap();
    let source = LinearStamp::CurrentSource {
        component: ComponentId::new("I1").unwrap(),
        pos: None,
        neg: Some(output.clone()),
        current: Real::from(current),
    };
    let device = PiecewiseLinearDevice {
        component: ComponentId::new("PWL1").unwrap(),
        pos: Some(output.clone()),
        neg: None,
        segments: vec![
            PiecewiseLinearSegment {
                lower: Real::zero(),
                upper: Real::one(),
                slope: Real::one(),
                intercept: Real::zero(),
            },
            PiecewiseLinearSegment {
                lower: Real::one(),
                upper: Real::from(10),
                slope: Real::from(2),
                intercept: Real::from(-1),
            },
        ],
    };
    (output, vec![source], device)
}

/// Inject three units of current and require the unique admissible v=2 region.
#[test]
fn exact_piecewise_linear_solver_enumerates_to_the_consistent_region() {
    let (output, stamps, device) = fixture(3);
    let report = solve_piecewise_linear(vec![output], &stamps, &[device], 2).unwrap();
    assert_eq!(report.active_segments, vec![1]);
    assert_eq!(report.candidates_tried, 2);
    assert_eq!(report.solution.candidate[0], Real::from(2));
    assert!(report.solution.replay.accepted);
}

/// Both closed segments contain the same v=1 boundary equilibrium.
#[test]
fn exact_piecewise_linear_solver_reports_shared_boundary_regions() {
    let (output, stamps, device) = fixture(1);
    let report = solve_piecewise_linear(vec![output], &stamps, &[device], 2).unwrap();
    assert_eq!(report.solution.candidate[0], Real::one());
    assert_eq!(report.alternative_regions, 1);
}

/// Reject both segment choices when the caller permits only one combination.
#[test]
fn exact_piecewise_linear_solver_enforces_enumeration_limit() {
    let (output, stamps, device) = fixture(3);
    assert!(matches!(
        solve_piecewise_linear(vec![output], &stamps, &[device], 1),
        Err(PiecewiseLinearSolveError::CombinationLimit {
            required: 2,
            maximum: 1
        })
    ));
}

/// Create two required passive pins in terminal order.
fn two_terminal_pins(first: &str, second: &str) -> Vec<DevicePin> {
    [first, second]
        .into_iter()
        .map(|name| DevicePin {
            pin: PinRef::new(name).unwrap(),
            kind: PinElectricalKind::Passive,
            optional: false,
        })
        .collect()
}

/// Retain an exact test value with the declared units and test provenance.
fn parameter(name: &str, value: Real, unit: &str) -> CircuitParameter {
    CircuitParameter {
        name: name.into(),
        value,
        unit: unit.into(),
        source: "test".into(),
    }
}

/// Build a 1 V resistor-fed Shockley diode for true-law current replay.
fn shockley_dc_fixture() -> Circuit {
    let ground = NetId::new("GND").unwrap();
    let supply = NetId::new("SUPPLY").unwrap();
    let output = NetId::new("OUT").unwrap();
    let voltage_model = DeviceModelId::new("voltage").unwrap();
    let resistor_model = DeviceModelId::new("resistor").unwrap();
    let diode_model = DeviceModelId::new("diode").unwrap();
    Circuit::new(
        CircuitId::new("shockley-dc").unwrap(),
        TransientPolicy::Static,
        AdapterKind::Dc,
    )
    .with_net(Net {
        id: ground.clone(),
        is_ground: true,
    })
    .with_net(Net {
        id: supply.clone(),
        is_ground: false,
    })
    .with_net(Net {
        id: output.clone(),
        is_ground: false,
    })
    .with_device_model(DeviceModel {
        id: voltage_model.clone(),
        kind: DeviceModelKind::VoltageSource,
        pins: two_terminal_pins("+", "-"),
        parameters: vec![parameter("voltage", Real::one(), "volt")],
    })
    .with_device_model(DeviceModel {
        id: resistor_model.clone(),
        kind: DeviceModelKind::Resistor,
        pins: two_terminal_pins("1", "2"),
        parameters: vec![parameter("resistance", Real::one(), "ohm")],
    })
    .with_device_model(DeviceModel {
        id: diode_model.clone(),
        kind: DeviceModelKind::Diode,
        pins: two_terminal_pins("A", "K"),
        parameters: vec![
            parameter(
                "saturation_current",
                (Real::one() / Real::from(10)).unwrap(),
                "ampere",
            ),
            parameter(
                "thermal_voltage",
                (Real::one() / Real::from(2)).unwrap(),
                "volt",
            ),
        ],
    })
    .with_instance(CircuitInstance {
        id: CircuitInstanceId::new("V1").unwrap(),
        component: ComponentId::new("V1").unwrap(),
        part: None,
        model: voltage_model,
        pins: vec![
            PinBinding {
                pin: PinRef::new("+").unwrap(),
                net: supply.clone(),
            },
            PinBinding {
                pin: PinRef::new("-").unwrap(),
                net: ground.clone(),
            },
        ],
        parameters: Vec::new(),
    })
    .with_instance(CircuitInstance {
        id: CircuitInstanceId::new("R1").unwrap(),
        component: ComponentId::new("R1").unwrap(),
        part: None,
        model: resistor_model,
        pins: vec![
            PinBinding {
                pin: PinRef::new("1").unwrap(),
                net: supply,
            },
            PinBinding {
                pin: PinRef::new("2").unwrap(),
                net: output.clone(),
            },
        ],
        parameters: Vec::new(),
    })
    .with_instance(CircuitInstance {
        id: CircuitInstanceId::new("D1").unwrap(),
        component: ComponentId::new("D1").unwrap(),
        part: None,
        model: diode_model,
        pins: vec![
            PinBinding {
                pin: PinRef::new("A").unwrap(),
                net: output,
            },
            PinBinding {
                pin: PinRef::new("K").unwrap(),
                net: ground,
            },
        ],
        parameters: Vec::new(),
    })
}

/// Check each linear proposal and convergence against the retained diode law.
#[test]
fn shockley_newton_uses_lossy_proposals_but_exact_true_law_replay() {
    let circuit = shockley_dc_fixture();
    let tolerance = (Real::one() / Real::from(100_000_000)).unwrap();
    let report = circuit
        .solve_diode_dc(
            &DiodeNewtonPolicy {
                maximum_iterations: 32,
                voltage_tolerance: tolerance.clone(),
                current_tolerance: tolerance,
                damping: Real::one(),
            },
            &BTreeMap::new(),
        )
        .unwrap();
    assert_eq!(report.status, DiodeNewtonStatus::Converged);
    assert!(report.used_lossy_linearization);
    assert!(report.replay.accepted);
    assert!(!report.iterations.is_empty());
    assert!(
        report
            .iterations
            .iter()
            .all(|iteration| iteration.linear_proposal_replay_accepted
                && iteration.linearizations.len() == 1)
    );
    let output = report.net_voltage(&NetId::new("OUT").unwrap()).unwrap();
    assert_eq!(real_order(output, &Real::zero()), Ordering::Greater);
    assert_eq!(real_order(output, &Real::one()), Ordering::Less);
    assert!(output.to_f64_lossy().is_some());
    let mut incomplete = report;
    incomplete.candidate.clear();
    assert!(
        incomplete
            .net_voltage(&NetId::new("OUT").unwrap())
            .is_none()
    );
}

/// Keep the accepted linear proposal when one step cannot certify nonlinear convergence.
#[test]
fn shockley_newton_returns_an_audited_iteration_limit() {
    let tiny = (Real::one() / Real::from(1_000_000_000_000_u64)).unwrap();
    let report = shockley_dc_fixture()
        .solve_diode_dc(
            &DiodeNewtonPolicy {
                maximum_iterations: 1,
                voltage_tolerance: tiny.clone(),
                current_tolerance: tiny,
                damping: Real::one(),
            },
            &BTreeMap::new(),
        )
        .unwrap();
    assert_eq!(report.status, DiodeNewtonStatus::IterationLimit);
    assert_eq!(report.iterations.len(), 1);
    assert!(report.iterations[0].linear_proposal_replay_accepted);
}

/// Round-trip the retained diode model through the interchange schema.
#[cfg(feature = "interchange")]
#[test]
fn retained_diode_model_round_trips_through_semantic_json() {
    let document = hypercircuit::SemanticDocument::new(shockley_dc_fixture(), None).unwrap();
    let json = document.to_json_pretty().unwrap();
    assert!(json.contains("\"Diode\""));
    assert_eq!(
        hypercircuit::SemanticDocument::from_json(&json).unwrap(),
        document
    );
}

/// At injected current 1, i=v gives v=1 and i=4-v gives v=3.
/// Each voltage lies strictly inside its own segment.
#[test]
fn different_equilibria_are_not_shared_boundary_regions() {
    let (node, stamps, mut device) = fixture(1);
    device.segments[0].upper = Real::from(2);
    device.segments[1] = PiecewiseLinearSegment {
        lower: Real::from(2),
        upper: Real::from(4),
        slope: Real::from(-1),
        intercept: Real::from(4),
    };
    for expected in [1, 3] {
        let report =
            solve_piecewise_linear(vec![node.clone()], &stamps, &[device.clone()], 2).unwrap();
        assert_eq!(report.solution.candidate, vec![Real::from(expected)]);
        assert_eq!(report.alternative_regions, 0);
        assert_eq!(report.distinct_state_regions, 1);
        assert_eq!(report.singular_regions, 0);
        device.segments.reverse();
    }
}

/// A stamp on an undeclared net fails at assembly before a region voltage exists.
#[test]
fn absent_terminal_preserves_the_assembly_cause() {
    let (_, stamps, device) = fixture(1);
    let err = solve_piecewise_linear(vec![], &stamps, &[device], 2).unwrap_err();
    assert_eq!(
        std::error::Error::source(&err)
            .and_then(|cause| cause.downcast_ref::<hypercircuit::CircuitError>()),
        Some(&hypercircuit::CircuitError::MissingNet)
    );
}

/// Singular region equations cannot prove absence. The first uniquely solvable
/// region remains eligible when another region has a free voltage.
#[test]
fn singular_regions_and_proved_exclusions_are_distinct() {
    let (node, stamps, mut device) = fixture(1);
    device.segments[0].slope = Real::zero();
    device.segments[0].intercept = Real::one();
    let run = |device| solve_piecewise_linear(vec![node.clone()], &stamps, &[device], 2);
    let result = run(device.clone()).unwrap();
    assert_eq!((result.candidates_tried, result.singular_regions), (2, 1));
    device.segments.truncate(1);
    assert_eq!(
        run(device.clone()).unwrap_err(),
        PiecewiseLinearSolveError::LinearRegion {
            ordinal: 0,
            cause: hypercircuit::CircuitError::SingularLinearSystem
        }
    );
    device.segments[0].slope = Real::one();
    device.segments[0].intercept = Real::from(3);
    assert_eq!(
        run(device).unwrap_err(),
        PiecewiseLinearSolveError::NoConsistentRegion
    );
}

/// Two regions per device can exceed the platform's representable product,
/// even when each individual segment table is small.
#[test]
fn region_count_overflow_terminates_before_enumeration() {
    let (_, _, device) = fixture(1);
    let devices = vec![device; usize::BITS as usize];
    assert_eq!(
        solve_piecewise_linear(vec![], &[], &devices, usize::MAX).unwrap_err(),
        PiecewiseLinearSolveError::CombinationCountOverflow
    );
}

/// Exact angle-addition identity whose zero sign remains undecided by the strict policy.
fn angle_addition_zero() -> Real {
    let x = Real::e();
    let one = Real::one();
    (&x + &one).sin() - x.clone().sin() * one.clone().cos() - x.cos() * one.sin()
}

/// A strict comparison of the angle-addition zero is undecided. A second
/// device outside its interval can nevertheless exclude the same region.
#[test]
fn uncertain_region_membership_needs_an_independent_exclusion() {
    let hidden = angle_addition_zero();
    assert!(
        compare_reals(&hidden, &Real::zero(), hyperlimit::PredicatePolicy::STRICT)
            .value()
            .is_none()
    );
    let (node, stamps, mut device) = fixture(0);
    device.segments.truncate(1);
    device.segments[0].lower = hidden.clone();
    let err = PiecewiseLinearSolveError::IndeterminateInterval(device.component.clone());
    assert_eq!(
        solve_piecewise_linear(vec![node.clone()], &stamps, &[device.clone()], 1).unwrap_err(),
        err
    );
    let mut outside = device.clone();
    outside.component = ComponentId::new("other").unwrap();
    outside.segments[0].lower = Real::one();
    for devices in [[device.clone(), outside.clone()], [outside, device.clone()]] {
        assert_eq!(
            solve_piecewise_linear(vec![node.clone()], &stamps, &devices, 1).unwrap_err(),
            PiecewiseLinearSolveError::NoConsistentRegion
        );
    }
    device.segments[0].upper = Real::zero();
    assert_eq!(
        solve_piecewise_linear(vec![node], &stamps, &[device], 1).unwrap_err(),
        err
    );
}

/// The raw diode solver keys voltages by component identity and must retain
/// a separate diagnostic for undecided physical or policy parameters.
#[test]
fn diode_input_preserves_identity_and_undecided_comparisons() {
    use hypercircuit::{DiodeNewtonSolveError, ShockleyDiode, solve_shockley_diode_newton};
    let id = ComponentId::new("D").unwrap();
    let diode = ShockleyDiode {
        component: id.clone(),
        anode: None,
        cathode: None,
        saturation_current: Real::one(),
        thermal_voltage: Real::one(),
    };
    let cause = hypercircuit::CircuitError::UnknownResidual;
    let err = DiodeNewtonSolveError::Mna(cause.clone());
    assert_eq!(
        std::error::Error::source(&err).and_then(|e| e.downcast_ref()),
        Some(&cause)
    );
    let policy = DiodeNewtonPolicy::default();
    assert!(matches!(
        solve_shockley_diode_newton(
            vec![],
            &[],
            &[diode.clone(), diode.clone()],
            &policy,
            &BTreeMap::new()
        ),
        Err(DiodeNewtonSolveError::InvalidDiode(_))
    ));
    let mut uncertain = diode.clone();
    uncertain.thermal_voltage = angle_addition_zero();
    assert_eq!(
        uncertain.linearize_at(&Real::zero()).unwrap_err(),
        DiodeNewtonSolveError::IndeterminateComparison
    );
    let policy = DiodeNewtonPolicy {
        damping: angle_addition_zero(),
        ..policy
    };
    assert_eq!(
        solve_shockley_diode_newton(vec![], &[], &[diode], &policy, &BTreeMap::new()).unwrap_err(),
        DiodeNewtonSolveError::IndeterminateComparison
    );
}

/// An optional missing anode must never shift the cathode and an auxiliary pin
/// into the two-terminal law. A bound third pin also needs its own model.
#[test]
fn diode_pins_cannot_change_role_when_an_optional_binding_is_missing() {
    let mut circuit = shockley_dc_fixture();
    let model = circuit
        .device_models
        .iter_mut()
        .find(|m| m.kind == DeviceModelKind::Diode)
        .unwrap();
    model.pins[0].optional = true;
    model.pins.push(DevicePin {
        pin: PinRef::new("aux").unwrap(),
        kind: PinElectricalKind::Passive,
        optional: true,
    });
    let instance = circuit
        .instances
        .iter_mut()
        .find(|i| i.model == model.id)
        .unwrap();
    instance.pins.push(PinBinding {
        pin: PinRef::new("aux").unwrap(),
        net: NetId::new("GND").unwrap(),
    });
    let component = instance.component.clone();
    for remove_anode in [false, true] {
        if remove_anode {
            circuit
                .instances
                .iter_mut()
                .find(|i| i.component == component)
                .unwrap()
                .pins
                .remove(0);
        }
        assert!(circuit.validate().is_valid());
        assert_eq!(
            circuit.shockley_diodes().unwrap_err(),
            hypercircuit::DiodeNewtonSolveError::InvalidDiode(component.clone())
        );
    }
}

/// At normalized voltage 2^-54, exp(u) rounds to one but exp(u)-1 rounds
/// to u. The imported tangent must still carry the small nonzero current.
#[test]
fn diode_proposal_retains_small_signal_current_at_its_anchor() {
    let diode = hypercircuit::ShockleyDiode {
        component: ComponentId::new("D").unwrap(),
        anode: None,
        cathode: None,
        saturation_current: Real::one(),
        thermal_voltage: Real::one(),
    };
    let u = (Real::one() / Real::from(1_u64 << 54)).unwrap();
    for voltage in [u.clone(), -u] {
        let tangent = diode.linearize_at(&voltage).unwrap();
        assert_eq!(
            &tangent.conductance * &voltage + tangent.current_intercept,
            voltage
        );
    }
}

/// Both affine laws admit a solution strictly between -1 and 1. Classifying
/// the overlapping regions requires equality of the solutions themselves.
#[test]
fn overlapping_regions_require_decided_state_equality() {
    let (node, stamps, mut device) = fixture(0);
    let segment = PiecewiseLinearSegment {
        lower: Real::from(-1),
        upper: Real::one(),
        slope: Real::one(),
        intercept: Real::zero(),
    };
    device.segments = vec![segment.clone(), segment];
    device.segments[1].intercept = angle_addition_zero();
    assert_eq!(
        solve_piecewise_linear(vec![node], &stamps, &[device], 2).unwrap_err(),
        PiecewiseLinearSolveError::IndeterminateStateEquality
    );
}

/// A single grounded junction has zero proposal intercept at these
/// anchors. Half damping leaves ±2⁻ⁿ even if the proposal saw signed
/// zero. Its only KCL term is exp(x) − 1. For |x| ≤ 1/2, the Taylor
/// tail after x²/2 has magnitude at most |x|³/(6(1 − |x|/4)) < x²/4.
#[test]
fn shockley_replay_preserves_tiny_signed_currents_through_ac_promotion() {
    use hypercircuit::{
        AcOperatingPoint, AcOperatingPointProvenance, ShockleyDiode, solve_shockley_diode_newton,
    };
    use hyperreal::{Rational, RealSign};

    let node = NetId::new("out").unwrap();
    let diode = ShockleyDiode {
        component: ComponentId::new("D").unwrap(),
        anode: Some(node.clone()),
        cathode: None,
        saturation_current: Real::one(),
        thermal_voltage: Real::one(),
    };
    let policy = DiodeNewtonPolicy {
        maximum_iterations: 1,
        damping: (Real::one() / Real::from(2)).unwrap(),
        ..Default::default()
    };
    for n in [64, 1024, 2048, 4096, 16384] {
        let magnitude = Real::from(2).powi_i64(-i64::from(n)).unwrap();
        let m = magnitude.exact_rational_ref().unwrap();
        let q = &(m * m * Rational::fraction(1, 4).unwrap());
        for (voltage, sign) in [
            (magnitude.clone(), RealSign::Positive),
            (-magnitude, RealSign::Negative),
        ] {
            let report = solve_shockley_diode_newton(
                vec![node.clone()],
                &[],
                std::slice::from_ref(&diode),
                &policy,
                &BTreeMap::from([(node.clone(), &voltage * Real::from(2))]),
            )
            .unwrap_or_else(|error| panic!("{sign:?} 2^-{n}: {error:?}"));
            assert_eq!(report.status, DiodeNewtonStatus::Converged);
            assert_eq!(report.net_voltage(&node), Some(&voltage));
            assert!(report.replay.accepted);
            assert!(!report.replay.exact_zero);
            let residual = &report.replay.kcl_residuals[&node];
            assert_eq!(residual.certified_sign_until(-16).sign(), Some(sign));
            let [lo, hi] = residual.certified_rational_interval(-2 * n - 8).unwrap();
            let x = voltage.exact_rational_ref().unwrap();
            assert!(x + q < lo && lo <= hi && hi < x + q * Rational::new(3));
            let point = AcOperatingPoint::from_diode_newton(&report).unwrap();
            assert_eq!(
                point.provenance(),
                &AcOperatingPointProvenance::DiodeNewton {
                    iterations: 1,
                    used_lossy_linearization: true,
                    exact_zero_replay: false,
                }
            );
            assert_eq!(point.current_tolerance(), &policy.current_tolerance);
        }
    }
}
