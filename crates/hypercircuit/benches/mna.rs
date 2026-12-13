//! Time real MNA assembly and replay, circuit lowering, electrothermal construction and switch reports.

use std::hint::black_box;
use std::time::Instant;

use hypercircuit::{
    AdapterKind, BranchId, Circuit, CircuitId, ComponentId, LinearMnaSystem, LinearStamp, Net,
    NetId, Real, TransientPolicy,
};

/// Run five fixed workloads. The driven node has voltage 5 and source current −36.
/// The coupled resistor has R(T) = 110 and dissipates 990 at current 3.
fn main() {
    let node = NetId::new("vout").unwrap();
    let stamps = vec![
        LinearStamp::VoltageSource {
            component: ComponentId::new("v1").unwrap(),
            branch: BranchId::new("iv1").unwrap(),
            pos: Some(node.clone()),
            neg: None,
            voltage: Real::from(5),
        },
        LinearStamp::Conductance {
            component: ComponentId::new("r1").unwrap(),
            part: None,
            pos: Some(node.clone()),
            neg: None,
            conductance: Real::from(2),
        },
        LinearStamp::Companion {
            component: ComponentId::new("c1-companion").unwrap(),
            pos: Some(node.clone()),
            neg: None,
            conductance: Real::from(4),
            history_current: Real::from(6),
        },
    ];
    let iterations = 100_000_u32;
    let started = Instant::now();
    let mut accepted = 0_usize;

    for _ in 0..iterations {
        let system = LinearMnaSystem::from_stamps(vec![node.clone()], black_box(&stamps)).unwrap();
        let replay = system
            .replay_candidate(&[Real::from(5), Real::from(-36)])
            .unwrap();
        assert!(replay.accepted);
        accepted += 1;
    }

    let elapsed = started.elapsed();
    println!(
        "mna_stamp_and_replay: {iterations} iterations in {elapsed:?} ({:?}/iter), accepted={accepted}",
        elapsed / iterations
    );

    let multi_nodes = (0..16)
        .map(|index| NetId::new(format!("n{index}")).unwrap())
        .collect::<Vec<_>>();
    let mut multi_stamps = Vec::new();
    for index in 0..15 {
        multi_stamps.push(LinearStamp::Conductance {
            component: ComponentId::new(format!("r{index}")).unwrap(),
            part: None,
            pos: Some(multi_nodes[index].clone()),
            neg: Some(multi_nodes[index + 1].clone()),
            conductance: Real::from(index as i32 + 1),
        });
        multi_stamps.push(LinearStamp::Companion {
            component: ComponentId::new(format!("c{index}")).unwrap(),
            pos: Some(multi_nodes[index].clone()),
            neg: None,
            conductance: Real::from(index as i32 + 2),
            history_current: Real::from(index as i32),
        });
    }
    let multi_iterations = 20_000_u32;
    let started = Instant::now();
    let mut multi_checksum = 0_usize;
    for _ in 0..multi_iterations {
        let system =
            LinearMnaSystem::from_stamps(multi_nodes.clone(), black_box(&multi_stamps)).unwrap();
        assert_eq!((system.matrix.len(), system.unknowns.len()), (16, 16));
        multi_checksum += black_box(system.unknowns.len());
    }
    let elapsed = started.elapsed();
    println!(
        "multi_node_assembly: {multi_iterations} iterations in {elapsed:?} ({:?}/iter), checksum={multi_checksum}",
        elapsed / multi_iterations
    );

    let circuit = Circuit::new(
        CircuitId::new("bench").unwrap(),
        TransientPolicy::Static,
        AdapterKind::Dc,
    )
    .with_net(Net {
        id: node.clone(),
        is_ground: false,
    })
    .with_stamp(stamps[0].clone())
    .with_stamp(stamps[1].clone());
    let started = Instant::now();
    let mut carrier_checksum = 0_usize;
    for _ in 0..iterations {
        let system = black_box(&circuit).linear_mna_system().unwrap();
        assert_eq!((system.matrix.len(), system.unknowns.len()), (2, 2));
        carrier_checksum += black_box(system.unknowns.len());
    }
    let elapsed = started.elapsed();
    println!(
        "circuit_carrier_lowering: {iterations} iterations in {elapsed:?} ({:?}/iter), checksum={carrier_checksum}",
        elapsed / iterations
    );

    let started = Instant::now();
    let mut coupling_checksum = 0_usize;
    for _ in 0..iterations {
        let report = hypercircuit::ElectrothermalRcReport::replay(
            ComponentId::new("r1").unwrap(),
            Real::from(10),
            Real::from(2),
            Real::from(305),
            Real::from(300),
            Real::from(3),
            "hyperphysics:thermal/r1",
        )
        .unwrap();
        assert_eq!(report.joule_heating, Real::from(990));
        coupling_checksum += format!("{:?}", report.joule_heating).len();
        coupling_checksum += report.residual_block.residuals.len();
    }
    let elapsed = started.elapsed();
    println!(
        "electrothermal_rc_replay: {iterations} iterations in {elapsed:?} ({:?}/iter), checksum={coupling_checksum}",
        elapsed / iterations
    );

    let started = Instant::now();
    let mut nonlinear_checksum = 0_usize;
    for _ in 0..iterations {
        let report = hypercircuit::NonlinearDeviceReport::switch(
            ComponentId::new("sw1").unwrap(),
            hypercircuit::EventPolicy::ExactReplayRequired,
            hypercircuit::SwitchState::Proposed,
        );
        nonlinear_checksum += format!("{:?}", report.kind).len();
        nonlinear_checksum += report.event_policy.is_some() as usize;
    }
    let elapsed = started.elapsed();
    println!(
        "nonlinear_event_report: {iterations} iterations in {elapsed:?} ({:?}/iter), checksum={nonlinear_checksum}",
        elapsed / iterations
    );
}
