//! Performance atlas for Hyperphysics: exact simulation steps, contact and
//! collision queries, mass properties and field reports.
//!
//! Covers velocity-first symplectic Euler replay over the horizon and over
//! body count (spring chains), force accumulation, certified point-mass flow
//! (with `certified-flow`), all-pairs AABB contact classification, exact GJK
//! on convex polytopes, near-touching contact and collision gaps, uniform
//! density mass properties of closed meshes (direct and through Hypermesh),
//! lumped RC thermal stepping, fluid particle totals, vat-photopolymer cure
//! margins near the threshold, layered Beer-Lambert transmittance and
//! material-property resolution.
//!
//! Axes: steps (horizon), body count, contribution count, vertex count,
//! triangle count, particle count, slab count, assertion count and distance
//! to contact or threshold (`2^-k`). Input kinds are scalar representations
//! (integer, binary64, rational, irrational) and configurations (separated,
//! overlapping, touching, near-touching).
//!
//! Resource readers inspect the retained result after the measured call.
//! Scalar readers sum expression nodes across their selected coordinates and
//! report maximum depth and payload bits. Each walk allows up to 2^20 nodes.
//! Contact collections, meshes, mass certificates and property reports use
//! contact, triangle or source counts for nodes. GJK uses support queries,
//! iterations and squared-distance width. Flow counts segments and attempts.
//! A successful binary64 display is a terminal view of selected exact outputs.
//!
//! Run through `scripts/perf-atlas/run.sh`, or directly:
//! `cargo run --release -p hyperphysics --all-features --example perf_atlas -- --out atlas.json [--quick] [--resources]`.
use hyperlimit::PredicatePolicy;
use hyperphysics::{
    AabbContactReport3, AxisAlignedBox3, BeerLambertSlabReport, ClosedTriangleMesh3,
    ContactClassification, CureStatus, ExactSupportMap3, ExposureMode, FluidFixture3,
    FluidMaterial, FluidParticle3, FluidParticleTotals3, FluidPolicy, FluidReportStatus,
    ForceAccumulator3, ForceContribution3, GjkClassification3, GjkQueryReport3,
    LumpedRcThermalStepReport, LumpedThermalNode, MassPropertyReport3, MaterialAssertion,
    MaterialPropertyGraph, MaterialPropertyKind, MaterialState, OpticalMedium,
    PhotochemicalConcentrations, PhysicsResult, PropertyResolutionStatus, PropertyValue, Real,
    ResolvedPropertyReport, SourceSpec, StepReplayReport3, SymmetricInertia3, Triangle3,
    VatPhotopolymerWorkingCurve, Vector3, WorkingCurveReport, gjk_query_3d,
    triangle_mesh_uniform_density_mass_properties,
};
use hyperreal::Rational;
use perf_atlas::{Atlas, Checked, Rng, Shape, Shaped, ladder, powers_of_two};

/// Heap accounting for `--resources` runs; only this atlas binary installs it.
#[global_allocator]
static ALLOCATOR: perf_atlas::CountingAllocator = perf_atlas::CountingAllocator;

/// Lift a signed integer to an exact fixture scalar.
fn int(value: i64) -> Real {
    Real::from(value)
}

/// Construct a reduced rational fixture value. The supplied denominator must be nonzero.
fn frac(numerator: i64, denominator: u64) -> Real {
    Real::new(Rational::fraction(numerator, denominator).expect("nonzero denominator"))
}

/// Lift the finite binary64 input with its exact dyadic value.
fn dyadic(value: f64) -> Real {
    Real::try_from(value).expect("finite input")
}

/// Construct the exact nonnegative square root of a nonnegative fixture integer.
fn sqrt(value: i64) -> Real {
    int(value).sqrt().expect("nonnegative radicand")
}

/// `2^-k` as an exact real.
fn pow2_neg(k: u32) -> Real {
    let mut out = Real::one();
    let mut left = k;
    while left > 0 {
        let step = left.min(62);
        out = (out / int(1 << step)).expect("nonzero power of two");
        left -= step;
    }
    out
}

/// Assemble exact Cartesian components in the order consumed by the physics kernels.
fn v3(x: Real, y: Real, z: Real) -> Vector3 {
    Vector3::new([x, y, z])
}

/// Build fixture coordinates from a finite small seed. Integer seeds round to the
/// nearest integer, binary64 seeds retain their exact bits, and rational seeds
/// round on a grid with a sampled denominator from 1024 to 2048. Irrational
/// seeds add sqrt(2) to the rounded integer. Unknown label prefixes panic.
fn scalar(kind: &str, value: f64, rng: &mut Rng) -> Real {
    match kind {
        k if k.starts_with("integer") => int(value.round() as i64),
        k if k.starts_with("binary64") => dyadic(value),
        k if k.starts_with("rational") => {
            let q = rng.range(1 << 10, 1 << 11);
            frac((value * q as f64).round() as i64, q as u64)
        }
        k if k.starts_with("irrational") => int(value.round() as i64) + sqrt(2),
        other => unreachable!("unknown scalar kind {other}"),
    }
}

// ------------------------------------------------------------------ shapes

/// Sum per-scalar node counts and take maximum depth and payload bits. An incomplete walk yields no shape.
fn reals_shape<'a>(values: impl IntoIterator<Item = &'a Real>) -> Option<Shape> {
    perf_atlas::Shape::from_scalars(values, 1 << 20, perf_atlas::ScalarNodes::Sum)
}

/// Request a lossy binary64 view of each selected scalar, stopping on conversion failure.
fn displayed<'a>(values: impl IntoIterator<Item = &'a Real>) -> bool {
    values
        .into_iter()
        .all(|value| value.to_f64_lossy().is_some())
}

/// Borrow the three exact components in XYZ order.
fn vector_reals(v: &Vector3) -> [&Real; 3] {
    [&v[0], &v[1], &v[2]]
}

/// Select proposed position, velocity and kinetic energy from one replay.
fn step_reals(report: &StepReplayReport3) -> impl Iterator<Item = &Real> {
    vector_reals(&report.proposed_position)
        .into_iter()
        .chain(vector_reals(&report.proposed_velocity))
        .chain([&report.diagnostics.kinetic_energy])
}

/// Measure the proposed state and kinetic energy of a successful step.
fn step_shape(result: &PhysicsResult<StepReplayReport3>) -> Option<Shape> {
    reals_shape(step_reals(result.as_ref().ok()?))
}

/// Accumulate state and energy scalar graphs over all returned replays.
fn steps_shape(result: &PhysicsResult<Vec<StepReplayReport3>>) -> Option<Shape> {
    reals_shape(result.as_ref().ok()?.iter().flat_map(step_reals))
}

/// Measure the three scalar graphs when the vector is available.
fn vector_shape(v: &Option<Vector3>) -> Option<Shape> {
    let v = v.as_ref()?;
    reals_shape(vector_reals(v))
}

/// Count touching and intersecting reports and measure overlap values from every report.
fn contacts_shape(result: &PhysicsResult<Vec<AabbContactReport3>>) -> Option<Shape> {
    let reports = result.as_ref().ok()?;
    let contacts = reports
        .iter()
        .filter(|r| {
            matches!(
                r.classification,
                ContactClassification::Touching | ContactClassification::Intersecting
            )
        })
        .count();
    Some(Shape {
        nodes: contacts as u64,
        ..reals_shape(reports.iter().flat_map(|r| &r.overlaps))?
    })
}

/// Report support-query and iteration counts with the width of the optional squared distance.
fn gjk_shape(result: &Checked<GjkQueryReport3>) -> Option<Shape> {
    let report = result.as_ref().ok()?;
    Some(Shape {
        nodes: report.support_queries as u64,
        depth: report.iterations as u64,
        bits: reals_shape(report.squared_distance.iter())?.bits,
    })
}

/// Borrow each distinct entry of a symmetric tensor in diagonal then off-diagonal order.
fn tensor_reals(tensor: &SymmetricInertia3) -> [&Real; 6] {
    [
        &tensor.xx, &tensor.yy, &tensor.zz, &tensor.xy, &tensor.xz, &tensor.yz,
    ]
}

/// Select all scalar fields of the mass report, including both reference frames for inertia.
fn mass_reals(report: &MassPropertyReport3) -> impl Iterator<Item = &Real> {
    [
        &report.density,
        &report.volume,
        &report.signed_volume,
        &report.mass,
    ]
    .into_iter()
    .chain(vector_reals(&report.center_of_mass))
    .chain(tensor_reals(&report.inertia_about_origin))
    .chain(tensor_reals(&report.inertia_about_center_of_mass))
}

/// Count certificate facets and measure the maximum scalar depth and width.
fn mass_shape(result: &PhysicsResult<MassPropertyReport3>) -> Option<Shape> {
    let report = result.as_ref().ok()?;
    Some(Shape {
        nodes: report.certificate.triangle_count as u64,
        ..reals_shape(mass_reals(report))?
    })
}

/// Return the validated soup itself so its position and triangle buffers remain live for heap measurement.
fn validated_soup(
    mesh: &ClosedTriangleMesh3,
) -> Shaped<hypermesh::HypermeshResult<hypermesh::TriangleMesh>> {
    Shaped::new(mesh.to_hypermesh_exact(), |result| {
        let mesh = result.as_ref().ok()?;
        Some(Shape {
            nodes: mesh.triangles.len() as u64,
            ..reals_shape(mesh.positions.iter().flat_map(|p| [&p.x, &p.y, &p.z]))?
        })
    })
}

/// Measure the returned temperature and net heat rate.
fn thermal_shape(result: &PhysicsResult<LumpedRcThermalStepReport>) -> Option<Shape> {
    let report = result.as_ref().ok()?;
    reals_shape([&report.next_temperature, &report.net_heat_rate])
}

/// Measure a single successful scalar result.
fn real_shape(result: &Checked<Real>) -> Option<Shape> {
    reals_shape([result.as_ref().ok()?])
}

/// Measure cure depth and any retained decision margin.
fn cure_shape(result: &Checked<WorkingCurveReport>) -> Option<Shape> {
    let report = result.as_ref().ok()?;
    reals_shape(
        [&report.cure_depth]
            .into_iter()
            .chain(&report.decision.margin),
    )
}

// ------------------------------------------------------------- integration

/// Force laws and time-step choices registered for the single-body horizon sweep.
const STEP_KINDS: [&str; 4] = [
    "constant force, dyadic dt",
    "spring, dyadic dt",
    "spring, rational dt",
    "damped spring, rational dt",
];

/// Initial state and fixed coefficients for repeated velocity-first Euler updates.
struct Oscillator {
    /// Positive inertial mass in the replay.
    mass: Real,
    /// Positive fixed time step.
    dt: Real,
    /// Multiplier of negative displacement in the spring force.
    stiffness: Real,
    /// Multiplier of negative velocity in the damping force.
    damping: Real,
    /// Starting Cartesian position.
    position: Vector3,
    /// Starting Cartesian velocity.
    velocity: Vector3,
    /// Requested horizon in time steps.
    steps: usize,
    /// Select constant downward force in place of the spring and damper.
    constant: bool,
}

/// Start mass two at (1, −2, 3) with velocity (0, 1, 0). The label selects
/// gravity or a spring and optional damping, and a time step of 1/16 or 1/10.
fn oscillator(kind: &str, steps: usize) -> Oscillator {
    let rational = kind.ends_with("rational dt");
    Oscillator {
        mass: int(2),
        dt: if rational { frac(1, 10) } else { pow2_neg(4) },
        stiffness: if kind.starts_with("constant") {
            Real::zero()
        } else {
            int(3)
        },
        damping: if kind.starts_with("damped") {
            frac(1, 7)
        } else {
            Real::zero()
        },
        position: v3(int(1), int(-2), int(3)),
        velocity: v3(Real::zero(), int(1), Real::zero()),
        steps,
        constant: kind.starts_with("constant"),
    }
}

/// One explicit exact step: spring and damping forces from the current state,
/// accumulated exactly, then the crate's symplectic Euler replay.
fn step(o: &Oscillator, position: Vector3, velocity: Vector3) -> PhysicsResult<StepReplayReport3> {
    let mut forces = ForceAccumulator3::default();
    if o.constant {
        forces.push(ForceContribution3 {
            source: "gravity".into(),
            force: v3(Real::zero(), Real::zero(), int(-20)),
        });
    } else {
        forces.push(ForceContribution3 {
            source: "spring".into(),
            force: position.clone() * &(-o.stiffness.clone()),
        });
        forces.push(ForceContribution3 {
            source: "damper".into(),
            force: velocity.clone() * &(-o.damping.clone()),
        });
    }
    StepReplayReport3::symplectic_euler_replay(
        o.mass.clone(),
        o.dt.clone(),
        position,
        velocity,
        &forces,
    )
}

/// Advance the oscillator from its initial state and retain the final report.
/// A zero count also runs the first step. Any failed replay ends the chain.
fn horizon(o: &Oscillator) -> PhysicsResult<StepReplayReport3> {
    let mut report = step(o, o.position.clone(), o.velocity.clone())?;
    for _ in 1..o.steps {
        report = step(
            o,
            report.proposed_position.clone(),
            report.proposed_velocity.clone(),
        )?;
    }
    Ok(report)
}

/// A chain of unit-mass bodies joined by springs to their neighbours.
struct Chain {
    /// Initial body positions in neighbour order.
    positions: Vec<Vector3>,
    /// Initial velocities in the same order as the positions.
    velocities: Vec<Vector3>,
    /// Common time step of 1/10.
    dt: Real,
}

/// Generate a line of unit masses with perturbed XY positions, X velocities
/// and a shared rational time step. Scalar construction follows the named series.
fn chain(kind: &str, n: usize, rng: &mut Rng) -> Chain {
    let positions = (0..n)
        .map(|i| {
            v3(
                scalar(kind, i as f64 + rng.unit() * 0.25, rng),
                scalar(kind, rng.unit(), rng),
                Real::zero(),
            )
        })
        .collect();
    let velocities = (0..n)
        .map(|_| v3(scalar(kind, rng.unit(), rng), Real::zero(), Real::zero()))
        .collect();
    Chain {
        positions,
        velocities,
        dt: frac(1, 10),
    }
}

/// Advance all bodies synchronously using the previous positions for both
/// spring forces. Return the final reports for at least one step.
fn chain_steps(c: &Chain, steps: usize) -> PhysicsResult<Vec<StepReplayReport3>> {
    let mut positions = c.positions.clone();
    let mut velocities = c.velocities.clone();
    let mut reports = Vec::new();
    for _ in 0..steps.max(1) {
        reports.clear();
        for i in 0..positions.len() {
            let mut forces = ForceAccumulator3::default();
            for j in [i.wrapping_sub(1), i + 1] {
                if let Some(other) = positions.get(j) {
                    forces.push(ForceContribution3 {
                        source: "spring".into(),
                        force: (other - &positions[i]) * &int(4),
                    });
                }
            }
            reports.push(StepReplayReport3::symplectic_euler_replay(
                Real::one(),
                c.dt.clone(),
                positions[i].clone(),
                velocities[i].clone(),
                &forces,
            )?);
        }
        for (i, report) in reports.iter().enumerate() {
            positions[i] = report.proposed_position.clone();
            velocities[i] = report.proposed_velocity.clone();
        }
    }
    Ok(reports)
}

// ----------------------------------------------------------------- contact

/// `n` axis-aligned boxes laid out on a square grid in one configuration.
fn boxes(kind: &str, n: usize) -> Vec<AxisAlignedBox3> {
    let side = (n as f64).sqrt().ceil().max(1.0) as i64;
    let (size, spacing) = match kind {
        "sparse (separated)" => (int(1), int(3)),
        "dense (overlapping)" => (int(4), int(1)),
        "stacked (touching)" => (int(1), int(1)),
        _ => (int(1), int(1) + pow2_neg(40)),
    };
    (0..n as i64)
        .map(|i| {
            let x = int(i % side) * spacing.clone();
            let y = int(i / side) * spacing.clone();
            let min = v3(x.clone(), y.clone(), Real::zero());
            let max = v3(x + size.clone(), y + size.clone(), size.clone());
            AxisAlignedBox3::new(min, max).expect("ordered box")
        })
        .collect()
}

/// Classify each unordered pair once in input order. Propagate the first error
/// and return an empty collection for fewer than two boxes.
fn all_pairs(boxes: &[AxisAlignedBox3]) -> PhysicsResult<Vec<AabbContactReport3>> {
    let mut out = Vec::new();
    for (i, left) in boxes.iter().enumerate() {
        for right in &boxes[i + 1..] {
            out.push(AabbContactReport3::classify(left, right)?);
        }
    }
    Ok(out)
}

/// A frame offset: zero, an irrational `√2`, or `π`.
fn offset(kind: &str) -> Real {
    if kind.contains('√') {
        sqrt(2)
    } else if kind.contains('π') {
        Real::pi()
    } else {
        Real::zero()
    }
}

/// Two unit boxes along x separated by `gap` (negative overlaps).
fn box_pair(kind: &str, gap: Real) -> (AxisAlignedBox3, AxisAlignedBox3) {
    let o = offset(kind);
    let left = AxisAlignedBox3::new(
        v3(o.clone(), o.clone(), o.clone()),
        v3(o.clone() + int(1), o.clone() + int(1), o.clone() + int(1)),
    )
    .expect("ordered box");
    let start = o.clone() + int(1) + gap;
    let right = AxisAlignedBox3::new(
        v3(start.clone(), o.clone(), o.clone()),
        v3(start + int(1), o.clone() + int(1), o + int(1)),
    )
    .expect("ordered box");
    (left, right)
}

/// Keep the strict separation report and propagate shape errors or an unexpected contact.
fn separated_contact(a: &AxisAlignedBox3, b: &AxisAlignedBox3) -> Checked<AabbContactReport3> {
    let report = AabbContactReport3::classify(a, b).map_err(|e| format!("{e:?}"))?;
    if report.classification != ContactClassification::Separated {
        return Err(format!(
            "expected separation, got {:?}",
            report.classification
        ));
    }
    Ok(report)
}

/// A convex polytope with every vertex on a sphere: rational points from the
/// inverse stereographic projection, so the hull is exact and all vertices
/// are extreme. The north pole is always a vertex.
struct Polytope {
    /// Nonempty support candidates, including the north pole.
    vertices: Vec<Vector3>,
}

impl ExactSupportMap3 for Polytope {
    /// Scan all vertices under strict dot-product ordering. A tie retains the
    /// earliest maximum and an unresolved comparison returns an unknown diagnostic.
    fn support_point_exact(&self, direction: &Vector3) -> PhysicsResult<Vector3> {
        let mut best = &self.vertices[0];
        let mut best_dot = best.dot(direction);
        for vertex in &self.vertices[1..] {
            let d = vertex.dot(direction);
            let greater = hyperlimit::compare_reals(&d, &best_dot, PredicatePolicy::STRICT)
                .value()
                .ok_or(hyperphysics::PhysicsError::UnknownDiagnostic)?;
            if greater == std::cmp::Ordering::Greater {
                best = vertex;
                best_dot = d;
            }
        }
        Ok(best.clone())
    }
}

/// Sample distinct lattice pairs for inverse stereographic projection onto the
/// sphere about `centre`. The pole occupies one entry. The radius must be
/// positive and the remaining entries must fit the 8193-by-8193 chart grid.
fn polytope(n: usize, radius: i64, centre: &Vector3, rng: &mut Rng) -> Polytope {
    // This chart has 8193 choices per lattice coordinate, plus the north pole.
    assert!(radius > 0 && n > 0 && n - 1 <= 8193 * 8193);
    let mut sampled = std::collections::BTreeSet::new();
    let mut vertices = vec![v3(
        centre[0].clone(),
        centre[1].clone(),
        centre[2].clone() + int(radius),
    )];
    while vertices.len() < n {
        let pair = (rng.range(-4096, 4096), rng.range(-4096, 4096));
        if !sampled.insert(pair) {
            continue;
        }
        let (u, w) = (frac(pair.0, 1024), frac(pair.1, 1024));
        let s = &u * &u + &w * &w;
        let den = s.clone() + Real::one();
        let point = [u.clone() * int(2), w.clone() * int(2), s - Real::one()]
            .map(|c| (c * int(radius) / den.clone()).expect("positive denominator"));
        let [x, y, z] = point;
        vertices.push(v3(
            centre[0].clone() + x,
            centre[1].clone() + y,
            centre[2].clone() + z,
        ));
    }
    Polytope { vertices }
}

/// A polytope of radius 4 at the origin and an axis-aligned box above it,
/// in one configuration.
fn polytope_and_box(kind: &str, n: usize, rng: &mut Rng) -> (Polytope, AxisAlignedBox3) {
    let p = polytope(n, 4, &v3(Real::zero(), Real::zero(), Real::zero()), rng);
    let bottom = match kind {
        "separated" => int(6),
        "intersecting" => int(2),
        "touching (vertex on face)" => int(4),
        _ => int(4) + pow2_neg(40),
    };
    let b = AxisAlignedBox3::new(
        v3(int(-1), int(-1), bottom.clone()),
        v3(int(1), int(1), bottom + int(2)),
    )
    .expect("ordered box");
    (p, b)
}

/// Run the bounded owner query and require the known closed-set relation.
/// Unexpected or unresolved classifications retain the termination reason in the diagnostic.
fn gjk<A: ExactSupportMap3, B: ExactSupportMap3>(
    a: &A,
    b: &B,
    expected: GjkClassification3,
) -> Checked<GjkQueryReport3> {
    let report = gjk_query_3d(a, b).map_err(|e| format!("{e:?}"))?;
    if report.classification != expected {
        return Err(format!(
            "expected {expected:?}, got {:?} ({:?})",
            report.classification, report.termination
        ));
    }
    Ok(report)
}

// -------------------------------------------------------------------- mass

/// Three coordinate models for a cube and a disjoint integer tetrahedron fixture.
const MESH_KINDS: [&str; 4] = [
    "integer lattice",
    "rational (i/k)",
    "irrational (√2 scale)",
    "tetra soup (integer)",
];

/// The closed surface of a cube subdivided `k` x `k` per face, outward
/// oriented, with lattice coordinates mapped by `coordinate`; or, for the
/// tetra soup kind, `3k^2` disjoint unit tetrahedra.
fn mesh_triangles(kind: &str, k: usize) -> Vec<Triangle3> {
    let k = k.max(1) as i64;
    if kind.starts_with("tetra") {
        let mut out = Vec::new();
        for index in 0..(3 * k * k) {
            let o = index * 2;
            let p = |x: i64, y: i64, z: i64| v3(int(o + x), int(y), int(z));
            let (a, b, c, d) = (p(0, 0, 0), p(1, 0, 0), p(0, 1, 0), p(0, 0, 1));
            out.extend([
                Triangle3::new([a.clone(), d.clone(), c.clone()]),
                Triangle3::new([a.clone(), b.clone(), d.clone()]),
                Triangle3::new([a, c.clone(), b.clone()]),
                Triangle3::new([b, c, d]),
            ]);
        }
        return out;
    }
    let scale = sqrt(2);
    let coordinate = |i: i64| -> Real {
        match kind {
            "integer lattice" => int(i),
            "rational (i/k)" => frac(i, k as u64),
            _ => int(i) * scale.clone(),
        }
    };
    // (fixed axis, fixed value, u axis, v axis): u x v points outward.
    let faces = [
        (2, 0, 1, 0),
        (2, k, 0, 1),
        (1, 0, 0, 2),
        (1, k, 2, 0),
        (0, 0, 2, 1),
        (0, k, 1, 2),
    ];
    let mut out = Vec::with_capacity((12 * k * k) as usize);
    for (axis, value, u, v) in faces {
        let point = |i: i64, j: i64| {
            let mut c = [0i64; 3];
            c[axis] = value;
            c[u] = i;
            c[v] = j;
            v3(coordinate(c[0]), coordinate(c[1]), coordinate(c[2]))
        };
        for i in 0..k {
            for j in 0..k {
                let (p00, p10, p11, p01) = (
                    point(i, j),
                    point(i + 1, j),
                    point(i + 1, j + 1),
                    point(i, j + 1),
                );
                out.push(Triangle3::new([p00.clone(), p10, p11.clone()]));
                out.push(Triangle3::new([p00, p11, p01]));
            }
        }
    }
    out
}

/// Subdivisions per face for a requested triangle count `12 k^2`.
fn subdivisions(triangles: f64) -> usize {
    (triangles / 12.0).sqrt().round().max(1.0) as usize
}

// ------------------------------------------------------------------ fields

/// Prepare a node at 300 with ambient temperature 293 and heat capacity five.
/// Return the node, ambient temperature, resistance, power and time step.
fn rc_node(kind: &str) -> (LumpedThermalNode, Real, Real, Real, Real) {
    let (temperature, resistance, power, dt) = match kind {
        "dyadic" => (int(300), dyadic(0.5), int(10), pow2_neg(3)),
        "rational" => (int(300), frac(2, 3), frac(10, 7), frac(1, 10)),
        _ => (int(300), sqrt(2), frac(10, 7), frac(1, 10)),
    };
    let node = LumpedThermalNode::new("die", temperature, int(5)).expect("positive capacity");
    (node, int(293), resistance, power, dt)
}

/// Feed each reported temperature into the next Euler replay. Keep the last
/// report, running at least one step, and propagate the first thermal error.
fn rc_steps(kind: &str, steps: usize) -> PhysicsResult<LumpedRcThermalStepReport> {
    let (mut node, ambient, resistance, power, dt) = rc_node(kind);
    let mut report = None;
    for _ in 0..steps.max(1) {
        let r = LumpedRcThermalStepReport::explicit_euler_step(
            node.clone(),
            ambient.clone(),
            resistance.clone(),
            power.clone(),
            dt.clone(),
        )?;
        node.temperature = r.next_temperature.clone();
        report = Some(r);
    }
    Ok(report.expect("at least one step"))
}

/// Generate particles with positive masses, seeded XYZ positions
/// and velocities, and smoothing length 1/10 in a water fixture using the SPH policy.
fn fluid(kind: &str, n: usize, rng: &mut Rng) -> FluidFixture3 {
    let material = FluidMaterial::new("water", int(1000), frac(1, 1000)).expect("valid fluid");
    let mut fixture = FluidFixture3::new("tank", material, FluidPolicy::Sph);
    for i in 0..n {
        let particle = FluidParticle3::new(
            format!("p{i}"),
            v3(
                scalar(kind, rng.unit() * 10.0, rng),
                scalar(kind, rng.unit() * 10.0, rng),
                scalar(kind, rng.unit() * 10.0, rng),
            ),
            v3(
                scalar(kind, rng.unit() * 4.0 - 2.0, rng),
                scalar(kind, rng.unit() * 4.0 - 2.0, rng),
                scalar(kind, rng.unit() * 4.0 - 2.0, rng),
            ),
            scalar(kind, 1.0 + rng.unit(), rng),
            frac(1, 10),
        )
        .expect("valid particle");
        fixture = fixture.with_particle(particle);
    }
    fixture
}

/// Keep the exact mass and momentum report across the heap window and display all four scalars.
fn particle_totals(fixture: &FluidFixture3) -> Shaped<Checked<FluidParticleTotals3>> {
    let report = fixture.particle_totals();
    let result = if report.status != FluidReportStatus::Exact {
        Err(format!("particle totals status {:?}", report.status))
    } else if displayed(particle_total_reals(&report)) {
        Ok(report)
    } else {
        Err("particle totals display failed".into())
    };
    Shaped::new(result, |r| {
        reals_shape(particle_total_reals(r.as_ref().ok()?))
    })
}

/// Borrow total mass followed by the three components of total linear momentum.
fn particle_total_reals(report: &FluidParticleTotals3) -> impl Iterator<Item = &Real> {
    std::iter::once(&report.total_mass).chain(vector_reals(&report.total_momentum))
}

/// Construct a layer whose thickness differs from the exact working-curve cure
/// depth by 2^-k. The registered exponents keep the thickness positive.
fn working_curve(kind: &str, k: u32) -> VatPhotopolymerWorkingCurve {
    let (exposure, critical, penetration) = match kind {
        "e-based exposure" => (int(10) * Real::e() * Real::e(), int(10), frac(1, 10)),
        _ => (int(25), int(10), frac(1, 10)),
    };
    let cure_depth = &penetration
        * &(&exposure / &critical)
            .expect("nonzero")
            .ln()
            .expect("positive ratio");
    let thickness = if kind.starts_with("below") {
        cure_depth + pow2_neg(k)
    } else {
        cure_depth - pow2_neg(k)
    };
    let concentrations =
        PhotochemicalConcentrations::new(frac(1, 100), frac(2, 100), frac(1, 1000), Real::zero())
            .expect("nonnegative concentrations");
    VatPhotopolymerWorkingCurve::new(
        "resin",
        exposure,
        critical,
        penetration,
        thickness,
        concentrations,
        ExposureMode::OnePhoton,
    )
    .expect("valid working curve")
}

/// Generate absorbing media with rational, dyadic or square-root coefficients,
/// index of refraction 3/2, and positive rational thickness at most 1/10.
fn slabs(kind: &str, n: usize, rng: &mut Rng) -> Vec<(OpticalMedium, Real)> {
    (0..n)
        .map(|i| {
            let absorption = match kind {
                "rational" => frac(rng.range(1, 1000), 1000),
                "binary64" => dyadic(rng.unit()),
                _ => sqrt(i as i64 + 2),
            };
            let medium = OpticalMedium::new(format!("layer{i}"), frac(3, 2), absorption)
                .expect("valid medium");
            (medium, frac(rng.range(1, 100), 1000))
        })
        .collect()
}

/// Attribute each density to a distinct sheet. The agreeing fixtures reduce to
/// 7850, 23551/3 or sqrt(2). The conflicting series alternates two integers.
fn assertions(kind: &str, n: usize) -> MaterialPropertyGraph {
    let mut graph = MaterialPropertyGraph::default();
    for i in 0..n {
        let value = match kind {
            "agreeing integers" => int(7850),
            "agreeing rational forms" => frac(23551 * (i as i64 + 1), 3 * (i as u64 + 1)),
            "agreeing irrational forms" => {
                // sqrt(8 m^2) / (2 m) = sqrt(2), written differently each time.
                let m = i as i64 + 1;
                (sqrt(8 * m * m) / int(2 * m)).expect("nonzero")
            }
            _ => int(7850 + (i as i64 % 2)),
        };
        graph.push(MaterialAssertion {
            kind: MaterialPropertyKind::Density,
            value: PropertyValue::ExactScalar(Box::new(value)),
            unit: "kg/m^3".into(),
            state: MaterialState::Solid,
            condition: None,
            source: SourceSpec::new("perf-atlas", format!("sheet {i}")),
        });
    }
    graph
}

/// Retain all sources and evidence of agreement or conflict. A single assertion always agrees.
fn resolve_density(
    graph: &MaterialPropertyGraph,
    kind: &str,
) -> Shaped<Checked<ResolvedPropertyReport>> {
    let report = graph.resolve(&MaterialPropertyKind::Density);
    let expected = if kind == "conflicting" && graph.assertions().len() > 1 {
        PropertyResolutionStatus::Conflict
    } else {
        PropertyResolutionStatus::ExactKnown
    };
    let result = if report.status == expected {
        Ok(report)
    } else {
        Err(format!("expected {expected:?}, got {:?}", report.status))
    };
    Shaped::new(result, |result| {
        let report = result.as_ref().ok()?;
        let value = match &report.value {
            Some(PropertyValue::ExactScalar(value)) => Some(value.as_ref()),
            None => None,
            _ => return None,
        };
        Some(Shape {
            nodes: report.sources.len() as u64,
            ..reals_shape(value)?
        })
    })
}

/// Certify constant-force evolution of point states and initial boxes over dyadic horizons.
#[cfg(feature = "certified-flow")]
mod flow {
    use hyperdynamics::field::{
        EnclosureBudget, EnclosurePolicy,
        evolution::{EvolutionOptions, EvolutionRequest, EvolutionStatus},
    };
    use hyperinterval::DyadicInterval;
    use hyperlattice_interval::BoxN;
    use hyperphysics::dynamics::PointMassEvolution3;
    use hyperphysics::{ForceAccumulator3, ForceContribution3};
    use perf_atlas::Checked;

    use super::{int, v3};

    /// Scale ordered integer endpoint mantissas by the same power of two.
    fn d(lower: i64, upper: i64, exponent: i32) -> DyadicInterval {
        DyadicInterval::new(lower.into(), upper.into(), exponent).expect("ordered interval")
    }

    /// A constant-force point mass and a horizon of `steps` steps of `2^step`
    /// from an initial box of half-width `2^width` (a point when `None`).
    /// Registered widths are small negative exponents and step counts fit i64.
    /// Model construction and integration each receive a fresh default budget.
    /// Only a completed native evolution is reported as success.
    pub fn evolve(steps: u64, step: i32, width: Option<i32>) -> Checked<PointMassEvolution3> {
        let mut forces = ForceAccumulator3::default();
        forces.push(ForceContribution3 {
            source: "actuator".into(),
            force: v3(int(3), int(-2), int(0)),
        });
        let budget = || EnclosureBudget::new(EnclosurePolicy::default());
        let model = forces
            .dynamics(int(2), &mut budget())
            .map_err(|e| format!("{e:?}"))?;
        let lane = |centre: i64| match width {
            None => d(centre, centre, 0),
            Some(w) => d((centre << -w) - 1, (centre << -w) + 1, w),
        };
        let request = EvolutionRequest {
            start: d(0, 0, 0),
            end: d(steps as i64, steps as i64, step),
            initial: BoxN::new([lane(0), lane(1), lane(0), lane(0), lane(1), lane(0)])
                .expect("finite box"),
        };
        let options = EvolutionOptions {
            maximum_step: Some(d(1, 1, step)),
            maximum_steps: (steps as usize).saturating_mul(64).saturating_add(256),
            ..EvolutionOptions::default()
        };
        let evolution = model.integrate(request, options, &mut budget());
        match evolution.native().status() {
            EvolutionStatus::Completed => Ok(evolution),
            other => Err(format!("{other:?}")),
        }
    }

    /// Count accepted segments and recorded attempts after completion. No scalar widths are measured.
    pub fn shape(result: &Checked<PointMassEvolution3>) -> Option<perf_atlas::Shape> {
        let evolution = result.as_ref().ok()?;
        Some(perf_atlas::Shape {
            nodes: evolution.native().segments().len() as u64,
            depth: evolution.native().attempts().len() as u64,
            bits: 0,
        })
    }
}

/// Register deterministic sweeps and the chain grid, then emit the selected timing or resource report.
fn main() {
    let mut atlas = Atlas::from_args("hyperphysics");

    // --------------------------------------------------------- integration

    atlas.operation(
        "integration",
        "symplectic Euler horizon",
        "steps",
        "Chain n exact velocity-first symplectic Euler replays of one point mass, recomputing spring and damping forces from the state each step. Rational steps grow the stored state.",
    );
    for kind in STEP_KINDS {
        atlas.sweep(
            kind,
            &powers_of_two(0, 12),
            |n, _| oscillator(kind, n as usize),
            |o| {
                let report = horizon(o);
                let shown = report.as_ref().is_ok_and(|r| displayed(step_reals(r)));
                (shown, Shaped::new(report, step_shape))
            },
        );
    }

    atlas.operation(
        "integration",
        "spring chain step",
        "body count",
        "One exact symplectic step of every body in a spring chain (rational dt 1/10, forces from both neighbours).",
    );
    for kind in [
        "integer state",
        "binary64 state",
        "rational state",
        "irrational state (+√2)",
    ] {
        atlas.sweep(
            kind,
            &powers_of_two(0, 12),
            |n, rng| chain(kind, n as usize, rng),
            |c| {
                let reports = chain_steps(c, 1);
                let shown = reports
                    .as_ref()
                    .is_ok_and(|r| displayed(r.iter().flat_map(step_reals)));
                (shown, Shaped::new(reports, steps_shape))
            },
        );
    }
    atlas.grid(
        "rational state",
        ("body count", &powers_of_two(0, 7)),
        ("steps", &powers_of_two(0, 5)),
        |n, steps, rng| (chain("rational state", n as usize, rng), steps as usize),
        |(c, steps)| {
            let reports = chain_steps(c, *steps);
            let shown = reports
                .as_ref()
                .is_ok_and(|r| displayed(r.iter().flat_map(step_reals)));
            (shown, Shaped::new(reports, steps_shape))
        },
    );

    atlas.operation(
        "integration",
        "force accumulation",
        "contribution count",
        "Exact sum of n force contributions; the square-root series uses the consecutive radicands 2 through n+1, including perfect squares.",
    );
    for kind in ["integer", "binary64", "rational", "square roots (√(i+2))"] {
        atlas.sweep(
            kind,
            &powers_of_two(0, 12),
            |n, rng| {
                let mut forces = ForceAccumulator3::default();
                for i in 0..n as i64 {
                    let c = |rng: &mut Rng| {
                        if kind.starts_with("square roots") {
                            sqrt(i + 2)
                        } else {
                            scalar(kind, rng.unit() * 100.0 - 50.0, rng)
                        }
                    };
                    forces.push(ForceContribution3 {
                        source: format!("f{i}"),
                        force: v3(c(rng), c(rng), c(rng)),
                    });
                }
                forces
            },
            |forces| {
                let total = forces.total_force();
                let shown = vector_reals(&total)
                    .iter()
                    .all(|r| r.to_f64_lossy().is_some());
                (shown, Shaped::new(Some(total), vector_shape))
            },
        );
    }

    #[cfg(feature = "certified-flow")]
    {
        atlas.operation(
            "integration",
            "certified point-mass flow",
            "steps",
            "Certified interval evolution of a constant-force point mass over n maximum-step lengths. Adaptive subdivision can use extra accepted steps or fail to complete.",
        );
        for (kind, step, width) in [
            ("point, step 2^-2", -2, None),
            ("point, step 2^-4", -4, None),
            ("box 2^-8, step 2^-2", -2, Some(-8)),
        ] {
            atlas.sweep(
                kind,
                &powers_of_two(0, 8),
                |n, _| n as u64,
                |&n| Shaped::new(flow::evolve(n, step, width), flow::shape),
            );
        }
    }

    // ------------------------------------------------------------- contact

    atlas.operation(
        "contact",
        "AABB all-pairs contact",
        "body count",
        "Classify every pair of n axis-aligned boxes as separated, touching or intersecting, with exact overlaps (a brute-force broadphase).",
    );
    for kind in [
        "sparse (separated)",
        "dense (overlapping)",
        "stacked (touching)",
        "near-touching (2^-40)",
    ] {
        atlas.sweep(
            kind,
            &powers_of_two(1, 9),
            |n, _| boxes(kind, n as usize),
            |b| Shaped::new(all_pairs(b), contacts_shape),
        );
    }

    let gaps: Vec<f64> = (0..=256).step_by(16).map(f64::from).collect();
    atlas.operation(
        "contact",
        "AABB contact near touching",
        "gap exponent k (gap = 2^-k)",
        "Classify two unit boxes separated by 2^-k, in an integer frame or offset by an irrational constant, which the strict predicate must resolve.",
    );
    for kind in ["integer frame", "√2 frame", "π frame"] {
        atlas.sweep(
            kind,
            &gaps,
            |k, _| box_pair(kind, pow2_neg(k as u32)),
            |(a, b)| separated_contact(a, b),
        );
    }

    atlas.operation(
        "contact",
        "GJK polytope vs box",
        "vertex count",
        "Exact GJK between a convex polytope with n rational vertices on a sphere (support by exact comparison) and a box, in four configurations.",
    );
    for (kind, expected) in [
        ("separated", GjkClassification3::Separated),
        ("intersecting", GjkClassification3::Intersecting),
        (
            "touching (vertex on face)",
            GjkClassification3::Intersecting,
        ),
        ("near-touching (2^-40)", GjkClassification3::Separated),
    ] {
        atlas.sweep(
            kind,
            &powers_of_two(2, 10),
            |n, rng| polytope_and_box(kind, n as usize, rng),
            |(p, b)| Shaped::new(gjk(p, b, expected), gjk_shape),
        );
    }

    atlas.operation(
        "contact",
        "GJK near touching",
        "gap exponent k (gap = 2^-k)",
        "Exact GJK between two shapes separated by 2^-k: unit boxes in an integer or √2 frame, and a box above a 64-vertex polytope.",
    );
    for kind in ["boxes, integer frame", "boxes, √2 frame"] {
        atlas.sweep(
            kind,
            &gaps,
            |k, _| box_pair(kind, pow2_neg(k as u32)),
            |(a, b)| Shaped::new(gjk(a, b, GjkClassification3::Separated), gjk_shape),
        );
    }
    atlas.sweep(
        "polytope vs box",
        &gaps,
        |k, rng| {
            let p = polytope(64, 4, &Vector3::zero(), rng);
            let bottom = int(4) + pow2_neg(k as u32);
            let b = AxisAlignedBox3::new(
                v3(int(-1), int(-1), bottom.clone()),
                v3(int(1), int(1), bottom + int(2)),
            )
            .expect("ordered box");
            (p, b)
        },
        |(p, b)| Shaped::new(gjk(p, b, GjkClassification3::Separated), gjk_shape),
    );

    // ---------------------------------------------------------------- mass

    let triangle_counts: Vec<f64> = ladder(1, 64, 12)
        .into_iter()
        .map(|k| 12.0 * k * k)
        .collect();
    atlas.operation(
        "mass",
        "mass properties (closed mesh)",
        "triangle count",
        "Exact uniform-density volume, centre of mass and inertia of a closed mesh: a subdivided cube surface in three coordinate representations, or a soup of disjoint tetrahedra.",
    );
    for kind in MESH_KINDS {
        atlas.sweep(
            kind,
            &triangle_counts,
            |m, _| {
                ClosedTriangleMesh3::new(mesh_triangles(kind, subdivisions(m)))
                    .expect("nonempty mesh")
            },
            |mesh| {
                let report = mesh.uniform_density_mass_properties(int(7850));
                let shown = report.as_ref().is_ok_and(|r| displayed(mass_reals(r)));
                (shown, Shaped::new(report, mass_shape))
            },
        );
    }

    atlas.operation(
        "mass",
        "mass properties (Hypermesh, cached)",
        "triangle count",
        "Mass properties of a native Hypermesh mesh: validate native indices and integrate one oriented facet at a time on a cache miss. The thread-local report cache retains up to eight pairs of position and triangle buffers with their density and report.",
    );
    for kind in ["integer lattice", "rational (i/k)"] {
        atlas.sweep(
            kind,
            &triangle_counts,
            |m, _| {
                ClosedTriangleMesh3::new(mesh_triangles(kind, subdivisions(m)))
                    .expect("nonempty mesh")
                    .to_hypermesh_exact()
                    .expect("valid soup")
            },
            |mesh| {
                let report = triangle_mesh_uniform_density_mass_properties(mesh, int(7850));
                let shown = report.as_ref().is_ok_and(|r| displayed(mass_reals(r)));
                (shown, Shaped::new(report, mass_shape))
            },
        );
    }

    atlas.operation(
        "mass",
        "to Hypermesh (validated soup)",
        "triangle count",
        "Convert a closed physics mesh to an exact Hypermesh triangle soup, validated under the strict mesh context.",
    );
    for kind in ["integer lattice", "rational (i/k)", "irrational (√2 scale)"] {
        atlas.sweep(
            kind,
            &triangle_counts,
            |m, _| {
                ClosedTriangleMesh3::new(mesh_triangles(kind, subdivisions(m)))
                    .expect("nonempty mesh")
            },
            validated_soup,
        );
    }

    // -------------------------------------------------------------- fields

    atlas.operation(
        "fields",
        "lumped RC thermal steps",
        "steps",
        "Chain n explicit Euler steps of a lumped RC thermal node (C dT/dt = P - (T - T_ambient)/R) with exact state.",
    );
    for kind in ["dyadic", "rational", "irrational (R = √2)"] {
        atlas.sweep(
            kind,
            &powers_of_two(0, 12),
            |n, _| n as usize,
            |&n| {
                let report = rc_steps(kind, n);
                let shown = report
                    .as_ref()
                    .is_ok_and(|r| displayed([&r.next_temperature]));
                (shown, Shaped::new(report, thermal_shape))
            },
        );
    }

    atlas.operation(
        "fields",
        "fluid particle totals",
        "particle count",
        "Exact total mass and momentum of a particle fluid fixture.",
    );
    for kind in ["integer", "binary64", "rational", "irrational (+√2)"] {
        atlas.sweep(
            kind,
            &powers_of_two(0, 14),
            |n, rng| fluid(kind, n as usize, rng),
            particle_totals,
        );
    }

    let margins: Vec<f64> = (8..=136).step_by(8).map(f64::from).collect();
    atlas.operation(
        "fields",
        "photopolymer cure margin",
        "margin exponent k (absolute margin = 2^-k)",
        "Vat-photopolymer working-curve replay (C_d = D_p ln(E/E_c)) for a layer 2^-k thinner or thicker than the cure depth; the cure decision is a strict sign of the margin.",
    );
    for (kind, expected) in [
        ("rational exposure", CureStatus::ClearsLayer),
        ("e-based exposure", CureStatus::ClearsLayer),
        ("below threshold", CureStatus::UnderCured),
    ] {
        atlas.sweep(
            kind,
            &margins,
            |k, _| working_curve(kind, k as u32),
            |curve| {
                let result = curve.replay().map_err(|e| format!("{e:?}")).and_then(|r| {
                    if r.decision.status == expected {
                        Ok(r)
                    } else {
                        Err(format!(
                            "expected {expected:?}, got {:?}",
                            r.decision.status
                        ))
                    }
                });
                Shaped::new(result, cure_shape)
            },
        );
    }

    atlas.operation(
        "fields",
        "layered Beer-Lambert transmittance",
        "slab count",
        "Exact optical depth of n absorbing slabs, then the stack's transmittance exp(-sum) displayed as f64.",
    );
    for kind in ["rational", "binary64", "square roots (√(i+2))"] {
        atlas.sweep(
            kind,
            &powers_of_two(0, 10),
            |n, rng| slabs(kind, n as usize, rng),
            |layers| {
                let mut depth = Real::zero();
                for (medium, thickness) in layers {
                    match BeerLambertSlabReport::through_slab(medium.clone(), thickness.clone()) {
                        Ok(report) => depth += report.optical_depth,
                        Err(e) => return Shaped::new(Err(format!("{e:?}")), real_shape),
                    }
                }
                let transmittance = (-depth).exp().map_err(|e| format!("{e:?}"));
                let shown = transmittance.and_then(|t| {
                    t.to_f64_lossy()
                        .map(|_| t)
                        .ok_or_else(|| "f64 display failed".to_string())
                });
                Shaped::new(shown, real_shape)
            },
        );
    }

    atlas.operation(
        "materials",
        "property resolution",
        "assertion count",
        "Resolve a density from n exact assertions, comparing each to the first: agreeing values written in different exact forms, or a conflict.",
    );
    for kind in [
        "agreeing integers",
        "agreeing rational forms",
        "agreeing irrational forms",
        "conflicting",
    ] {
        atlas.sweep(
            kind,
            &powers_of_two(0, 12),
            |n, _| assertions(kind, n as usize),
            |graph| resolve_density(graph, kind),
        );
    }

    atlas.finish();
}

/// Independent expectations for the fixtures and the payloads observed by the atlas.
#[cfg(test)]
mod tests {
    use super::*;
    use perf_atlas::Outcome;

    /// Seed 194 repeats stereographic lattice coordinates at entries 94 and 699 without deduplication.
    #[test]
    fn polytope_axis_counts_distinct_extreme_points() {
        let poly = polytope(700, 4, &Vector3::zero(), &mut Rng::new(194));
        assert_eq!(poly.vertices.len(), 700);
        let mut unique = std::collections::BTreeSet::new();
        for vertex in &poly.vertices {
            assert_eq!(vertex.dot(vertex), int(16));
            let xyz =
                vector_reals(vertex).map(|r| r.exact_rational_normal_form().unwrap().to_string());
            assert!(unique.insert(xyz), "duplicate vertex in the reported count");
        }
    }

    /// The converted cube retains every oriented facet and both inertia tensors have exact expectations.
    #[test]
    fn mass_and_soup_keep_geometry_for_the_next_consumer() {
        let mesh = ClosedTriangleMesh3::new(mesh_triangles("integer lattice", 2)).unwrap();
        let output = validated_soup(&mesh);
        assert_eq!(output.shape().unwrap().nodes, 48);
        let soup = output.value.unwrap();
        assert_eq!(soup.positions.len(), 144);
        for (face, indices) in mesh.triangles().iter().zip(soup.triangles.iter()) {
            for (v, i) in face.vertices().iter().zip(indices.indices()) {
                assert_eq!(soup.positions[i].to_vector(), *v);
            }
        }
        let report = triangle_mesh_uniform_density_mass_properties(&soup, Real::one()).unwrap();
        assert_eq!(report.mass, int(8));
        assert_eq!(report.center_of_mass, v3(int(1), int(1), int(1)));
        assert_eq!(report.inertia_about_origin.xx, frac(64, 3));
        assert_eq!(report.inertia_about_center_of_mass.xx, frac(16, 3));
        assert_eq!(report.inertia_about_center_of_mass.xy, int(0));
        assert!(!report.certificate.orientation_was_negative);
        let tetrahedra =
            ClosedTriangleMesh3::new(mesh_triangles("tetra soup (integer)", 2)).unwrap();
        let report = tetrahedra
            .uniform_density_mass_properties(Real::one())
            .unwrap();
        assert_eq!(report.certificate.triangle_count, 48);
        assert_eq!(report.volume, int(2));
        assert_eq!(
            report.center_of_mass,
            v3(frac(45, 4), frac(1, 4), frac(1, 4))
        );
    }

    /// Keep all momentum components and every conflicting source through the result measurement.
    #[test]
    fn particle_totals_and_density_retain_evidence() {
        let mut fixture = fluid("integer", 2, &mut Rng::new(1));
        fixture.particles[0].mass = int(2);
        fixture.particles[0].velocity = v3(int(3), int(-4), int(8));
        fixture.particles[1].mass = int(5);
        fixture.particles[1].velocity = v3(int(1), int(4), int(-1));
        let output = particle_totals(&fixture);
        let report = output.value.as_ref().unwrap();
        assert_eq!(report.total_mass, int(7));
        assert_eq!(report.total_momentum, v3(int(11), int(12), int(11)));
        assert_eq!(report.particle_count, 2);
        assert_eq!(output.shape().unwrap().bits, 5); // Four numerator bits and one denominator bit.
        for n in [1, 3] {
            let graph = assertions("conflicting", n);
            let output = resolve_density(&graph, "conflicting");
            assert_eq!(output.shape().unwrap().nodes, n as u64);
            let result = output.value.unwrap();
            assert_eq!(
                result.sources,
                graph
                    .assertions()
                    .iter()
                    .map(|a| a.source.clone())
                    .collect::<Vec<_>>()
            );
            assert_eq!(result.value.is_some(), n == 1);
            assert_eq!(
                result.status,
                if n == 1 {
                    PropertyResolutionStatus::ExactKnown
                } else {
                    PropertyResolutionStatus::Conflict
                }
            );
        }
        assert!(!resolve_density(&assertions("agreeing integers", 3), "conflicting").succeeded());
        let resolved = resolve_density(
            &assertions("agreeing rational forms", 3),
            "agreeing rational forms",
        )
        .value
        .unwrap();
        assert_eq!(
            resolved.value,
            Some(PropertyValue::exact_scalar(frac(23551, 3)))
        );
    }

    /// Known separated and closed-contact inputs cannot pass as each other, including far below f64 resolution.
    #[test]
    fn gap_workloads_require_the_expected_side() {
        let (a, b) = box_pair("√2 frame", pow2_neg(128));
        assert!(separated_contact(&a, &b).is_ok());
        let report = gjk(&a, &b, GjkClassification3::Separated).unwrap();
        assert_eq!(
            hyperlimit::compare_reals(
                &report.squared_distance.unwrap(),
                &pow2_neg(256),
                PredicatePolicy::STRICT
            )
            .value(),
            Some(std::cmp::Ordering::Equal)
        );
        assert!(gjk(&a, &b, GjkClassification3::Intersecting).is_err());
        let (a, b) = box_pair("integer frame", Real::zero());
        assert!(separated_contact(&a, &b).is_err());
        assert!(gjk(&a, &b, GjkClassification3::Intersecting).is_ok());
        for (kind, sign, expected) in [
            ("rational exposure", 1, CureStatus::ClearsLayer),
            ("e-based exposure", 1, CureStatus::ClearsLayer),
            ("below threshold", -1, CureStatus::UnderCured),
        ] {
            let report = working_curve(kind, 64).replay().unwrap();
            assert_eq!(report.decision.status, expected);
            let margin = report.decision.margin.unwrap();
            let want = int(sign) * pow2_neg(64);
            assert_eq!(
                hyperlimit::compare_reals(&margin, &want, PredicatePolicy::STRICT).value(),
                Some(std::cmp::Ordering::Equal)
            );
        }
    }
}
