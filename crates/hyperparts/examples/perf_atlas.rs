//! Performance atlas for HyperParts: part-graph construction and queries,
//! exact electrical-fact decisions, and EDA authoring intake.
//!
//! Axes:
//! - graph size: part families (2^0..2^14), constraints per query, typed
//!   capabilities and the position of the matching capability;
//! - exact facts: integer operand widths for integer, rational and irrational
//!   bounds, positive gaps of `2^-k` and a separate zero-gap contact control;
//! - EDA intake: circuit records, digits per exact field value, package pins
//!   and footprint parameters, with clean, rational, malformed and omitted
//!   source values.
//!
//! Run through `scripts/perf-atlas/run.sh`, or directly:
//! `cargo run --release -p hyperparts --all-features --example perf_atlas -- --out atlas.json [--quick] [--resources]`.
//! With `--resources`, query results report their candidate count and intake
//! results their import-report entry count (including parsed facts) as `nodes`.
//! With `--counters` and `dispatch-trace`, resource runs record Hyperreal dispatch events.
use hyperparts::{
    Assertion, AssertionValue, AutorouterOutputRecord, Capability, CapabilityEnvelope,
    CapabilityInput, CapabilityOutput, CapabilityStatus, CircuitJsonSourceRecord,
    ConnectionDecision, EdaAuthoringBundle, EdaAuthoringImportResult, EdaExactField,
    EdaFabricationReadiness, EdaFootprintString, EdaIntakeStatus, EdaModelStatus,
    EdaPackageMetadata, EdaPackagePin, EdaRouteStatus, ElectricalPolarity, FabricationOutputRecord,
    GeneratedModelReference, Interface, InterfaceKind, PartAssertion, PartConstraint, PartFamily,
    PartGraph, PartId, PartQuery, PartQueryEvidence, PartQueryResult, PartVariant, PartsResult,
    PinFunction, Process, ProcessKind, QueryResult, Real, SourceRef, Terminal, TerminalId,
    ToolPart, VariantId, VoltageEnvelope, import_eda_authoring_bundle,
};
use hyperreal::Rational;
use perf_atlas::{Atlas, Checked, Outcome, Rng, Shape, ladder, powers_of_two};

/// Heap accounting for `--resources` runs; only this atlas binary installs it.
#[global_allocator]
static ALLOCATOR: perf_atlas::CountingAllocator = perf_atlas::CountingAllocator;

/// Sum the current Hyperreal dispatch counters for the resource sampler.
#[cfg(feature = "dispatch-trace")]
fn dispatch_events() -> u64 {
    hyperreal::dispatch_trace::snapshot()
        .iter()
        .map(|count| count.count)
        .sum()
}

/// Attribute generated facts to the same synthetic atlas source.
fn source() -> SourceRef {
    SourceRef::new("atlas", "generated").expect("non-empty source")
}

/// Format the family index in decimal with at least six digits.
fn part_id(index: usize) -> PartId {
    PartId::new(format!("part:{index:06}")).expect("non-empty part id")
}

/// Select the sole revision-independent variant named A.
fn variant_id() -> VariantId {
    VariantId::new("A").expect("non-empty variant id")
}

/// Construct a fixture terminal ID. An empty name is a fixture error.
fn terminal_id(name: &str) -> TerminalId {
    TerminalId::new(name).expect("non-empty terminal id")
}

/// Build a single-variant family. Rich fixtures add three terminals and a power
/// interface. Even-indexed rich families also carry a source-attributed shape handle.
fn family(index: usize, rich: bool) -> PartFamily {
    let mut variant = PartVariant::new(variant_id(), None);
    if rich {
        variant.add_terminal(Terminal::new(
            terminal_id("vcc"),
            "VCC",
            ElectricalPolarity::Power,
            Some(
                VoltageEnvelope::new(Real::from(3), Real::from(5)).expect("ordered integer rails"),
            ),
        ));
        variant.add_terminal(Terminal::new(
            terminal_id("gnd"),
            "GND",
            ElectricalPolarity::Ground,
            None,
        ));
        variant.add_terminal(Terminal::new(
            terminal_id("io"),
            "IO",
            ElectricalPolarity::Signal,
            None,
        ));
        variant.add_interface(Interface::new(
            "power",
            InterfaceKind::Electrical,
            vec![terminal_id("vcc"), terminal_id("gnd")],
        ));
        // Every other family has geometry, so `HasGeometry` matches half.
        if index.is_multiple_of(2) {
            variant.add_assertion(PartAssertion::ShapeHandle(Assertion::known(
                format!("hypercad:body:{index}"),
                source(),
            )));
        }
    }
    let mut family = PartFamily::new(part_id(index), format!("Family {index:06}"));
    family.insert_variant(variant);
    family
}

/// Insert one independently constructed family for each index below the requested count.
fn graph(families: usize, rich: bool) -> PartGraph {
    let mut graph = PartGraph::default();
    for index in 0..families {
        graph.insert_family(family(index, rich));
    }
    graph
}

/// A routing capability whose output is `target`.
fn capability(index: usize, target: &str) -> Capability {
    let quantity = AssertionValue::exact_scalar(Real::from(1));
    Capability {
        tool: ToolPart {
            handle: format!("tool:router-{index}"),
            part: None,
            name: format!("Router {index}"),
        },
        process: Process {
            handle: format!("process:profile-{index}"),
            kind: ProcessKind::Subtractive,
            name: "Profile cut".into(),
        },
        inputs: vec![CapabilityInput {
            role: "stock".into(),
            handle: format!("stock:{index}"),
            quantity: quantity.clone(),
        }],
        outputs: vec![CapabilityOutput {
            role: "part".into(),
            handle: target.into(),
            quantity,
        }],
        envelope: CapabilityEnvelope {
            materials: vec!["aluminium".into()],
            conditions: Vec::new(),
            safety_limits: Vec::new(),
            status: CapabilityStatus::Certified,
        },
        tolerances: Vec::new(),
        fixtures: Vec::new(),
        consumables: Vec::new(),
        calibration: None,
        evidence: PartQueryEvidence::from_fact(source(), "atlas capability"),
        status: CapabilityStatus::Certified,
    }
}

/// Capability output handle probed by the graph queries.
const TARGET: &str = "part:bracket";

/// `count` capabilities. The match is every capability ("all"), only the last
/// one ("last"), or none ("miss").
fn capabilities(count: usize, kind: &str) -> PartGraph {
    let mut graph = PartGraph::default();
    for index in 0..count {
        let hit = match kind {
            "all" => true,
            "last" => index + 1 == count,
            _ => false,
        };
        let target = if hit {
            TARGET.to_owned()
        } else {
            format!("part:other-{index}")
        };
        graph.add_capability(capability(index, &target));
    }
    graph
}

/// A query result; every ranked answer, including no candidates, succeeded.
/// Its candidate count is reported as `nodes`.
struct Found<T>(
    /// Ranked candidates and any unknowns and conflicts returned by the query.
    QueryResult<T>,
);
/// Describe a completed family search. Empty candidate lists are valid.
impl<T> Outcome for Found<T> {
    /// The graph produced a ranked response.
    fn succeeded(&self) -> bool {
        true
    }
    /// Count returned candidates after measurement.
    fn shape(&self) -> Option<Shape> {
        Some(Shape {
            nodes: self.0.candidates.len() as u64,
            depth: 0,
            bits: 0,
        })
    }
}

/// A built graph; its family count is reported as `nodes`.
struct Built(
    /// Graph retained through measurement and queried afterward for its family count.
    PartGraph,
);
/// Describe an infallible fixture build.
impl Outcome for Built {
    /// Construction returned the graph.
    fn succeeded(&self) -> bool {
        true
    }
    /// Count families through an unconstrained query after the measured call.
    fn shape(&self) -> Option<Shape> {
        let all = self.0.query_parts(&PartQuery {
            constraints: Vec::new(),
        });
        Some(Shape {
            nodes: all.candidates.len() as u64,
            depth: 0,
            bits: 0,
        })
    }
}

/// Draw positive integer operands of the requested bit width (at least one).
/// Rational draws may reduce. For the irrational series, 4n + 3 is positive
/// and congruent to three modulo four, which rules out every integer square.
fn bound(kind: &str, bits: u32, rng: &mut Rng) -> Real {
    let integer = |rng: &mut Rng| -> Rational { rng.decimal(bits).parse().expect("digits") };
    match kind {
        "integer" => Real::new(integer(rng)),
        "rational" => Real::new(&integer(rng) / &integer(rng)),
        "irrational" => {
            let radicand = &(&integer(rng) * &Rational::new(4)) + &Rational::new(3);
            Real::new(radicand).sqrt().expect("positive radicand")
        }
        _ => unreachable!("unknown bound family {kind}"),
    }
}

/// Two power terminals in one graph, with the given voltage envelopes.
fn connection_graph(left: VoltageEnvelope, right: VoltageEnvelope) -> PartGraph {
    let mut graph = PartGraph::default();
    for (index, envelope) in [left, right].into_iter().enumerate() {
        let mut variant = PartVariant::new(variant_id(), None);
        variant.add_terminal(Terminal::new(
            terminal_id("vcc"),
            "VCC",
            ElectricalPolarity::Power,
            Some(envelope),
        ));
        let mut family = PartFamily::new(part_id(index), "rail");
        family.insert_variant(variant);
        graph.insert_family(family);
    }
    graph
}

/// Query two fixture terminals and retain their evidence. Lookup errors, unresolved
/// connections and verdicts inconsistent with a known fixture become atlas failures.
fn decide(
    graph: &PartGraph,
    left: (usize, &str),
    right: (usize, &str),
    expected: Option<ConnectionDecision>,
) -> Checked<PartQueryResult<ConnectionDecision>> {
    let variant = variant_id();
    let answer = graph
        .safe_connection(
            (&part_id(left.0), &variant, &terminal_id(left.1)),
            (&part_id(right.0), &variant, &terminal_id(right.1)),
        )
        .map_err(|error| format!("{error:?}"))?;
    if answer.value == ConnectionDecision::Unknown {
        return Err("Unknown connection verdict".into());
    }
    if let Some(expected) = expected
        && answer.value != expected
    {
        return Err(format!(
            "connection {:?}, expected {expected:?}",
            answer.value
        ));
    }
    Ok(answer)
}

/// Construct two power-terminal families inside the measured call and retain the
/// decision or the failed envelope/connection diagnostic.
fn rail_decision(
    pair: &PartsResult<(VoltageEnvelope, VoltageEnvelope)>,
    expected: Option<ConnectionDecision>,
) -> Checked<PartQueryResult<ConnectionDecision>> {
    let (left, right) = pair.as_ref().map_err(|error| format!("{error:?}"))?;
    decide(
        &connection_graph(left.clone(), right.clone()),
        (0, "vcc"),
        (1, "vcc"),
        expected,
    )
}

/// Construct closed rails [1, x] and [x + gap, 10]. The caller supplies
/// a positive dyadic gap for disjoint rails or exact zero for endpoint contact.
fn adjacent_rails(kind: &str, gap: Real) -> PartsResult<(VoltageEnvelope, VoltageEnvelope)> {
    let x = match kind {
        "rational 7/3" => (Real::from(7) / Real::from(3)).expect("nonzero"),
        "sqrt(2)" => Real::from(2).sqrt().expect("positive"),
        "pi" => Real::pi(),
        _ => unreachable!("unknown rail endpoint {kind}"),
    };
    Ok((
        VoltageEnvelope::new(Real::from(1), x.clone())?,
        VoltageEnvelope::new(x + gap, Real::from(10))?,
    ))
}

/// Generate decimal or ratio text with two positive digit strings. Malformed inputs
/// separate them by an underscore. Omitted fields carry no text.
fn field_value(kind: &str, digits: usize, rng: &mut Rng) -> Option<String> {
    let number = |rng: &mut Rng| -> String {
        (0..digits.max(1))
            .map(|i| {
                let low = u64::from(i == 0);
                char::from(b'0' + (low + rng.below(10 - low)) as u8)
            })
            .collect()
    };
    match kind {
        "decimal" => {
            let whole = number(rng);
            Some(format!("{whole}.{}", number(rng)))
        }
        "rational" => {
            let (p, q) = (number(rng), number(rng));
            Some(format!("{p}/{q}"))
        }
        "malformed" => Some(format!("{}_{}", number(rng), number(rng))),
        "omitted" => None,
        _ => unreachable!("unknown field kind {kind}"),
    }
}

/// Source field forms exercised by intake sweeps and mixed seeded cases.
const FIELD_KINDS: [&str; 4] = ["decimal", "rational", "malformed", "omitted"];

/// A tscircuit-style bundle. `records` circuit records each carry two exact
/// fields; `pins` package pins carry exact voltage bounds; the footprint
/// carries `parameters` numeric parameters; `routes` routes and fabrication
/// outputs scale with `routes`.
struct BundleShape {
    /// Circuit records, each with two exact-field slots.
    records: usize,
    /// Digits per numeric component of a circuit field, clamped to at least one.
    digits: usize,
    /// Power pins with explicit voltage bounds in the generated package.
    pins: usize,
    /// Millimetre-valued parameters on the generated footprint.
    parameters: usize,
    /// Count of route records and also of fabrication records.
    routes: usize,
}

/// Build a synthetic EDA bundle with one exact model reference and the requested repeated records.
fn bundle(kind: &str, shape: &BundleShape, rng: &mut Rng) -> EdaAuthoringBundle {
    let circuit_records = (0..shape.records)
        .map(|index| CircuitJsonSourceRecord {
            id: format!("R{index}"),
            kind: "resistor".into(),
            reference: Some(format!("R{index}")),
            nets: vec![format!("N{index}"), format!("N{}", index + 1)],
            exact_fields: vec![
                EdaExactField {
                    field: "resistance".into(),
                    value: field_value(kind, shape.digits, rng),
                    unit: Some("ohm".into()),
                },
                EdaExactField {
                    field: "tolerance".into(),
                    value: field_value(kind, shape.digits, rng),
                    unit: Some("%".into()),
                },
            ],
        })
        .collect();
    let parameters: Vec<String> = (0..shape.parameters)
        .map(|index| format!("p{index}={}mm", 1 + index % 7))
        .collect();
    EdaAuthoringBundle {
        source: source(),
        part: part_id(0),
        variant: variant_id(),
        display_name: "Atlas board".into(),
        circuit_records,
        footprint: Some(EdaFootprintString {
            handle: "footprint:generated".into(),
            expression: format!("soic:{}", parameters.join(",")),
        }),
        model_references: vec![GeneratedModelReference {
            handle: "model:body".into(),
            owner: "hypercad".into(),
            format: "step".into(),
            uri: None,
            units: Some("mm".into()),
            status: EdaModelStatus::Exact,
        }],
        package: Some(EdaPackageMetadata {
            name: "QFN".into(),
            handle: "package:qfn".into(),
            terminal_count: Some(shape.pins),
            pins: (0..shape.pins)
                .map(|index| EdaPackagePin {
                    terminal: format!("p{index}"),
                    name: format!("P{index}"),
                    function: PinFunction::Power,
                    voltage_min: Some("0".into()),
                    voltage_max: Some(format!("{}.3", 1 + index % 5)),
                })
                .collect(),
        }),
        routes: (0..shape.routes)
            .map(|index| AutorouterOutputRecord {
                route_id: format!("route:{index}"),
                net: format!("N{index}"),
                geometry_handle: Some(format!("trace:{index}")),
                units: Some("mm".into()),
                exact_grid: Some("0.05".into()),
                status: EdaRouteStatus::Exact,
            })
            .collect(),
        fabrication: (0..shape.routes)
            .map(|index| FabricationOutputRecord {
                artifact_id: format!("fab:{index}"),
                format: "gerber-x2".into(),
                process: ProcessKind::Pcb,
                readiness: EdaFabricationReadiness::Ready,
                notes: Vec::new(),
            })
            .collect(),
    }
}

/// Completed intake with its graph, handoffs and report. Review and unknown-bearing
/// statuses count as completed imports. Resource nodes include successful parsed facts.
struct Intake(
    /// Retained response from the EDA authoring importer.
    EdaAuthoringImportResult,
);
/// Measure import completion and the number of entries in seven report categories.
impl Outcome for Intake {
    /// Rejection fails the sample. Qualified imports remain valid for this workload.
    fn succeeded(&self) -> bool {
        self.0.status != EdaIntakeStatus::Rejected
    }
    /// Name the intake status when the harness requests a failure diagnostic.
    fn reason(&self) -> Option<String> {
        Some(format!("{:?}", self.0.status))
    }
    /// Sum parsed and qualified report entries. Warnings and summary counters are separate.
    fn shape(&self) -> Option<Shape> {
        let report = &self.0.import_report;
        let issues = report.parsed_assertions.len()
            + report.rejected_fields.len()
            + report.lossy_conversions.len()
            + report.stale_sources.len()
            + report.unresolved_references.len()
            + report.license_notes.len()
            + report.review_requirements.len();
        Some(Shape {
            nodes: issues as u64,
            depth: 0,
            bits: 0,
        })
    }
}

/// Register graph, strict electrical decision and EDA import workloads and emit the selected atlas.
fn main() {
    let mut atlas = Atlas::from_args("hyperparts");
    #[cfg(feature = "dispatch-trace")]
    let _recording = atlas.config().counters.then(|| {
        atlas.counter("dispatch events", dispatch_events);
        hyperreal::dispatch_trace::recording_scope()
    });
    let families = powers_of_two(0, 14);

    atlas.operation(
        "graph",
        "build part graph",
        "part families",
        "Construct and insert families (one variant each) into a new graph; rich families carry three terminals with an exact voltage envelope, an interface and, for every other family, a geometry handle.",
    );
    for (kind, rich) in [("minimal", false), ("rich", true)] {
        atlas.sweep(
            kind,
            &families,
            |n, _| n as usize,
            |&n| Built(graph(n, rich)),
        );
    }

    // Queries read the graph without caching anything on it, so one built
    // graph serves every call; building one per call would dominate the run.
    atlas.reuse_inputs(true);
    atlas.operation(
        "graph",
        "query_parts",
        "part families",
        "Rank families against one constraint over a graph of rich families: a name every family matches, a name none matches, geometry (half match), an interface (all match), or a capability target present in the graph.",
    );
    /// Construct a fresh query constraint for each generated graph.
    type Constraint = fn() -> PartConstraint;
    let constraints: [(&str, Constraint); 5] = [
        ("name, all match", || {
            PartConstraint::FamilyNameContains("Family".into())
        }),
        ("name, none match", || {
            PartConstraint::FamilyNameContains("absent".into())
        }),
        ("geometry, half match", || PartConstraint::HasGeometry),
        ("interface, all match", || PartConstraint::HasInterface),
        ("capability target", || {
            PartConstraint::HasCapabilityTarget(TARGET.into())
        }),
    ];
    for (kind, constraint) in constraints {
        atlas.sweep(
            kind,
            &families,
            |n, _| {
                let mut graph = graph(n as usize, true);
                graph.add_capability(capability(0, TARGET));
                (
                    graph,
                    PartQuery {
                        constraints: vec![constraint()],
                    },
                )
            },
            |(graph, query)| Found(graph.query_parts(query)),
        );
    }
    atlas.grid(
        "name constraints, all match",
        ("part families", &powers_of_two(0, 12)),
        ("constraints per query", &powers_of_two(0, 6)),
        |n, c, _| {
            (
                graph(n as usize, true),
                PartQuery {
                    constraints: (0..c as usize)
                        .map(|_| PartConstraint::FamilyNameContains("Family".into()))
                        .collect(),
                },
            )
        },
        |(graph, query)| Found(graph.query_parts(query)),
    );

    atlas.operation(
        "graph",
        "capabilities_for_target",
        "typed capabilities",
        "Collect the capabilities producing a target; the target is produced by every capability, only the last, or none.",
    );
    let counts = powers_of_two(0, 16);
    for kind in ["all", "last", "miss"] {
        atlas.sweep(
            kind,
            &counts,
            |n, _| capabilities(n as usize, kind),
            |graph| graph.capabilities_for_target(TARGET).len(),
        );
    }
    atlas.operation(
        "graph",
        "has_capability_target",
        "typed capabilities",
        "Short-circuiting existence test for a capability target; found at the first capability, at the last, or missing (every capability scanned).",
    );
    for kind in ["all", "last", "miss"] {
        atlas.sweep(
            kind,
            &counts,
            |n, _| capabilities(n as usize, kind),
            |graph| u8::from(graph.has_capability_target(TARGET)),
        );
    }

    atlas.operation(
        "graph",
        "safe_connection by graph size",
        "part families",
        "Decide whether two terminals in a graph of rich families can be connected: power to power with overlapping exact envelopes, power to ground, or signal to signal (lookup plus decision).",
    );
    for (kind, left, right, expected) in [
        ("power-power", "vcc", "vcc", ConnectionDecision::Safe),
        ("power-ground", "vcc", "gnd", ConnectionDecision::Unsafe),
        ("signal-signal", "io", "io", ConnectionDecision::Safe),
    ] {
        atlas.sweep(
            kind,
            &families,
            |n, rng| {
                let n = n as usize;
                let (a, b) = (rng.below(n as u64) as usize, rng.below(n as u64) as usize);
                (graph(n, true), a, b)
            },
            |(graph, a, b)| decide(graph, (*a, left), (*b, right), Some(expected)),
        );
    }

    // Exact bounds may cache approximations, so each call gets fresh ones.
    atlas.reuse_inputs(false);
    let bits = powers_of_two(0, 12);
    atlas.operation(
        "exact facts",
        "safe_connection by voltage bits",
        "bound operand bits",
        "Power-to-power decision for envelopes [a, a + b] and [a + b / 2, a + 2b] whose bounds have operands of growing size. The call builds the graph and must return Safe. Mixed seeded pairs accept either decided verdict.",
    );
    for kind in ["integer", "rational", "irrational"] {
        atlas.sweep(
            kind,
            &bits,
            |m, rng| {
                let (a, b) = (bound(kind, m as u32, rng), bound(kind, m as u32, rng));
                let half = (b.clone() / Real::from(2)).expect("nonzero divisor");
                Ok((
                    VoltageEnvelope::new(a.clone(), a.clone() + b.clone())?,
                    VoltageEnvelope::new(a.clone() + half, a + b.clone() + b)?,
                ))
            },
            |pair| rail_decision(pair, Some(ConnectionDecision::Safe)),
        );
    }
    atlas.fuzz(
        "mixed kinds",
        &powers_of_two(0, 10),
        |m, rng| {
            let kinds = ["integer", "rational", "irrational"];
            let pick = |rng: &mut Rng| {
                let kind = kinds[rng.below(3) as usize];
                bound(kind, rng.range(1, m as i64) as u32, rng)
            };
            let (a, b, c, d) = (pick(rng), pick(rng), pick(rng), pick(rng));
            Ok((
                VoltageEnvelope::new(a.clone(), a + b)?,
                VoltageEnvelope::new(c.clone(), c + d)?,
            ))
        },
        |pair| rail_decision(pair, None),
    );

    atlas.operation(
        "exact facts",
        "safe_connection near touching",
        "envelope gap exponent k (gap 2^-k)",
        "Build a two-rail graph for [1, x] and [x + 2^-k, 10]. Every positive gap requires an Unsafe verdict.",
    );
    /// Exact shared endpoint families for disjoint and touching rails.
    const ENDPOINTS: [&str; 3] = ["rational 7/3", "sqrt(2)", "pi"];
    for kind in ENDPOINTS {
        atlas.sweep(
            kind,
            &bits,
            |k, _| {
                adjacent_rails(
                    kind,
                    Real::from(2).powi_i64(-(k as i64)).expect("positive base"),
                )
            },
            |pair| rail_decision(pair, Some(ConnectionDecision::Unsafe)),
        );
    }
    atlas.operation(
        "exact facts",
        "safe_connection touching",
        "voltage gap",
        "Build a two-rail graph for [1, x] and [x, 10]. Their shared closed endpoint requires a Safe verdict.",
    );
    for kind in ENDPOINTS {
        atlas.sweep(
            kind,
            &[0.0],
            |_, _| adjacent_rails(kind, Real::zero()),
            |pair| rail_decision(pair, Some(ConnectionDecision::Safe)),
        );
    }

    atlas.operation(
        "exact facts",
        "interval validation",
        "bound operand bits",
        "Validate min <= max while constructing an exact voltage envelope and an exact assertion interval from bounds of growing size.",
    );
    for kind in ["integer", "rational", "irrational"] {
        atlas.sweep(
            kind,
            &bits,
            |m, rng| {
                let a = bound(kind, m as u32, rng);
                let b = bound(kind, m as u32, rng);
                (a.clone(), a + b)
            },
            |(min, max)| {
                let envelope = VoltageEnvelope::new(min.clone(), max.clone()).is_ok();
                let interval = AssertionValue::interval(min.clone(), max.clone()).is_ok();
                envelope && interval
            },
        );
    }

    let base = BundleShape {
        records: 4,
        digits: 4,
        pins: 4,
        parameters: 4,
        routes: 2,
    };
    atlas.operation(
        "eda intake",
        "import bundle by circuit records",
        "circuit records",
        "Import a tscircuit-style bundle whose circuit records carry two exact fields each (the bundle is cloned in the call); exact decimals, p/q rationals, malformed values (rejected) or omitted values (unknown).",
    );
    let records = powers_of_two(0, 13);
    for kind in FIELD_KINDS {
        atlas.sweep(
            kind,
            &records,
            |n, rng| {
                bundle(
                    kind,
                    &BundleShape {
                        records: n as usize,
                        ..base
                    },
                    rng,
                )
            },
            |bundle| Intake(import_eda_authoring_bundle(bundle.clone())),
        );
    }
    atlas.operation(
        "eda intake",
        "import bundle by value digits",
        "decimal digits per value part",
        "Import a four-record bundle whose exact field values have growing digit counts (integer and fraction parts, or numerator and denominator).",
    );
    let digits = powers_of_two(0, 14);
    for kind in ["decimal", "rational"] {
        atlas.sweep(
            kind,
            &digits,
            |d, rng| {
                bundle(
                    kind,
                    &BundleShape {
                        digits: d as usize,
                        ..base
                    },
                    rng,
                )
            },
            |bundle| Intake(import_eda_authoring_bundle(bundle.clone())),
        );
    }
    atlas.fuzz(
        "mixed field kinds",
        &ladder(1, 4096, 7),
        |d, rng| {
            let digits = rng.range(1, d as i64) as usize;
            let records = rng.range(1, 32) as usize;
            bundle(
                FIELD_KINDS[rng.below(4) as usize],
                &BundleShape {
                    records,
                    digits,
                    ..base
                },
                rng,
            )
        },
        |bundle| Intake(import_eda_authoring_bundle(bundle.clone())),
    );
    atlas.operation(
        "eda intake",
        "import bundle by package size",
        "pins, footprint parameters or routes",
        "Import a bundle as one section grows: package pins with exact voltage bounds, numeric footprint parameters, or route and fabrication records.",
    );
    let sizes = powers_of_two(0, 13);
    for kind in ["package pins", "footprint parameters", "routes"] {
        atlas.sweep(
            kind,
            &sizes,
            |n, rng| {
                let n = n as usize;
                let shape = match kind {
                    "package pins" => BundleShape { pins: n, ..base },
                    "footprint parameters" => BundleShape {
                        parameters: n,
                        ..base
                    },
                    _ => BundleShape { routes: n, ..base },
                };
                bundle("decimal", &shape, rng)
            },
            |bundle| Intake(import_eda_authoring_bundle(bundle.clone())),
        );
    }
    atlas.finish();
}

/// Independent checks on the mathematical families used by the atlas.
#[cfg(test)]
mod tests {
    use super::*;

    /// A three-bit input of four previously produced the rational square root of nine.
    #[test]
    fn irrational_series_excludes_perfect_squares() {
        for seed in 1..=32 {
            let value = bound("irrational", 3, &mut Rng::new(seed));
            let operand: i64 = Rng::new(seed).decimal(3).parse().unwrap();
            let square = &value * &value;
            assert_eq!(
                square.exact_rational(),
                Some(Rational::new(4 * operand + 3))
            );
            assert!(
                value.exact_rational().is_none(),
                "seed {seed} produced a rational bound"
            );
        }
    }

    /// Positive dyadic gaps separate closed intervals at all three endpoint types.
    /// Exact zero gives contact. A reversed expected verdict must fail the sample.
    #[test]
    fn adjacent_rails_require_the_geometric_verdict() {
        for kind in ["rational 7/3", "sqrt(2)", "pi"] {
            let contact = adjacent_rails(kind, Real::zero());
            let answer = rail_decision(&contact, Some(ConnectionDecision::Safe)).unwrap();
            assert!(!answer.evidence.facts.is_empty());
            assert!(rail_decision(&contact, Some(ConnectionDecision::Unsafe)).is_err());
            for k in [1, 64, 4096, 8192] {
                let separated = adjacent_rails(kind, Real::from(2).powi_i64(-k).unwrap());
                let answer = rail_decision(&separated, Some(ConnectionDecision::Unsafe)).unwrap();
                assert_eq!(answer.value, ConnectionDecision::Unsafe);
                assert!(rail_decision(&separated, Some(ConnectionDecision::Safe)).is_err());
            }
        }
    }

    /// Keep absent terminals, undecided polarities and invalid envelope setup visible.
    #[test]
    fn connection_failures_retain_the_reason() {
        let graph = graph(1, true);
        assert!(
            decide(&graph, (0, "vcc"), (0, "missing"), None)
                .unwrap_err()
                .contains("MissingTerminal")
        );
        assert!(
            decide(&graph, (0, "vcc"), (0, "io"), None)
                .unwrap_err()
                .contains("Unknown")
        );
        let invalid = Err(hyperparts::PartsError::InvalidVoltageEnvelope);
        assert!(
            rail_decision(&invalid, None)
                .unwrap_err()
                .contains("InvalidVoltageEnvelope")
        );
    }

    /// Imported records keep valid, rejected and omitted fields distinguishable
    /// even though each of these bundles contains enough data for intake to complete.
    #[test]
    fn source_field_forms_retain_their_intake_evidence() {
        let shape = BundleShape {
            records: 2,
            digits: 3,
            pins: 1,
            parameters: 1,
            routes: 1,
        };
        for (kind, status, rejected, unknown) in [
            ("decimal", EdaIntakeStatus::Accepted, 0, 0),
            ("rational", EdaIntakeStatus::Accepted, 0, 0),
            ("malformed", EdaIntakeStatus::NeedsReview, 4, 0),
            ("omitted", EdaIntakeStatus::AcceptedWithUnknowns, 0, 4),
        ] {
            let result = Intake(import_eda_authoring_bundle(bundle(
                kind,
                &shape,
                &mut Rng::new(5),
            )));
            assert_eq!(result.0.status, status, "{kind}");
            assert!(result.succeeded());
            assert_eq!(result.0.import_report.rejected_fields.len(), rejected);
            assert_eq!(result.0.import_report.unknown_field_count, unknown);
            assert!(
                result.shape().unwrap().nodes
                    >= result.0.import_report.parsed_assertions.len() as u64
            );
        }
    }
}
