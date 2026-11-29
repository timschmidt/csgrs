//! Performance atlas for Hyperbrep-IO: bounded ISO 10303-21 syntax, exact
//! STEP import, and exact faceted and advanced STEP export, across file size,
//! model complexity, nesting depth, numeric lexeme size and unit-chain depth.
//!
//! Axes:
//! - file size (KiB) of synthetic Part 21 exchanges of points, references,
//!   complex instances and long strings;
//! - nesting depth of one aggregate, and digits or exponent of one numeric
//!   lexeme;
//! - model complexity of native Hyperbrep solids: profile vertices of a
//!   convex or comb (concave) prism, holes in a machined plate, bodies in an
//!   assembly, and steps of a revolved shaft;
//! - denominator exponent in cuboid corner coordinates, including a series
//!   with a factor of three that survives reduction;
//! - depth of a conversion chain ending at the metre, with factors 1 and 25.4.
//!
//! Write operations serialize from a native model built outside the timer.
//! Read operations start from STEP text written outside the timer by the same
//! crate. Round trips do both and compare the total face count across bodies.
//!
//! Run through `scripts/perf-atlas/run.sh`, or directly:
//! `cargo run --release -p hyperbrep-io --example perf_atlas -- --out atlas.json [--quick] [--resources]`.
//! With `--resources`, written files report their entity count; imported
//! models report their vertices, edges and faces as `nodes`. Rational widths
//! count numerator plus denominator bits. Imports inspect explicit vertex
//! coordinates, numeric materialization inspects the parsed literals, and unit
//! resolution inspects the exact scale. Traversal reports maximum value depth.
use std::cell::RefCell;
use std::collections::HashMap;
use std::fmt::Write as _;
use std::rc::Rc;

use hyperbrep::{BodySet, OperationContext, Point2, Point3, Real, WorkBudget, builder};
use hyperbrep_io::part21::{self, ReadLimits, Value, ValueKind};
use hyperbrep_io::step::{
    ImportLimits, ImportedRepresentation, StepBody, StepFile, StepReadOptions, StepWriteOptions,
    WriteLimits, write_advanced, write_faceted,
};
use perf_atlas::{Atlas, Rng, Shape, Shaped, powers_of_two};

/// Share the metre-based unit fixture with the STEP unit conformance tests.
#[path = "../tests/support/mod.rs"]
mod support;

/// Heap accounting for `--resources` runs; only this atlas binary installs it.
#[global_allocator]
static ALLOCATOR: perf_atlas::CountingAllocator = perf_atlas::CountingAllocator;

/// Syntax envelope for the generated DATA sections, including deeply nested aggregates.
const SYNTAX: ReadLimits = ReadLimits {
    input_bytes: 1 << 30,
    tokens: usize::MAX,
    token_bytes: 1 << 28,
    nesting_depth: 1 << 20,
    values: usize::MAX,
    records: usize::MAX,
    entities: usize::MAX,
    sections: 256,
};

/// Accept the synthetic Part 21 sizes and permit up to 256 MiB of decoded header text.
fn read_options() -> StepReadOptions {
    StepReadOptions {
        syntax: SYNTAX,
        header_text_bytes: 1 << 28,
    }
}

/// Lift the visit, scalar, text, edge-use and knot count limits for these sweeps.
/// Keep the default numeric lexeme and unit-scale limits active.
fn import_limits() -> ImportLimits {
    ImportLimits {
        entity_visits: usize::MAX,
        scalars: usize::MAX,
        text_bytes: usize::MAX,
        edge_uses: usize::MAX,
        spline_knots: usize::MAX,
        ..ImportLimits::default()
    }
}

/// Select metre output and a fixed file name and timestamp. Permit up to 1 GiB
/// of output and keep the default numeric limits.
fn write_options() -> StepWriteOptions<'static> {
    StepWriteOptions {
        limits: WriteLimits {
            output_bytes: 1 << 30,
            entities: usize::MAX,
            edge_uses: usize::MAX,
            ..WriteLimits::default()
        },
        ..StepWriteOptions::new("atlas.step", "2026-11-27T00:00:00")
    }
}

/// Use strict decisions with ten million refinements and one million promotions per invocation.
fn context() -> OperationContext {
    OperationContext::strict(WorkBudget {
        refinements: 10_000_000,
        promotions: 1_000_000,
    })
}

/// `n / 1000` metres, a terminating decimal.
fn mm(n: i64) -> Real {
    (Real::from(n) / Real::from(1000)).expect("nonzero divisor")
}

/// Convert two integer millimetre coordinates to a planar point in metres.
fn point(x: i64, y: i64) -> Point2 {
    Point2::new(mm(x), mm(y))
}

/// `n` vertices on the convex parabola `y = x^2`, closed by its chord.
fn convex_profile(n: usize) -> Vec<Point2> {
    let n = n as i64;
    (0..n)
        .map(|i| point(i - n / 2, (i - n / 2).pow(2)))
        .collect()
}

/// A comb with `teeth` rectangular teeth: `4 * teeth + 2` vertices, concave.
fn comb_profile(teeth: usize) -> Vec<Point2> {
    let teeth = teeth as i64;
    let mut out = vec![point(0, 0), point(2 * teeth, 0)];
    for t in (0..teeth).rev() {
        out.extend([
            point(2 * t + 2, 5),
            point(2 * t + 1, 5),
            point(2 * t + 1, 2),
            point(2 * t, 2),
        ]);
    }
    out
}

/// A square plate with a grid of `holes` square through-holes.
fn plate(holes: usize) -> Option<BodySet> {
    let side = (holes as f64).sqrt().ceil().max(1.0) as i64;
    let width = 3 * side + 1;
    let outer = [
        point(0, 0),
        point(width, 0),
        point(width, width),
        point(0, width),
    ];
    let holes: Vec<Vec<Point2>> = (0..holes as i64)
        .map(|h| {
            let (x, y) = (1 + 3 * (h % side), 1 + 3 * (h / side));
            vec![
                point(x, y),
                point(x + 2, y),
                point(x + 2, y + 2),
                point(x, y + 2),
            ]
        })
        .collect();
    builder::extrude_region(&outer, &holes, Real::zero(), mm(5)).ok()
}

/// A turned shaft: a radius/axial staircase profile with `steps` shoulders.
fn shaft(steps: usize) -> Option<BodySet> {
    let steps = steps.max(1) as i64;
    let mut profile = vec![point(1, 0)];
    for s in 0..steps {
        let radius = 2 + (steps - s);
        profile.push(point(radius, 3 * s));
        profile.push(point(radius, 3 * s + 3));
    }
    profile.push(point(1, 3 * steps));
    builder::revolve(&profile).ok()
}

/// Extrude the selected profile by seven millimetres. Comb axis values have
/// four vertices per tooth plus two along the base. Return no model for a
/// cardinality the selected recipe cannot represent.
fn prism(kind: &str, n: usize) -> Option<BodySet> {
    let profile = match kind {
        "convex prism" if n >= 3 => convex_profile(n),
        "comb prism" if n >= 6 && (n - 2).is_multiple_of(4) => comb_profile((n - 2) / 4),
        "convex prism" | "comb prism" => return None,
        other => unreachable!("unknown prism kind {other}"),
    };
    builder::extrude(&profile, Real::zero(), mm(7)).ok()
}

/// Build separate body occurrences. Cuboids grow in X and have a millimetre
/// of clearance in Y. Identical cylinders share placement in distinct models.
fn assembly(count: usize, cylinders: bool) -> Option<Vec<BodySet>> {
    (0..count as i64)
        .map(|i| {
            let body = if cylinders {
                builder::cylinder(mm(2), mm(5)).ok()?
            } else {
                builder::cuboid(
                    Point3::new(Real::zero(), mm(3 * i), Real::zero()),
                    Point3::new(mm(1 + i), mm(3 * i + 2), mm(3)),
                )
                .ok()?
            };
            Some(body)
        })
        .collect()
}

/// Select every solid in model order, assigning each occurrence the same STEP name.
fn step_bodies<'a>(sets: impl IntoIterator<Item = &'a BodySet>) -> Vec<StepBody<'a>> {
    sets.into_iter()
        .flat_map(|set| {
            set.bodies().map(|solid| StepBody {
                solid,
                name: "body",
            })
        })
        .collect()
}

/// Entity definitions in a written exchange, as `nodes`.
fn written(text: Result<String, String>) -> Shaped<Result<String, String>> {
    Shaped::new(text, |text| {
        text.as_ref().ok().map(|text| Shape {
            nodes: text.lines().filter(|line| line.starts_with('#')).count() as u64,
            depth: 0,
            bits: 0,
        })
    })
}

/// Write planar polygonal bodies and keep the representation ID for reimport.
/// Convert operation and exchange errors to atlas failure messages.
fn faceted(bodies: &[StepBody<'_>]) -> Result<(String, u64), String> {
    let output = write_faceted(bodies, &write_options(), &context())
        .result
        .map_err(|e| format!("{e:?}"))?
        .map_err(|e| format!("{:?}", e.kind))?;
    let representation = output.representation();
    Ok((output.into_text(), representation))
}

/// Write an advanced representation with explicit edge topology and retain its ID.
/// Surface, numeric and operation failures are reported by the timing harness.
fn advanced(bodies: &[StepBody<'_>]) -> Result<(String, u64), String> {
    let output = write_advanced(bodies, &write_options(), &context())
        .result
        .map_err(|e| format!("{e:?}"))?
        .map_err(|e| format!("{:?}", e.kind))?;
    let representation = output.representation();
    Ok((output.into_text(), representation))
}

/// Write with the named writer, keeping only the text.
fn write_text(writer: &str, bodies: &[StepBody<'_>]) -> Shaped<Result<String, String>> {
    let output = if writer == "advanced" {
        advanced(bodies)
    } else {
        faceted(bodies)
    };
    written(output.map(|(text, _)| text))
}

/// Decode the file and import the selected representation under the strict geometry budget.
fn import(text: &str, representation: u64) -> Result<ImportedRepresentation, String> {
    let file = StepFile::read(text.as_bytes(), &read_options()).map_err(|e| format!("{e:?}"))?;
    file.import_representation(representation, &import_limits(), &context())
        .result
        .map_err(|e| format!("{e:?}"))?
        .map_err(|e| format!("{:?}", e.kind))
}

/// Largest counted rational width when the scalar graph fits the traversal budget.
fn bits(value: &Real) -> Option<u64> {
    Some(Shape::from_scalars([value], 1 << 16, perf_atlas::ScalarNodes::Maximum)?.bits)
}

/// Count imported vertices, edges and faces. Measure rational width only for vertices
/// that expose explicit coordinates, skipping implicit vertex definitions.
fn imported(
    result: Result<ImportedRepresentation, String>,
) -> Shaped<Result<ImportedRepresentation, String>> {
    Shaped::new(result, |result| {
        let representation = result.as_ref().ok()?;
        let mut shape = Shape::default();
        for body in representation.bodies() {
            let counts = body.model().counts();
            shape.nodes += (counts.vertices + counts.edges + counts.faces) as u64;
            for vertex in body.vertices() {
                if let Some(p) = vertex.vertex.point().try_coordinates() {
                    shape.bits = shape
                        .bits
                        .max(bits(&p.x)?.max(bits(&p.y)?).max(bits(&p.z)?));
                }
            }
        }
        Some(shape)
    })
}

/// Shared native fixture for one series point. A failed construction has no body sets.
type Models = Option<Rc<Vec<BodySet>>>;
/// Cached STEP document and representation ID for one successfully written fixture.
type Text = Option<Rc<(String, u64)>>;

thread_local! {
    /// Native fixtures keyed by model kind and complexity, including failed builds.
    static MODELS: RefCell<HashMap<(&'static str, usize), Models>> = RefCell::default();
    /// Prewritten inputs for read operations, including refusals on constructed models.
    static TEXTS: RefCell<HashMap<(&'static str, usize), Text>> = RefCell::default();
}

/// A model for one complexity kind, or `None` if construction failed.
fn model(kind: &'static str, n: usize) -> Models {
    if let Some(models) = MODELS.with(|cache| cache.borrow().get(&(kind, n)).cloned()) {
        return models;
    }
    let models = build(kind, n).map(Rc::new);
    MODELS.with(|cache| cache.borrow_mut().insert((kind, n), models.clone()));
    models
}

/// Construct a prism, plate, shaft or assembly for a registered series. Propagate a builder refusal as missing input.
fn build(kind: &str, n: usize) -> Option<Vec<BodySet>> {
    match kind {
        "convex prism" | "comb prism" => prism(kind, n).map(|b| vec![b]),
        "machined plate" => plate(n).map(|b| vec![b]),
        "cuboid assembly" => assembly(n, false),
        "cylinder assembly" => assembly(n, true),
        "turned shaft" => shaft(n).map(|b| vec![b]),
        other => unreachable!("unknown model kind {other}"),
    }
}

/// The writer that exports a kind: curved kinds need the advanced writer.
fn writer_for(kind: &str) -> &'static str {
    match kind {
        "cylinder assembly" | "turned shaft" => "advanced",
        _ => "faceted",
    }
}

/// STEP text and representation ID for a kind, written outside the timer.
fn step_text(kind: &'static str, n: usize) -> Text {
    if let Some(text) = TEXTS.with(|cache| cache.borrow().get(&(kind, n)).cloned()) {
        return text;
    }
    let sets = model(kind, n)?;
    let bodies = step_bodies(sets.iter());
    let result = if writer_for(kind) == "advanced" {
        advanced(&bodies)
    } else {
        faceted(&bodies)
    };
    let text = result.ok().map(Rc::new);
    TEXTS.with(|cache| cache.borrow_mut().insert((kind, n), text.clone()));
    text
}

/// One synthetic DATA entity of the given kind with ID `id`.
fn entity(kind: &str, id: usize, rng: &mut Rng, out: &mut String) {
    let coordinate = |rng: &mut Rng| format!("{}.{:03}", rng.range(-999, 999), rng.below(1000));
    match kind {
        "points" => {
            let (x, y, z) = (coordinate(rng), coordinate(rng), coordinate(rng));
            let _ = writeln!(out, "#{id}=CARTESIAN_POINT('',({x},{y},{z}));");
        }
        "references" => {
            let pick = |rng: &mut Rng| 1 + rng.below(id as u64) as usize;
            let (a, b, c) = (pick(rng), pick(rng), pick(rng));
            let _ = writeln!(out, "#{id}=EDGE_CURVE('',#{a},#{b},#{c},.T.);");
        }
        "complex" => {
            let _ = writeln!(
                out,
                "#{id}=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));"
            );
        }
        _ => {
            let name: String = (0..48)
                .map(|_| char::from(b'a' + rng.below(26) as u8))
                .collect();
            let _ = writeln!(
                out,
                "#{id}=PRODUCT('{name}','it''s part {id}','\\X2\\00E9\\X0\\',(#1));"
            );
        }
    }
}

/// Wrap DATA records in a complete Part 21 exchange with a fixed automotive-design header.
fn envelope(data: &str) -> String {
    format!(
        "ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION(('atlas'),'2;1');\nFILE_NAME('atlas.step','2026-11-27T00:00:00',(''),(''),'','','');\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\nENDSEC;\nDATA;\n{data}ENDSEC;\nEND-ISO-10303-21;\n"
    )
}

/// A synthetic exchange of roughly `kib` KiB of entities of one kind.
fn synthetic(kind: &str, kib: usize, rng: &mut Rng) -> String {
    let mut data = String::new();
    let mut id = 1;
    while data.len() < kib * 1024 {
        entity(kind, id, rng, &mut data);
        id += 1;
    }
    envelope(&data)
}

/// Deepest value nesting below `value`, iterative so deep input cannot
/// overflow the traversal itself.
fn depth(value: Value<'_, '_>) -> u64 {
    let mut deepest = 0;
    let mut stack = vec![(value, 1u64)];
    while let Some((value, level)) = stack.pop() {
        deepest = deepest.max(level);
        stack.extend(value.children().map(|child| (child, level + 1)));
    }
    deepest
}

/// Parse, then visit every value of every entity (what an importer does).
fn traverse(text: &str) -> Result<(usize, u64), String> {
    let exchange = part21::parse(text.as_bytes(), &SYNTAX).map_err(|e| format!("{e:?}"))?;
    let mut deepest = 0;
    for entity in exchange.entities() {
        for component in entity.components() {
            for argument in component.arguments() {
                deepest = deepest.max(depth(argument));
            }
        }
    }
    Ok((exchange.entities().len(), deepest))
}

/// Attach the entity count and maximum argument-tree depth to a successful traversal.
fn traversed(result: Result<(usize, u64), String>) -> Shaped<Result<(usize, u64), String>> {
    Shaped::new(result, |result| {
        result.as_ref().ok().map(|&(nodes, depth)| Shape {
            nodes: nodes as u64,
            depth,
            bits: 0,
        })
    })
}

/// Parse and count entities.
fn parse(text: &str) -> Shaped<Result<usize, String>> {
    let result = part21::parse(text.as_bytes(), &SYNTAX)
        .map(|exchange| exchange.entities().len())
        .map_err(|e| format!("{e:?}"));
    Shaped::new(result, |result| {
        result.as_ref().ok().map(|&nodes| Shape {
            nodes: nodes as u64,
            depth: 0,
            bits: 0,
        })
    })
}

/// Return the largest materialized literal's stored rational width, or zero
/// for an exchange without numeric arguments. Propagate parse and scalar errors.
fn largest_literal_width(text: &str) -> Result<u64, String> {
    let exchange = part21::parse(text.as_bytes(), &SYNTAX).map_err(|e| format!("{e:?}"))?;
    let limits = part21::NumberLimits {
        digits: usize::MAX,
        exponent: usize::MAX,
    };
    let mut largest = 0;
    let mut stack: Vec<Value<'_, '_>> = exchange
        .entities()
        .flat_map(|entity| entity.components())
        .flat_map(|component| component.arguments())
        .collect();
    while let Some(value) = stack.pop() {
        match value.kind() {
            ValueKind::Real(number) | ValueKind::Integer(number) => {
                let real = number.to_real(&limits).map_err(|e| format!("{e:?}"))?;
                largest = largest.max(bits(&real).ok_or("incomplete numeric literal shape")?);
            }
            _ => stack.extend(value.children()),
        }
    }
    Ok(largest)
}

/// Parse and materialize every numeric argument, including nested literals.
/// A resource report reuses the width computed during this measured operation.
fn materialize(text: &str) -> Shaped<Result<u64, String>> {
    Shaped::new(largest_literal_width(text), |width| {
        Some(Shape {
            bits: *width.as_ref().ok()?,
            ..Shape::default()
        })
    })
}

/// Profile series used by both writers, the faceted reader and the round trip.
const PRISMS: [&str; 2] = ["convex prism", "comb prism"];

/// Profile cardinalities registered for the write, read and round-trip operations.
fn profile_axis(kind: &str) -> Vec<f64> {
    match kind {
        "convex prism" => powers_of_two(2, 10),
        "comb prism" => powers_of_two(0, 8)
            .into_iter()
            .map(|teeth| 4.0 * teeth + 2.0)
            .collect(),
        other => unreachable!("unknown prism kind {other}"),
    }
}

/// Generate the exact cuboid used in the writer’s coordinate precision sweep.
fn coordinate_cuboid(kind: &str, d: u32, rng: &mut Rng) -> Option<BodySet> {
    let base = if kind == "1 / 2^d" { 2 } else { 10 };
    let scale = Real::from(base).powi_i64(i64::from(d)).ok()?;
    let mut value = || {
        let k = rng.range(1, 999_999);
        let result = match kind {
            // Keep the last fractional digit nonzero after decimal reduction.
            "k / 10^d" => Real::from(if k % 10 == 0 { k - 1 } else { k }) / &scale,
            "1 / 2^d" => Real::one() / &scale,
            // Every nonzero corner coordinate must retain the prime factor three.
            "k / (3 * 10^d)" => {
                Real::from(if k % 3 == 0 { k - 1 } else { k }) / (&scale * Real::from(3))
            }
            other => unreachable!("unknown coordinate recipe {other}"),
        };
        result.expect("positive denominator")
    };
    let max = Point3::new(value(), value(), value());
    builder::cuboid(Point3::origin(), max).ok()
}

/// Register the syntax, exchange and round-trip sweeps with shared inputs and write the selected atlas report.
fn main() {
    let mut atlas = Atlas::from_args("hyperbrep-io");
    // Inputs are STEP text or immutable native models, and building them
    // (megabytes of text, validated solids) costs far more than one call, so
    // one input serves every call of a point. Models may retain derived facts
    // such as bounds; writers only read them.
    atlas.reuse_inputs(true);
    let kib = powers_of_two(0, 14);

    atlas.operation(
        "part21",
        "parse by file size",
        "file size (KiB)",
        "Bounded Part 21 syntax parse of synthetic DATA sections: Cartesian points, entity references, complex instances, or long quoted strings with escapes.",
    );
    for kind in ["points", "references", "complex", "strings"] {
        atlas.sweep(
            kind,
            &kib,
            |m, rng| synthetic(kind, m as usize, rng),
            |text| parse(text),
        );
    }
    atlas.operation(
        "part21",
        "parse and traverse by file size",
        "file size (KiB)",
        "Parse, then visit every parameter value of every entity, as a typed importer does.",
    );
    for kind in ["points", "references"] {
        atlas.sweep(
            kind,
            &kib,
            |m, rng| synthetic(kind, m as usize, rng),
            |text| traversed(traverse(text)),
        );
    }
    atlas.operation(
        "part21",
        "to_step by file size",
        "file size (KiB)",
        "Canonical re-serialization of a parsed exchange (parsing outside the timer is not possible because the exchange borrows its input, so the call includes it).",
    );
    for kind in ["points", "strings"] {
        atlas.sweep(
            kind,
            &kib,
            |m, rng| synthetic(kind, m as usize, rng),
            |text| {
                let exchange =
                    part21::parse(text.as_bytes(), &SYNTAX).map_err(|e| format!("{e:?}"))?;
                exchange
                    .to_step(1 << 30)
                    .map(|out| out.len())
                    .map_err(|e| format!("{e:?}"))
            },
        );
    }
    atlas.operation(
        "part21",
        "parse by nesting depth",
        "aggregate nesting depth",
        "Parse one entity whose argument is an aggregate nested to the given depth; with traversal, every level is also visited.",
    );
    let depths = powers_of_two(0, 18);
    let nested = |d: f64, _: &mut Rng| {
        let d = d as usize;
        envelope(&format!("#1=A({}1{});\n", "(".repeat(d), ")".repeat(d)))
    };
    atlas.sweep("parse", &depths, nested, |text| parse(text));
    atlas.sweep("parse and traverse", &depths, nested, |text| {
        traversed(traverse(text))
    });
    atlas.operation(
        "part21",
        "materialize number by digits",
        "digits after the decimal point",
        "Parse one Cartesian point whose three coordinates have a leading 1 and the given number of fractional digits, then materialize each as an exact rational.",
    );
    let digits = powers_of_two(0, 16);
    for (kind, exponent) in [("plain", false), ("with E-exponent", true)] {
        atlas.sweep(
            kind,
            &digits,
            |d, rng| {
                let mut coordinate = || {
                    let digits: String = (0..d as usize)
                        .map(|_| char::from(b'0' + rng.below(10) as u8))
                        .collect();
                    if exponent {
                        format!("1.{digits}E-{}", d as usize)
                    } else {
                        format!("1.{digits}")
                    }
                };
                let (x, y, z) = (coordinate(), coordinate(), coordinate());
                envelope(&format!("#1=CARTESIAN_POINT('',({x},{y},{z}));\n"))
            },
            |text| materialize(text),
        );
    }
    atlas.operation(
        "part21",
        "materialize number by exponent",
        "decimal exponent",
        "Materialize 1.5E+e and 1.5E-e exactly: the stored rational grows with the exponent.",
    );
    let exponents = powers_of_two(0, 14);
    for (kind, sign) in [("positive exponent", '+'), ("negative exponent", '-')] {
        atlas.sweep(
            kind,
            &exponents,
            |e, _| {
                envelope(&format!(
                    "#1=CARTESIAN_POINT('',(1.5E{sign}{},0.,0.));\n",
                    e as usize
                ))
            },
            |text| materialize(text),
        );
    }

    // Limit fixture sizes because validated native construction occurs during setup.
    let counts = powers_of_two(0, 9);
    atlas.operation(
        "step write",
        "write_faceted by profile vertices",
        "profile vertices",
        "Exact faceted (planar polyloop) export of an extruded prism with a convex or comb-shaped (concave) profile.",
    );
    for kind in PRISMS {
        atlas.sweep(
            kind,
            &profile_axis(kind),
            |n, _| model(kind, n as usize),
            |sets| match sets {
                Some(sets) => write_text("faceted", &step_bodies(sets.iter())),
                None => written(Err("model construction failed".into())),
            },
        );
    }
    atlas.operation(
        "step write",
        "write by feature count",
        "holes, bodies or shoulders",
        "Exact export as one feature count grows: through-holes in a machined plate (faceted), disjoint cuboids in an assembly (faceted), cylinders in an assembly (advanced), or shoulders on a turned shaft (advanced; the shaft’s revolution surfaces are refused).",
    );
    let features = [
        "machined plate",
        "cuboid assembly",
        "cylinder assembly",
        "turned shaft",
    ];
    // The shaft fixture is refused by the writer and supplies no read input.
    let readable = &features[..3];
    for kind in features {
        atlas.sweep(
            kind,
            &counts,
            |n, _| model(kind, n as usize),
            |sets| match sets {
                Some(sets) => write_text(writer_for(kind), &step_bodies(sets.iter())),
                None => written(Err("model construction failed".into())),
            },
        );
    }
    atlas.operation(
        "step write",
        "write_advanced by profile vertices",
        "profile vertices",
        "Exact advanced (explicit edge/vertex topology) export of the same prisms.",
    );
    for kind in PRISMS {
        atlas.sweep(
            kind,
            &profile_axis(kind),
            |n, _| model(kind, n as usize),
            |sets| match sets {
                Some(sets) => write_text("advanced", &step_bodies(sets.iter())),
                None => written(Err("model construction failed".into())),
            },
        );
    }
    atlas.operation(
        "step write",
        "write_faceted by coordinate digits",
        "denominator exponent d",
        "Faceted export of a cuboid whose corner coordinates are k / 10^d (terminating), 1 / 2^d (terminating, d digits) or k / (3 * 10^d) (non-terminating, refused).",
    );
    let coordinate_digits = powers_of_two(0, 11);
    for kind in ["k / 10^d", "1 / 2^d", "k / (3 * 10^d)"] {
        atlas.sweep(
            kind,
            &coordinate_digits,
            |d, rng| coordinate_cuboid(kind, d as u32, rng),
            |set| match set {
                Some(set) => write_text("faceted", &step_bodies([set])),
                None => written(Err("model construction failed".into())),
            },
        );
    }

    atlas.operation(
        "step read",
        "import by profile vertices",
        "profile vertices",
        "Read a written faceted prism (syntax and header) and import its representation into a validated native solid.",
    );
    for kind in PRISMS {
        atlas.sweep(
            kind,
            &profile_axis(kind),
            |n, _| step_text(kind, n as usize),
            |text| match text {
                Some(entry) => imported(import(&entry.0, entry.1)),
                None => imported(Err("model construction or write failed".into())),
            },
        );
    }
    atlas.operation(
        "step read",
        "import by feature count",
        "holes or bodies",
        "Read and import written plates and assemblies.",
    );
    for &kind in readable {
        atlas.sweep(
            kind,
            &counts,
            |n, _| step_text(kind, n as usize),
            |text| match text {
                Some(entry) => imported(import(&entry.0, entry.1)),
                None => imported(Err("model construction or write failed".into())),
            },
        );
    }
    atlas.operation(
        "step read",
        "read header by profile vertices",
        "profile vertices",
        "Bounded syntax parse plus standard-header decoding of a written faceted prism, without geometry import.",
    );
    for kind in PRISMS {
        atlas.sweep(
            kind,
            &profile_axis(kind),
            |n, _| step_text(kind, n as usize),
            |text| {
                let entry = text.as_ref().ok_or("model construction or write failed")?;
                StepFile::read(entry.0.as_bytes(), &read_options())
                    .map(|file| file.syntax().entities().len())
                    .map_err(|e| format!("{e:?}"))
            },
        );
    }
    atlas.operation(
        "step read",
        "context_units by chain depth",
        "conversion-based unit chain depth",
        "Resolve a chain of conversion-based length units to an exact SI scale; factor 1 keeps the scale at 1, factor 25.4 grows it and can reach the conservative 65536-bit product limit.",
    );
    let chains = powers_of_two(0, 14);
    for (kind, factor) in [("factor 1", "1."), ("factor 25.4", "25.4")] {
        atlas.sweep(
            kind,
            &chains,
            |d, _| support::unit_chain(d as usize, factor),
            |text| {
                let units = StepFile::read(text.as_bytes(), &read_options())
                    .map_err(|e| format!("{e:?}"))
                    .and_then(|file| {
                        file.context_units(1, &import_limits())
                            .map_err(|e| format!("{:?}", e.kind))
                    });
                Shaped::new(units, |units| {
                    let units = units.as_ref().ok()?;
                    Some(Shape {
                        nodes: 0,
                        depth: 0,
                        bits: bits(&units.length.scale_to_si)?,
                    })
                })
            },
        );
    }

    atlas.operation(
        "round trip",
        "write, read and import",
        "profile vertices or features",
        "Write a native model, parse the text, import the representation, and compare face counts with the source; prisms by profile vertices, the rest by feature count.",
    );
    for kind in PRISMS.into_iter().chain(readable.iter().copied()) {
        let axis = if PRISMS.contains(&kind) {
            &profile_axis(kind)
        } else {
            &counts
        };
        atlas.sweep(
            kind,
            axis,
            |n, _| model(kind, n as usize),
            |sets| {
                let Some(sets) = sets else {
                    return imported(Err("model construction failed".into()));
                };
                let bodies = step_bodies(sets.iter());
                let written = if writer_for(kind) == "advanced" {
                    advanced(&bodies)
                } else {
                    faceted(&bodies)
                };
                let result = written.and_then(|(text, representation)| {
                    let imported = import(&text, representation)?;
                    let faces = |counts: hyperbrep::ModelCounts| counts.faces;
                    let source: usize = sets.iter().map(|set| faces(set.model().counts())).sum();
                    let back: usize = imported
                        .bodies()
                        .iter()
                        .map(|body| faces(body.model().counts()))
                        .sum();
                    if source == back {
                        Ok(imported)
                    } else {
                        Err(format!("face count changed: {source} -> {back}"))
                    }
                });
                imported(result)
            },
        );
    }
    atlas.finish();
}

#[cfg(test)]
/// Fixture contracts for the magnitudes and outcome classes reported by the atlas.
mod tests {
    use super::*;

    /// Each exported prism has one vertex per profile point on each cap.
    #[test]
    fn advertised_prism_vertices_match_both_caps() {
        for kind in PRISMS {
            for magnitude in profile_axis(kind).into_iter().take(2) {
                let n = magnitude as usize;
                let body = prism(kind, n).unwrap();
                assert_eq!(body.model().counts().vertices, 2 * n, "{kind} at {n}");
            }
        }
    }

    /// A nonrepresentable profile count cannot silently select a different prism.
    #[test]
    fn unrepresentable_vertex_counts_decline_construction() {
        assert!(prism("convex prism", 2).is_none());
        for n in [0, 2, 4, 7, 8] {
            assert!(prism("comb prism", n).is_none(), "requested {n} vertices");
        }
        assert_eq!(
            prism("convex prism", 3).unwrap().model().counts().vertices,
            6
        );
        assert_eq!(
            prism("comb prism", 6).unwrap().model().counts().vertices,
            12
        );
    }

    /// The advertised disjoint cuboids have a one-millimetre gap in the assembly.
    #[test]
    fn cuboid_assembly_has_separated_occurrences() {
        let bodies = assembly(3, false).unwrap();
        for pair in bodies.windows(2) {
            let left = pair[0].model().bounds().unwrap().unwrap();
            let right = pair[1].model().bounds().unwrap().unwrap();
            assert_eq!(right.mins.y - left.maxs.y, mm(1));
        }
    }

    /// The saved seed produced 582.00 in a series advertising two fractional places.
    #[test]
    fn terminating_cuboid_uses_its_advertised_decimal_places() {
        let mut rng = Rng::new(9);
        for kind in ["k / 10^d", "1 / 2^d"] {
            let body = coordinate_cuboid(kind, 2, &mut rng).unwrap();
            let max = body.model().bounds().unwrap().unwrap().maxs;
            for coordinate in [max.x, max.y, max.z] {
                assert!((&coordinate * Real::from(100)).is_integer());
                assert!(!(&coordinate * Real::from(10)).is_integer());
            }
        }
    }

    /// 1.5E-4 reduces to 3/20000, costing two numerator and fifteen denominator bits.
    #[test]
    fn materialization_reports_the_largest_stored_rational_width() {
        use perf_atlas::Outcome;
        let text = envelope("#1=A((1,1.5E-4),0.);\n");
        assert_eq!(
            materialize(&text).shape(),
            Some(Shape {
                bits: 17,
                ..Shape::default()
            })
        );
        assert_eq!(materialize("invalid").shape(), None);
    }

    /// The shaft series exercises the writer's outcome on a validated native revolution.
    #[test]
    fn stepped_shaft_reports_unsupported_revolution() {
        let shaft = shaft(1).unwrap();
        let error = write_advanced(&step_bodies([&shaft]), &write_options(), &context())
            .result
            .unwrap()
            .unwrap_err();
        assert!(matches!(
            error.kind,
            hyperbrep_io::step::WriteErrorKind::UnsupportedSurface(
                hyperbrep::SurfaceKind::Revolution
            )
        ));
    }

    /// Seed 11 used to cancel the factor three in all three coordinates.
    #[test]
    fn nonterminating_cuboid_is_rejected_by_the_exact_writer() {
        let body = coordinate_cuboid("k / (3 * 10^d)", 2, &mut Rng::new(11)).unwrap();
        let max = body.model().bounds().unwrap().unwrap().maxs;
        for coordinate in [max.x, max.y, max.z] {
            use num::Integer;
            let reduced = coordinate.exact_rational_ref().unwrap();
            assert!(reduced.denominator().is_multiple_of(&3_u8.into()));
        }
        let error = write_faceted(&step_bodies([&body]), &write_options(), &context())
            .result
            .unwrap()
            .unwrap_err();
        assert!(matches!(
            error.kind,
            hyperbrep_io::step::WriteErrorKind::NonTerminatingDecimal
        ));
    }
}
