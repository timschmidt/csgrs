# HyperBRep IO

HyperBRep IO is the pure Rust STEP interchange boundary for the Hyper workspace.
It owns bounded Part 21 syntax, source-entity accounting, exact unit conversion
and selected representation mapping. [HyperBRep] owns
geometry and topology; Hyperreal owns exact scalar arithmetic.

Import and export diagnostics expose their native causes through
`std::error::Error::source`. For example, a STEP reader error can carry
a Part 21 error with its input offset or a geometry error with its scalar
cause. The outer diagnostic retains the entity or selected body location.

## Architecture and scope

```text
STEP bytes ── explicit read limits ──► Part 21 Exchange
                                            │
                                  StepFile + representation selection
                                            │
                                  validated native HyperBRep bodies
                                            │
                              exact selected STEP writers + source maps
```

The [mapping contract] is the current authority for
accepted entities, supported families, units, limits and open work. Selected
faceted and advanced representations retain holes, directed edges and source
parameter maps. Supported analytic and spline mappings validate complete
edge/pcurve/surface images; unsupported content is reported explicitly.
Whole-document/product traversal, assembly import and general surface mappings
remain unfinished. Syntax success alone grants no geometric authority.

## Read bounded syntax

`part21::parse` takes explicit `ReadLimits`. Numeric lexemes and unknown records
remain addressable without materializing scalars. `NumberLimits` separately
bounds number materialization, which preserves admitted rational values exactly.
These limits do not bound all later scalar or geometric work.

```rust
use hyperbrep_io::part21::{parse, NumberLimits, ReadLimits, ValueKind};
use hyperreal::Real;

let input = b"ISO-10303-21;HEADER;FILE_DESCRIPTION((),'2;1');FILE_NAME('','',(),(),'','','');FILE_SCHEMA(('TEST'));ENDSEC;DATA;#1=POINT(9007199254740993.0);ENDSEC;END-ISO-10303-21;";
let exchange = parse(input, &ReadLimits::default())?;
let component = exchange.entity(1).unwrap().components().next().unwrap();
let ValueKind::Real(number) = component.arguments().next().unwrap().kind() else {
    panic!("expected a STEP real lexeme");
};
assert_eq!(number.to_real(&NumberLimits::default())?,
           Real::from(9_007_199_254_740_993_u64));
assert_eq!(exchange.unresolved_references().count(), 0);
let output = exchange.to_step(4096)?;
assert!(output.contains("9007199254740993.0"));
# Ok::<(), hyperbrep_io::part21::Error>(())
```

## Import a selected representation

`StepFile::read` parses the exchange and checks the header and DATA-section
declarations. Selecting a representation resolves its unit dependencies and
builds its native geometry. Use `context_units` to resolve one context
independently. Unselected records remain available in the exchange.

Within each faceted body, source points with exactly equal rational
coordinates share a native vertex and retain each source ID. Advanced
import preserves explicit vertex identity. Both paths validate the solid
under the native builder’s rules and retain authored uncertainties as metadata.

Run this example from the `hyperbrep-io` crate directory. The
[fixture] describes a box with
a through hole. The file fits in memory. For untrusted input, bound the
read itself before passing the bytes to `StepFile::read`.

```rust
use hyperbrep::{OperationContext, WorkBudget};
use hyperbrep_io::step::{ImportLimits, StepFile, StepReadOptions};

let input = std::fs::read("tests/fixtures/faceted-through-hole.step")?;
let file = StepFile::read(&input, &StepReadOptions::default())?;
let context = OperationContext::strict(WorkBudget {
    refinements: 10_000,
    promotions: 1_000,
});
let attempt = file.import_representation(502, &ImportLimits::default(), &context);
let imported = attempt.result??; // Solver exhaustion and mapping errors stay distinct.
assert_eq!(imported.bodies().len(), 1);
assert_eq!(imported.bodies()[0].model().counts().faces, 10);
assert!(imported.retained_entities().contains(&9503)); // Product remains in the source.
# Ok::<(), Box<dyn std::error::Error>>(())
```

Successful import certifies the selected native bodies within the declared
mapping domain. It does not establish complete EXPRESS/AP conformance or
original authoring fidelity. Native model archives and STEP syntax serialization
are separate operations.

## Write selected native geometry

`write_faceted` emits the supported planar faceted subset, including face holes
and multiple selected body occurrences. The report maps native topology to output
entities. Native face-local history and pcurves remain in the original archive.

```rust
use hyperbrep::{builder, OperationContext, Point3, Real, WorkBudget};
use hyperbrep_io::step::{StepBody, StepWriteOptions, write_faceted};

// Native exchange coordinates are metres. An eighth is exactly decimal-representable.
let eighth = (Real::one() / Real::from(8))?;
let bodies = builder::cuboid(Point3::origin(),
    Point3::new(eighth, Real::one(), Real::one()))?;
let input = StepBody { solid: bodies.bodies().next().unwrap(), name: "Block" };
let context = OperationContext::strict(WorkBudget { refinements: 0, promotions: 0 });
let options = StepWriteOptions::new("block.step", "2026-10-15T00:00:00");
let artifact = write_faceted(&[input], &options, &context).result??;
assert_eq!(artifact.bodies()[0].edge_uses().len(), 24);
assert!(artifact.text().contains("FACETED_BREP"));
# Ok::<(), Box<dyn std::error::Error>>(())
```

`write_advanced` retains the supported explicit edge identities, curve intervals
and analytic/spline carriers. The report includes source-to-output chart maps.

```rust
use hyperbrep::{builder, OperationContext, WorkBudget};
use hyperbrep_io::step::{StepBody, StepWriteOptions, write_advanced};
let native = builder::cylinder(5.into(), 7.into())?;
let context = OperationContext::strict(WorkBudget { refinements: 0, promotions: 0 });
let output = write_advanced(&[StepBody {
    solid: native.bodies().next().unwrap(), name: "Cylinder",
}], &StepWriteOptions::new("cylinder.step", "2026-10-16T00:00:00"), &context).result??;
assert!(output.text().contains("CYLINDRICAL_SURFACE"));
assert!(output.bodies()[0].edges().iter().any(|e| e.source.curve().circular_geometry().is_some()));
# Ok::<(), Box<dyn std::error::Error>>(())
```

Both writers can recover exact rational coordinates from symbolic expressions
when Hyperreal proves the value. The converted coordinates must have finite
decimal encodings. For example, one metre converts to `5000/127` inches and
fails with `NonTerminatingDecimal`. A missing rational proof gives
`NonRational`. Supply the unit scale itself as a positive, directly stored
ratio with a finite decimal encoding.

Unmaterialized selected vertices, unsupported carriers and cavity shells
fail the whole selection. The writers never round or drop them. Validating a
reimport does not certify the fidelity of an earlier demotion.

## Build and examples

Run these commands from the CSGRS monorepo root.

```sh
cargo test --locked -p hyperbrep-io --all-features
cargo run -p hyperbrep-io --example region_extrusion_step --release -- /tmp/region-step
```

The [region extrusion example] strokes a line with butt or round caps in
both directions, extrudes each region and reimports the solid for further
Boolean operations. It saves the STEP text and the revalidated native
archive for each case. The acceptance tests use the same [modeling code].
Other examples cover [faceted output], [advanced planar import],
[analytic export], [supplied pcurves], [tori] and [cones].

The [parser review] records dependency choices. The [performance notes]
describe measured costs and their scope. Extensions follow the stack
[admission protocol]. For earlier certification and migration records,
see the [historical README snapshot]. Consult the [mapping contract]
for current support.

[HyperBRep]: https://github.com/timschmidt/csgrs/blob/main/crates/hyperbrep/README.md
[mapping contract]: https://github.com/timschmidt/csgrs/blob/main/crates/hyperbrep-io/docs/STEP_MAPPING.md
[fixture]: https://github.com/timschmidt/csgrs/blob/main/crates/hyperbrep-io/tests/fixtures/faceted-through-hole.step
[region extrusion example]: https://github.com/timschmidt/csgrs/blob/main/crates/hyperbrep-io/examples/region_extrusion_step.rs
[modeling code]: https://github.com/timschmidt/csgrs/blob/main/crates/hyperbrep-io/tests/support/region_extrusion.rs
[faceted output]: https://github.com/timschmidt/csgrs/blob/main/crates/hyperbrep-io/examples/faceted_step.rs
[advanced planar import]: https://github.com/timschmidt/csgrs/blob/main/crates/hyperbrep-io/examples/advanced_step.rs
[analytic export]: https://github.com/timschmidt/csgrs/blob/main/crates/hyperbrep-io/examples/analytic_step.rs
[supplied pcurves]: https://github.com/timschmidt/csgrs/blob/main/crates/hyperbrep-io/examples/supplied_step.rs
[tori]: https://github.com/timschmidt/csgrs/blob/main/crates/hyperbrep-io/examples/torus_step.rs
[cones]: https://github.com/timschmidt/csgrs/blob/main/crates/hyperbrep-io/examples/cone_step.rs
[parser review]: https://github.com/timschmidt/csgrs/blob/main/crates/hyperbrep-io/docs/PARSER_REVIEW.md
[performance notes]: https://github.com/timschmidt/csgrs/blob/main/crates/hyperbrep-io/PERFORMANCE.md
[admission protocol]: https://github.com/timschmidt/csgrs/blob/main/docs/admission.md
[historical README snapshot]: https://github.com/timschmidt/csgrs/blob/main/crates/hyperbrep-io/docs/history/README-2026-11-09.md
