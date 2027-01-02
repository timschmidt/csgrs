# CSGRS fuzz targets

This unpublished `cargo-fuzz` package stress-tests CSGRS parsers, constructors,
transforms, region-to-solid grammar, Hypermesh/Hypercurve handoffs, and
export boundaries. It is a developer tool, not a library dependency.

## Run

Run the deterministic decoder, mesh sequence, profile, prism and export regressions
from the repository root with `cargo test --locked --manifest-path fuzz/Cargo.toml --lib`.
The unpublished library shares these checks with the fuzz binaries.

To read each harness's input domain and assertions, build the shared library
pages first so that links from the binaries resolve. From the repository
root, run both commands with the same target directory.

```sh
cargo doc --locked --manifest-path fuzz/Cargo.toml --lib --no-deps --document-private-items
cargo doc --locked --manifest-path fuzz/Cargo.toml --bins --no-deps --document-private-items
```

Explicit binary selection includes the targets that Cargo skips by default.
Each binary's crate page describes the [generated driver](driver.md) and
shows the exact input and return types of its runner. Check these when
replaying a short input or interpreting a corpus rejection. For a crate's
own fuzz package, use its manifest and add `--all-features` to include
feature-gated targets. Keep the output directories separate across packages
because some binaries share names.

Install the nightly fuzz driver and list targets as follows.

```sh
cargo install cargo-fuzz
cd fuzz
cargo fuzz list
```

Run one bounded campaign:

```sh
cargo fuzz run fuzz_mesh_boolean_pair -- -max_total_time=60
```

Reproduce a saved input with:

```sh
cargo fuzz run fuzz_mesh_boolean_pair path/to/artifact
```

## Target groups

- Grammar and topology (`fuzz_mesh_bytecode`,
  `fuzz_curve_polygon_triangulate`, `fuzz_mesh_boolean_pair`,
  `fuzz_curve_boolean_pair`)
- Formats (`fuzz_obj_import`, `fuzz_svg_import`, `fuzz_gerber_import`,
  `fuzz_dxf_import`, `fuzz_export_names`)
- Solid construction (`fuzz_mesh_primitive_catalog`,
  `fuzz_curve_shape_catalog`, `fuzz_curve_extrude_revolve_sweep`)
- Polygon-face admission including open surfaces
  (`fuzz_mesh_polyhedron_constructor`)
- Regularized revolution with possible boundary contacts
  (`fuzz_curve_revolve_solid`)
- Hypermesh integration and implicit geometry
  (`fuzz_mesh_hypermesh_adapter`, `fuzz_sdf_tpms`, `fuzz_metaballs_boundary`)
- Modeling support (`fuzz_transform_matrix`, `fuzz_part_blueprint`)

The curve catalog and curve Boolean drivers pass the native region to
finite export, triangulation and unit extrusion independently. Empty
regions must produce empty profiles and meshes, and zero extrusion height
must still fail. The modeling session keeps the weakest successful receipt.
Nonempty inputs can exceed the support of a consumer.

The three solid construction targets check for duplicate or degenerate
triangles and require closed edge pairing on nonempty solid meshes.
Polyhedron admission checks that successful results preserve all input
positions and have finite coordinates and valid indices. Regularized
revolution requires a certified nonempty mesh with unique nondegenerate
triangles and balanced oriented edge counts, allowing more than two
incident triangles. It probes winding along one ray when the ray misses
cap edges. These checks alone cannot establish the intended filled set.

The bytecode target stops at the end of its input or twelve live meshes.
A refused transform or Boolean consumes its operands and pushes nothing.
An empty success remains available for the next operation. The blueprint
target reads up to twelve complete six-byte records and ignores a short
tail. These limits do not bound total geometric work. Minimize a timeout
and replay it under the corresponding semantic or adversarial test before
classifying it as a correctness failure.

Keep crash artifacts private until their input provenance and licensing are
understood. Add minimized, license-clean regressions to ordinary tests when
possible. This package is `publish = false` and follows the CSGRS MIT license.
