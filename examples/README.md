# csgrs Examples

These examples are intentionally split by topic so each one can be read and run
without digging through a large demo binary.

## Geometry Examples

- `basic.rs`: minimal curve-region extrusion, mesh Boolean, manifold check, and STL
  export; this is synchronized with the root README.
- `basic_shapes.rs`: cube, sphere, cylinder, ellipsoid, and torus.
- `basic2d_shapes_and_offsetting.rs`: 2D curves and offset variants.
- `boolean_operations.rs`: union, difference, intersection, and xor.
- `transformations.rs`: translate, rotate, scale, mirror, and matrix transforms.
- `convex_hull.rs`: convex hull over a boolean model.
- `minkowski_sum.rs`: Minkowski sum for a rounded-cube style result.
- `extrude.rs`: extrude, vector extrude, revolve, sweep, and loft.
- `scalar_adapter.rs`: use the namespaced `f64` facade without changing exact
  core geometry.

## Utility Examples

- `adjacency_demo.rs`: mesh connectivity and smoothing.
- `multi_format_export.rs`: OBJ, PLY, AMF, GLTF, and related export checks.
- `readme_renders.rs`: pure-Rust software renderer for regenerating the PNG
  assets referenced by the README.

## Running

```bash
cargo run --example basic
cargo run --example basic_shapes
cargo run --example boolean_operations
cargo run --example extrude
cargo run --example scalar_adapter
cargo run --example readme_renders --features curve,image-io,truetype-text,hershey-text,metaballs,sdf,offset
```

Set `README_RENDER_TEXT_ONLY=1` to regenerate the two text images using the
same rendering path; `README_RENDER_OUTPUT_DIR` selects a review directory.

Most geometry examples write output under `stl/examples/`. The README render
generator writes PNG files under `docs/`. Check that every maintained example
still compiles with:

```bash
cargo check --examples
```
