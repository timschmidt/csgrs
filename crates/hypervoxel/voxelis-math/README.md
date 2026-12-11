# Voxelis Math

`voxelis-math` provides the floating-point intersection helpers used by the
legacy Voxelis OBJ voxelizer.

## API

- `sample_triangle_cube_overlap` is the legacy surface-occupancy rule. A box
  straddling the triangle plane can be marked anywhere inside the triangle’s
  coordinate bounds, including beyond its edges.
- `point_in_or_on_cube` provides tolerant AABB containment.
- `triangle_contains_projection` and `quad_contains_projection` test barycentric projection;
  callers must check coplanarity when using them independently.
- `edge_quad_intersection` intersects a segment with a planar quad; coplanar
  segments are not reported as intersections.

All inputs use `glam::DVec3`. These routines use explicit floating tolerances
and are suitable for sampled voxelization and previews, not proof-producing
topology. Use `hypervoxel` with `hyperlimit` predicates when exact or certified
classification is required.

```rust
use glam::DVec3;
use voxelis_math::sample_triangle_cube_overlap;

let triangle = (
    DVec3::new(0.0, 0.0, 0.5),
    DVec3::new(1.0, 0.0, 0.5),
    DVec3::new(0.0, 1.0, 0.5),
);
let cube = (DVec3::ZERO, DVec3::ONE);
assert!(sample_triangle_cube_overlap(triangle, cube));
```

## Development

```sh
cargo test -p voxelis-math --all-features --locked
cargo clippy -p voxelis-math --all-targets --all-features --locked -- -D warnings
```

## References

- Tomas Akenine-Möller, [“Fast 3D Triangle-Box Overlap Testing”](https://doi.org/10.1145/1198555.1198748), 2005.
- Philippe Guigue and Olivier Devillers, [“Fast and Robust Triangle-Triangle Overlap Test Using Orientation Predicates”](https://doi.org/10.1080/10867651.2003.10487580), 2003.

See [HyperVoxel](../README.md) for the exact-aware layer and the wider Hyper
ecosystem.

## Acknowledgements and license

This package is bundled from
[WildPixelGames/Voxelis](https://github.com/WildPixelGames/voxelis), created by
Artur Wyszyński and its contributors. It retains the upstream
[MIT](../LICENSE-MIT) OR [Apache-2.0](../LICENSE-APACHE) license.
