# Voxelis Bevy

`voxelis-bevy` contains interactive Bevy examples for Voxelis LOD selection and
greedy-mesh generation. The library target contains only package
documentation. Run the examples from `crates/hypervoxel`. On Linux the
default Bevy build needs the ALSA and udev development files.

```sh
cargo run -p voxelis-bevy --example lod --release --locked
cargo run -p voxelis-bevy --example greedy_meshing --release --locked
```

Both examples mesh a `VoxChunk` at a selected `Lod` and display the
result as a Bevy mesh asset with an orbit camera. Press Space to toggle
wireframe in either example. In `lod`, the slider selects the number of
levels to omit from a sphere stored at depth six. Level zero meshes 64
cells per side and level six uses the root material alone.
Interactive rendering requires a graphics-capable desktop environment. Both
examples request `environment_maps/pisa_specular_rgb9e5_zstd.ktx2` from
Bevy’s asset directory for the skybox.

In `greedy_meshing`, the left preview shows the naive mesh and the right
preview shows the greedy mesh of the same chunk. Depth selects 4 through 64
voxels per side. LOD coarsens both previews while the shape stays at full
resolution. Terrain has a scale control. The 3D OpenSimplex2 fixture has
offset, scale and threshold controls. **Reset Params** restores the selected
noise fixture’s defaults.

Triangle reduction is the percentage of naive triangles saved. It is negative
if the greedy mesh has more triangles and unavailable if the naive mesh is
empty. The six plane switches suppress exterior faces on the greedy mesh
only, so the reported reduction includes those faces. Mesh array time covers
CPU extraction. Bevy asset conversion is listed separately when detailed
timings are enabled.

## Features

- `memory_stats` enables Voxelis allocator statistics and is on by default.
- `tracy` enables Tracy instrumentation.
- `trace_greedy_timings` exposes greedy-meshing timing details.

## References

- Mikola Lysenko, [“Meshing in a Minecraft Game”](https://0fps.net/2012/06/30/meshing-in-a-minecraft-game/), 2012.
- [Bevy documentation](https://docs.rs/bevy/0.16).

See [Voxelis](../voxelis/README.md) for storage and mesh types and
[HyperVoxel](../README.md) for the exact-aware layer.

## Acknowledgements and license

This package is bundled from
[WildPixelGames/Voxelis](https://github.com/WildPixelGames/voxelis), created by
Artur Wyszyński and its contributors. It retains the upstream
[MIT](../LICENSE-MIT) OR [Apache-2.0](../LICENSE-APACHE) license.
