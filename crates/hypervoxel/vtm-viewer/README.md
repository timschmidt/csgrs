# VTM Viewer

`vtm-viewer` is an interactive Bevy viewer for Voxelis `.vtm` models. It loads
a selected LOD, generates a greedy render mesh, and provides orbit-camera,
wireframe, lighting, and diagnostic controls.

```text
vtm-viewer <input.vtm> [chunk_size_in_m] [lod]
```

From the HyperVoxel workspace, run

```sh
cargo run -p vtm-viewer --release -- model.vtm 1.28 0
```

The viewer rejects missing input and extra arguments before opening the file.
It overrides the file’s chunk edge length with a positive finite
binary32 value, defaulting to `1.28` metres. LOD defaults to `0` (full
resolution). Offsets through `255` are accepted and stop coarsening at one
cell per chunk. Occupied chunks at negative and positive positions share
the same world frame. Adjacent occupied cells hide their common face.
The viewer draws the resulting surface with a single material.

Startup requests 4 GiB for interner nodes. The viewer checks the stored
edge length even when overriding it. Invalid files return an error before
the window opens. The decoded payload and model tables need additional
memory. The viewer does not cap the decoded byte count. At large coordinates,
binary32 mesh vertices can coincide even when their voxel addresses differ.

The viewer requires a graphics-capable desktop environment and its Bevy assets.
Use the original voxel model for geometric decisions. The mesh is a
binary32 preview. Features `memory_stats` and `tracy` enable storage statistics
and profiling.

## References

- [Bevy 0.16 documentation](https://docs.rs/bevy/0.16).
- Mikola Lysenko, [“Meshing in a Minecraft Game”](https://0fps.net/2012/06/30/meshing-in-a-minecraft-game/), 2012.

See [Voxelis](../voxelis/README.md) for model and greedy-mesh APIs and
[HyperVoxel](../README.md) for exact-aware preview contracts.

## Acknowledgements and license

This tool is bundled from
[WildPixelGames/Voxelis](https://github.com/WildPixelGames/voxelis), created by
Artur Wyszyński and its contributors. It retains the upstream
[MIT](../LICENSE-MIT) OR [Apache-2.0](../LICENSE-APACHE) license.
