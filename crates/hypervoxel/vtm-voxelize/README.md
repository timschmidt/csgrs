# VTM Voxelize

`vtm-voxelize` samples an OBJ triangle mesh into a Voxelis model and writes the
result as `.vtm`.

```text
vtm-voxelize <max_depth> <chunk_size_in_m> <input.obj> <output.vtm>
```

Depth ranges from 0 through 6. The chunk edge length must be positive and finite.

```sh
cargo run -p vtm-voxelize --release -- 6 1.0 model.obj model.vtm
```

Supply exactly four arguments. The reader accepts UTF-8 OBJ text with finite
Cartesian vertices and triangular faces using signed position indices.
Texture or normal indices on faces are unsupported. The output file stem
becomes the VTM name and must fit in 255 UTF-8 bytes. Argument and input
errors leave an existing destination intact. Output errors are reported
and can leave partial files.

The CLI reserves a 16 GiB interner budget. Face scheduling, compression
and other temporary buffers consume additional memory. Unrepresentable
chunk indices and node exhaustion can still cause a panic. Voxelization uses
floating-point triangle/cube tests and produces sampled storage rather than an
exact source-geometry certificate. Enable `memory_stats` (default) for allocator
statistics or `tracy` for profiling.

## References

- Tomas Akenine-Möller, [“Fast 3D Triangle-Box Overlap Testing”](https://doi.org/10.1145/1198555.1198748), 2005.
- Viktor Kämpe, Erik Sintorn, and Ulf Assarsson, [“High Resolution Sparse Voxel DAGs”](https://doi.org/10.1145/2461912.2462024), 2013.

See [Voxelis Voxelize](../voxelis-voxelize/README.md) for the library workflow
and [HyperVoxel](../README.md) for exact-aware voxelization.

## Acknowledgements and license

This tool is bundled from
[WildPixelGames/Voxelis](https://github.com/WildPixelGames/voxelis), created by
Artur Wyszyński and its contributors. It retains the upstream
[MIT](../LICENSE-MIT) OR [Apache-2.0](../LICENSE-APACHE) license.
