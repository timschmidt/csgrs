# VTM Export

`vtm-export` converts a Voxelis `.vtm` model to a level-zero OBJ surface mesh.

```text
vtm-export <input.vtm> <output.obj>
```

Run it from the workspace. Supply exactly two paths.

```sh
cargo run -p vtm-export --release -- model.vtm model.obj
```

The tool checks the input before opening the OBJ destination. Invalid
models return an error and leave any existing output intact. The 1 GiB
budget covers interner nodes. Decoded bytes and model tables need
additional memory. There is no decoded byte limit. The output file stem
must be valid UTF-8 without carriage returns or line feeds because it
supplies one OBJ object record. Write failures return an error and can
leave partial output.

The OBJ mesh represents the sampled surface. Enable the `tracy` feature
for profiling.

## References

- Mikola Lysenko, [“Meshing in a Minecraft Game”](https://0fps.net/2012/06/30/meshing-in-a-minecraft-game/), 2012.
- [Wavefront OBJ file format](https://www.loc.gov/preservation/digital/formats/fdd/fdd000507.shtml), Library of Congress.

See [Voxelis](../voxelis/README.md) for VTM and mesh APIs and
[HyperVoxel](../README.md) for exact-aware handoffs and the Hyper ecosystem.

## Acknowledgements and license

This tool is bundled from
[WildPixelGames/Voxelis](https://github.com/WildPixelGames/voxelis), created by
Artur Wyszyński and its contributors. It retains the upstream
[MIT](../LICENSE-MIT) OR [Apache-2.0](../LICENSE-APACHE) license.
