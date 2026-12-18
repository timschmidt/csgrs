# Pinned CGAL EPECK Boolean adapter

This benchmark-only adapter consumes two exact triangular OFF files, runs CGAL
6.0.3 `Exact_predicates_exact_constructions_kernel`, and writes one JSON record
per repetition. Use a single triangular OFF mesh per file.
Counts and vertex indices must be nonnegative decimal integers. An edge
count of zero is allowed. The reader rejects trailing records and checks
for self-intersections before testing whether the mesh bounds a volume.
Use integers or exact `numerator/denominator` coordinates with nonzero
denominators. CGAL also reads decimal and exponent forms. Each coordinate
must occupy one complete token.

Each requested result reports validity, closure, structural validity and
mesh counts. For a valid, closed, structurally valid result, `volume_exact`
is a rational string. An empty result has exact volume zero. The
`volume_f64` display value can underflow to zero and is `null` for a
nonfinite projection. Both fields are `null` when the validity checks
fail. Inspect the flags even on a successful process exit. Input checks
and volume reporting run outside the timed interval but contribute to
process memory and elapsed time.

From `crates/hypermesh`, build the adapter and run the box regressions
with Python 3 and CTest.

```sh
cmake -S competitive/cgal-epeck \
  -B target/competitive/cgal-epeck \
  -DCMAKE_BUILD_TYPE=Release
cmake --build target/competitive/cgal-epeck --parallel
ctest --test-dir target/competitive/cgal-epeck --output-on-failure
```

Request eleven samples of all four Boolean outputs.

```sh
target/competitive/cgal-epeck/hypermesh_cgal_epeck \
  benchmarks/corpus/exact/overlapping-boxes-left.off \
  benchmarks/corpus/exact/overlapping-boxes-right.off \
  all 11 outside
```

Generated competitive fixtures use the Rust exact-OFF exporter so CGAL sees
the same rational value that Hyperreal imports from each binary64 coordinate,
including values whose shortest decimal spelling would not be the identical
rational:

```sh
cargo build --release --example export_cgal_exact_off
target/release/examples/export_cgal_exact_off \
  clipped_voxel_torus_65 /tmp/hypermesh-cgal
target/competitive/cgal-epeck/hypermesh_cgal_epeck \
  /tmp/hypermesh-cgal/clipped_voxel_torus_65-left.off \
  /tmp/hypermesh-cgal/clipped_voxel_torus_65-right.off \
  intersection 21 outside
```

The same exporter accepts `dense_coplanar_boxes_4`,
`dense_coplanar_boxes_16`, and `dense_coplanar_boxes_32`, whose opposite face
diagonals provide the fixed-coordinate-complexity coplanar scaling family.

It also accepts `sparse_multishell_tetrahedra_8`,
`sparse_multishell_tetrahedra_64`, and
`sparse_multishell_tetrahedra_512`. Each input mesh contains many disconnected
closed tetrahedral shells; corresponding shell pairs intersect and distinct
grid cells are exactly disjoint. This is the sparse component-scaling family.

It also accepts `wide_rational_boxes_64`, `wide_rational_boxes_512`, and
`wide_rational_boxes_2048`. Those inputs preserve one fixed topology while
growing the exact similarity numerator and denominator through 65, 513, and
2,049 bits; the exporter retains the exact rational rather than its binary64
approximation of one.

It also accepts `thin_dyadic_boxes_64`, `thin_dyadic_boxes_512`, and
`thin_dyadic_boxes_2048`. They retain one fixed 6,144-triangle topology under
the exact affine map `(x, y, z) -> (x + z, y, z / 2^shift)`, so the last member
has an exact nonzero thin coordinate even though its binary64 approximation is
zero.

The two numeric shift selectors also accept positive `u32` values between
the registered scales, subject to the generator's exact arithmetic limits.
Both output names include the shift. For example, `wide_rational_boxes_7`
writes `wide_rational_boxes_7-left.off` and `wide_rational_boxes_7-right.off`.
Older exports for unregistered shifts shared a family-only filename stem.

The exporter writes reduced `numerator/denominator` tokens from
`Real::exact_rational`; it does not round through a display approximation.

The operation is `union`, `intersection`, `difference`,
`reverse-difference`, `xor`, or `all`. The `xor` selection returns the two
directional differences separately. The `all` selection adds the union
and intersection. Use a positive decimal repetition count.
The final argument selects whether the
input copies required by CGAL's mutating API are made `inside` or `outside` the
timed interval. Authoritative reports include both modes and measure peak RSS by
running this executable in a fresh `/usr/bin/time -v` process.

CGAL is a competitive/development dependency only. It is not linked into
Hypermesh and is not a correctness oracle by itself.
