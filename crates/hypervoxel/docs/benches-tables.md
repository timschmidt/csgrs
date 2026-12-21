# Historical VoxTree timings

Each time is the middle estimate from the [archived intervals](benches-raw.md).
Ratios use the original units and are rounded to four significant digits.
See the [workload changes](benches.md#reproducing-the-workloads) before
comparing runs. These ratios describe the recorded work only.

## Writes

The last column divides direct time by batch time. Values above one
mean the batch row took less time. Preparing a reusable batch and
applying it are separate costs. The old random edits also differed
between paths.

| Operation | Side | Single | Batch | Single / batch |
| --- | ---: | ---: | ---: | ---: |
| `fill` | 8³ | 9.2114 ns | 10.461 ns | 0.8805 |
| `fill` | 16³ | 8.9194 ns | 10.429 ns | 0.8552 |
| `fill` | 32³ | 8.9841 ns | 10.604 ns | 0.8472 |
| `fill` | 64³ | 8.9338 ns | 10.305 ns | 0.8669 |
| `fill_then_set_single_voxel` | 8³ | 97.710 ns | 270.11 ns | 0.3617 |
| `fill_then_set_single_voxel` | 16³ | 125.20 ns | 532.89 ns | 0.2349 |
| `fill_then_set_single_voxel` | 32³ | 150.12 ns | 2.2058 µs | 0.06806 |
| `fill_then_set_single_voxel` | 64³ | 179.40 ns | 15.830 µs | 0.01133 |
| `set_single_voxel` | 8³ | 75.512 ns | 245.83 ns | 0.3072 |
| `set_single_voxel` | 16³ | 92.986 ns | 478.77 ns | 0.1942 |
| `set_single_voxel` | 32³ | 113.89 ns | 2.1902 µs | 0.052 |
| `set_single_voxel` | 64³ | 131.24 ns | 15.158 µs | 0.008658 |
| `set_uniform` | 8³ | 45.303 µs | 521.65 ns | 86.85 |
| `set_uniform` | 16³ | 501.05 µs | 2.9809 µs | 168.1 |
| `set_uniform` | 32³ | 5.1711 ms | 23.110 µs | 223.8 |
| `set_uniform` | 64³ | 48.137 ms | 191.93 µs | 250.8 |
| `set_uniform_half` | 8³ | 22.594 µs | 400.15 ns | 56.46 |
| `set_uniform_half` | 16³ | 251.19 µs | 1.9543 µs | 128.5 |
| `set_uniform_half` | 32³ | 2.6728 ms | 13.547 µs | 197.3 |
| `set_uniform_half` | 64³ | 25.078 ms | 116.11 µs | 216 |
| `set_sum` | 8³ | 55.270 µs | 3.3511 µs | 16.49 |
| `set_sum` | 16³ | 595.90 µs | 24.350 µs | 24.47 |
| `set_sum` | 32³ | 5.9210 ms | 194.18 µs | 30.49 |
| `set_sum` | 64³ | 52.862 ms | 1.5363 ms | 34.41 |
| `set_checkerboard` | 8³ | 23.187 µs | 2.0274 µs | 11.44 |
| `set_checkerboard` | 16³ | 246.27 µs | 14.095 µs | 17.47 |
| `set_checkerboard` | 32³ | 2.5244 ms | 116.68 µs | 21.64 |
| `set_checkerboard` | 64³ | 24.263 ms | 937.43 µs | 25.88 |
| `set_sparse_fill` | 8³ | 602.26 ns | 456.16 ns | 1.32 |
| `set_sparse_fill` | 16³ | 6.4828 µs | 2.3368 µs | 2.774 |
| `set_sparse_fill` | 32³ | 65.988 µs | 16.889 µs | 3.907 |
| `set_sparse_fill` | 64³ | 651.14 µs | 148.79 µs | 4.376 |
| `set_gradient_fill` | 8³ | 48.194 µs | 3.3582 µs | 14.35 |
| `set_gradient_fill` | 16³ | 544.38 µs | 25.736 µs | 21.15 |
| `set_gradient_fill` | 32³ | 5.4522 ms | 208.93 µs | 26.1 |
| `set_gradient_fill` | 64³ | 51.222 ms | 1.7050 ms | 30.04 |
| `set_hollow_cube` | 8³ | 27.540 µs | 2.5514 µs | 10.79 |
| `set_hollow_cube` | 16³ | 166.74 µs | 11.272 µs | 14.79 |
| `set_hollow_cube` | 32³ | 979.59 µs | 49.305 µs | 19.87 |
| `set_hollow_cube` | 64³ | 4.9827 ms | 221.58 µs | 22.49 |
| `set_diagonal` | 8³ | 862.10 ns | 342.05 ns | 2.52 |
| `set_diagonal` | 16³ | 3.3581 µs | 710.51 ns | 4.726 |
| `set_diagonal` | 32³ | 17.597 µs | 2.6788 µs | 6.569 |
| `set_diagonal` | 64³ | 97.125 µs | 19.850 µs | 4.893 |
| `set_sphere` | 8³ | 24.082 µs | 1.6933 µs | 14.22 |
| `set_sphere` | 16³ | 267.03 µs | 8.0969 µs | 32.98 |
| `set_sphere` | 32³ | 2.9945 ms | 42.877 µs | 69.84 |
| `set_sphere` | 64³ | 27.448 ms | 252.59 µs | 108.7 |
| `set_terrain_surface_only` | 8³ | 7.3887 µs | 706.21 ns | 10.46 |
| `set_terrain_surface_only` | 16³ | 37.146 µs | 2.4150 µs | 15.38 |
| `set_terrain_surface_only` | 32³ | 181.04 µs | 10.888 µs | 16.63 |
| `set_terrain_surface_only` | 64³ | 867.21 µs | 61.487 µs | 14.1 |
| `set_terrain_surface_and_below` | 8³ | 30.227 µs | 918.53 ns | 32.91 |
| `set_terrain_surface_and_below` | 16³ | 290.61 µs | 3.9156 µs | 74.22 |
| `set_terrain_surface_and_below` | 32³ | 2.9005 ms | 21.918 µs | 132.3 |
| `set_terrain_surface_and_below` | 64³ | 26.574 ms | 141.87 µs | 187.3 |
| `set_random_position_same_value` | 8³ | 16.172 ns | 238.42 ns | 0.06783 |
| `set_random_position_same_value` | 16³ | 16.496 ns | 642.81 ns | 0.02566 |
| `set_random_position_same_value` | 32³ | 18.528 ns | 3.7423 µs | 0.004951 |
| `set_random_position_same_value` | 64³ | 49.631 ns | 30.941 µs | 0.001604 |
| `set_random_position_and_value` | 8³ | 160.69 ns | 351.91 ns | 0.4566 |
| `set_random_position_and_value` | 16³ | 212.19 ns | 647.84 ns | 0.3275 |
| `set_random_position_and_value` | 32³ | 329.21 ns | 2.4064 µs | 0.1368 |
| `set_random_position_and_value` | 64³ | 407.88 ns | 27.508 µs | 0.01483 |

## Batch scaling and material patterns

The first ratio compares batch times at two grid sizes. Increasing
the side from 8 to 64 multiplies the cell count by 512. The second
ratio compares each 32³ batch with the 32³ uniform edit loop.
Timing alone cannot establish node sharing or asymptotic complexity.

| Operation | 64³ / 8³ | 32³ / uniform |
| --- | ---: | ---: |
| `fill` | 0.9851 | 0.0004588 |
| `fill_then_set_single_voxel` | 58.61 | 0.09545 |
| `set_single_voxel` | 61.66 | 0.09477 |
| `set_uniform` | 367.9 | 1 |
| `set_uniform_half` | 290.2 | 0.5862 |
| `set_sum` | 458.4 | 8.402 |
| `set_checkerboard` | 462.4 | 5.049 |
| `set_sparse_fill` | 326.2 | 0.7308 |
| `set_gradient_fill` | 507.7 | 9.041 |
| `set_hollow_cube` | 86.85 | 2.133 |
| `set_diagonal` | 58.03 | 0.1159 |
| `set_sphere` | 149.2 | 1.855 |
| `set_terrain_surface_only` | 87.07 | 0.4711 |
| `set_terrain_surface_and_below` | 154.5 | 0.9484 |
| `set_random_position_same_value` | 129.8 | 0.1619 |
| `set_random_position_and_value` | 78.17 | 0.1041 |

## Reads and clears

| Operation | 8³ | 16³ | 32³ | 64³ | 64³ / 8³ |
| --- | ---: | ---: | ---: | ---: | ---: |
| `get_empty` | 676.16 ns | 5.3826 µs | 42.426 µs | 349.15 µs | 516.4 |
| `get_sphere_uniform` | 1.8196 µs | 16.441 µs | 141.74 µs | 1.2089 ms | 664.4 |
| `get_sphere_sum` | 2.0475 µs | 17.498 µs | 169.48 µs | 1.4016 ms | 684.5 |
| `get_full_uniform` | 747.82 ns | 6.0876 µs | 47.381 µs | 394.57 µs | 527.6 |
| `get_full_sum` | 2.3486 µs | 20.634 µs | 183.60 µs | 1.6531 ms | 703.9 |
| `clear_empty` | 274.14 ps | 273.25 ps | 273.31 ps | 276.43 ps | 1.008 |
| `clear_sphere` | 1.6512 µs | 7.6197 µs | 39.299 µs | 229.80 µs | 139.2 |
| `clear_filled` | 13.700 ns | 13.831 ns | 13.536 ns | 13.523 ns | 0.9871 |

## Operations without a size label

- `create` took 543.23 ps.
- `is_empty_empty` took 272.60 ps.
- `is_empty_not_empty` took 279.91 ps.

## Level of detail

For each original grid, divide the full-resolution time by the time
at the indicated level. Coarser levels produce different outputs.
Each step divides the dense cell count by eight. The number of
mesh faces and elapsed time need not follow that ratio.

### `to_vec_empty`

| Side | LOD | Time | LOD 0 / time |
| ---: | ---: | ---: | ---: |
| 8³ | 0 | 31.804 ns | 1 |
| 8³ | 1 | 13.880 ns | 2.291 |
| 8³ | 2 | 13.798 ns | 2.305 |
| 16³ | 0 | 236.58 ns | 1 |
| 16³ | 1 | 32.107 ns | 7.368 |
| 16³ | 2 | 14.242 ns | 16.61 |
| 16³ | 3 | 13.916 ns | 17 |
| 32³ | 0 | 887.50 ns | 1 |
| 32³ | 1 | 231.34 ns | 3.836 |
| 32³ | 2 | 31.227 ns | 28.42 |
| 32³ | 3 | 13.784 ns | 64.39 |
| 32³ | 4 | 13.965 ns | 63.55 |
| 64³ | 0 | 4.7132 µs | 1 |
| 64³ | 1 | 841.57 ns | 5.6 |
| 64³ | 2 | 226.17 ns | 20.84 |
| 64³ | 3 | 31.354 ns | 150.3 |
| 64³ | 4 | 13.837 ns | 340.6 |
| 64³ | 5 | 13.701 ns | 344 |

### `to_vec_sphere`

| Side | LOD | Time | LOD 0 / time |
| ---: | ---: | ---: | ---: |
| 8³ | 0 | 1.5449 µs | 1 |
| 8³ | 1 | 205.17 ns | 7.53 |
| 8³ | 2 | 31.224 ns | 49.48 |
| 16³ | 0 | 14.385 µs | 1 |
| 16³ | 1 | 1.8906 µs | 7.609 |
| 16³ | 2 | 200.52 ns | 71.74 |
| 16³ | 3 | 31.240 ns | 460.5 |
| 32³ | 0 | 125.59 µs | 1 |
| 32³ | 1 | 15.736 µs | 7.981 |
| 32³ | 2 | 2.0079 µs | 62.55 |
| 32³ | 3 | 199.13 ns | 630.7 |
| 32³ | 4 | 30.408 ns | 4130 |
| 64³ | 0 | 1.0788 ms | 1 |
| 64³ | 1 | 133.29 µs | 8.094 |
| 64³ | 2 | 15.761 µs | 68.45 |
| 64³ | 3 | 2.0253 µs | 532.7 |
| 64³ | 4 | 202.90 ns | 5317 |
| 64³ | 5 | 30.814 ns | 35010 |

### `to_vec_uniform`

| Side | LOD | Time | LOD 0 / time |
| ---: | ---: | ---: | ---: |
| 8³ | 0 | 31.765 ns | 1 |
| 8³ | 1 | 19.363 ns | 1.64 |
| 8³ | 2 | 14.999 ns | 2.118 |
| 16³ | 0 | 234.31 ns | 1 |
| 16³ | 1 | 31.832 ns | 7.361 |
| 16³ | 2 | 19.169 ns | 12.22 |
| 16³ | 3 | 15.134 ns | 15.48 |
| 32³ | 0 | 2.0777 µs | 1 |
| 32³ | 1 | 246.77 ns | 8.42 |
| 32³ | 2 | 32.112 ns | 64.7 |
| 32³ | 3 | 19.350 ns | 107.4 |
| 32³ | 4 | 15.205 ns | 136.6 |
| 64³ | 0 | 12.492 µs | 1 |
| 64³ | 1 | 2.0717 µs | 6.03 |
| 64³ | 2 | 226.32 ns | 55.2 |
| 64³ | 3 | 31.756 ns | 393.4 |
| 64³ | 4 | 19.146 ns | 652.5 |
| 64³ | 5 | 15.000 ns | 832.8 |

### `to_vec_sum`

| Side | LOD | Time | LOD 0 / time |
| ---: | ---: | ---: | ---: |
| 8³ | 0 | 2.1787 µs | 1 |
| 8³ | 1 | 199.62 ns | 10.91 |
| 8³ | 2 | 30.982 ns | 70.32 |
| 16³ | 0 | 18.824 µs | 1 |
| 16³ | 1 | 2.1869 µs | 8.608 |
| 16³ | 2 | 199.85 ns | 94.19 |
| 16³ | 3 | 31.123 ns | 604.8 |
| 32³ | 0 | 167.65 µs | 1 |
| 32³ | 1 | 19.466 µs | 8.612 |
| 32³ | 2 | 2.2516 µs | 74.46 |
| 32³ | 3 | 207.45 ns | 808.1 |
| 32³ | 4 | 31.063 ns | 5397 |
| 64³ | 0 | 1.4870 ms | 1 |
| 64³ | 1 | 168.77 µs | 8.811 |
| 64³ | 2 | 19.116 µs | 77.79 |
| 64³ | 3 | 2.2283 µs | 667.3 |
| 64³ | 4 | 202.31 ns | 7350 |
| 64³ | 5 | 31.806 ns | 46750 |

### `to_vec_terrain`

| Side | LOD | Time | LOD 0 / time |
| ---: | ---: | ---: | ---: |
| 8³ | 0 | 902.47 ns | 1 |
| 8³ | 1 | 147.23 ns | 6.13 |
| 8³ | 2 | 31.124 ns | 29 |
| 16³ | 0 | 6.6584 µs | 1 |
| 16³ | 1 | 910.50 ns | 7.313 |
| 16³ | 2 | 148.26 ns | 44.91 |
| 16³ | 3 | 31.214 ns | 213.3 |
| 32³ | 0 | 51.928 µs | 1 |
| 32³ | 1 | 6.6426 µs | 7.817 |
| 32³ | 2 | 901.15 ns | 57.62 |
| 32³ | 3 | 149.05 ns | 348.4 |
| 32³ | 4 | 31.154 ns | 1667 |
| 64³ | 0 | 408.04 µs | 1 |
| 64³ | 1 | 51.036 µs | 7.995 |
| 64³ | 2 | 6.6438 µs | 61.42 |
| 64³ | 3 | 914.14 ns | 446.4 |
| 64³ | 4 | 147.65 ns | 2764 |
| 64³ | 5 | 31.348 ns | 13020 |

### `naive_mesh_sphere`

| Side | LOD | Time | LOD 0 / time |
| ---: | ---: | ---: | ---: |
| 8³ | 0 | 3.1009 µs | 1 |
| 8³ | 1 | 548.43 ns | 5.654 |
| 8³ | 2 | 127.36 ns | 24.35 |
| 16³ | 0 | 22.595 µs | 1 |
| 16³ | 1 | 3.4666 µs | 6.518 |
| 16³ | 2 | 539.66 ns | 41.87 |
| 16³ | 3 | 128.45 ns | 175.9 |
| 32³ | 0 | 186.47 µs | 1 |
| 32³ | 1 | 24.635 µs | 7.569 |
| 32³ | 2 | 3.6823 µs | 50.64 |
| 32³ | 3 | 522.68 ns | 356.8 |
| 32³ | 4 | 129.27 ns | 1442 |
| 64³ | 0 | 1.4491 ms | 1 |
| 64³ | 1 | 185.83 µs | 7.798 |
| 64³ | 2 | 25.070 µs | 57.8 |
| 64³ | 3 | 3.6993 µs | 391.7 |
| 64³ | 4 | 522.37 ns | 2774 |
| 64³ | 5 | 128.98 ns | 11240 |

### `naive_mesh_terrain`

| Side | LOD | Time | LOD 0 / time |
| ---: | ---: | ---: | ---: |
| 8³ | 0 | 1.8481 µs | 1 |
| 8³ | 1 | 390.81 ns | 4.729 |
| 8³ | 2 | 98.786 ns | 18.71 |
| 16³ | 0 | 10.497 µs | 1 |
| 16³ | 1 | 1.8034 µs | 5.821 |
| 16³ | 2 | 392.26 ns | 26.76 |
| 16³ | 3 | 98.643 ns | 106.4 |
| 32³ | 0 | 71.352 µs | 1 |
| 32³ | 1 | 10.391 µs | 6.867 |
| 32³ | 2 | 1.7879 µs | 39.91 |
| 32³ | 3 | 388.50 ns | 183.7 |
| 32³ | 4 | 98.435 ns | 724.9 |
| 64³ | 0 | 529.72 µs | 1 |
| 64³ | 1 | 73.365 µs | 7.22 |
| 64³ | 2 | 10.496 µs | 50.47 |
| 64³ | 3 | 1.7894 µs | 296 |
| 64³ | 4 | 362.37 ns | 1462 |
| 64³ | 5 | 74.623 ns | 7099 |
