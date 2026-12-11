# Voxelis Memory

`voxelis-memory` supplies fixed-capacity pool allocators used by the Voxelis
SVO-DAG interner.

## API

- `PoolAllocator<T>` owns its free list and reuses deallocated indices.
- `PoolAllocatorLite<T>` accepts a caller-managed free index, avoiding an
  internal free-list pointer.
- With `memory_stats`, either pool’s `stats()` reports live and retired
  slot counts, slot layout and reserved payload bytes.

```rust
use voxelis_memory::PoolAllocator;

let mut pool = PoolAllocator::new(16);
let index = pool.allocate(42_u32);
assert_eq!(*pool.get(index), 42);
pool.deallocate(index);
```

Both allocators reserve payload capacity at construction and panic on
exhaustion. A read, write or deallocation checks that the index currently
holds a value. The lightweight pool also checks each supplied reuse index.
A recycled index refers to its new occupant. The pools track retired indices
in an auxiliary bitmap that grows on first deallocation in a higher word.

Deallocate live values before dropping the pool when their destructors
matter. Deallocation makes the index available for reuse even if the value’s
destructor panics.

## Features

- `memory_stats` exposes `AllocatorStats`.
- `tracy` adds Tracy spans to the lightweight allocator.

## Development

```sh
cargo test -p voxelis-memory --all-features --locked
cargo clippy -p voxelis-memory --all-targets --all-features --locked -- -D warnings
```

## References

- [Rust `Layout` documentation](https://doc.rust-lang.org/std/alloc/struct.Layout.html) defines the size and alignment contract used for pool allocations.
- [The Rustonomicon: Allocating Memory](https://doc.rust-lang.org/nomicon/vec/vec-alloc.html) explains the raw-allocation invariants behind contiguous storage.

The allocator design supports [Voxelis](../voxelis/README.md). See
[HyperVoxel](../README.md) for the exact-aware voxel layer and wider Hyper
ecosystem.

## Acknowledgements and license

This package is bundled from
[WildPixelGames/Voxelis](https://github.com/WildPixelGames/voxelis), created by
Artur Wyszyński and its contributors. It retains the upstream
[MIT](LICENSE-MIT) OR [Apache-2.0](LICENSE-APACHE) license.
