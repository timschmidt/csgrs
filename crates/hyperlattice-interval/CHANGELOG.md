# Changelog

## 0.1.0 (unreleased)

- Add exact closed dyadic box bisection and outward grid transport, preserving
  empty/unit products, typed boundaries and shared scalar budgets. Cartesian
  bisection uses the scalar midpoint partition directly and charges the other
  coordinates once per child.

- Add exact translated parameter boxes for authored center/radius vectors,
  with affine composition, offset restrictions and validated native replay.

- Add independently authored center/radius vector and matrix definitions,
  retaining exact components through projection overflow and validated replay.

- Add identity subtraction and one/infinity contraction margins, returning
  interval evidence with shared scalar accounting for Krawczyk arithmetic.

- Add retained midpoint/radius vector and matrix decompositions, exact ownership
  reconstruction, explicit numerical enclosures and validated source replay.

- Add exact box widths and deterministic widest-axis selection, preserving full
  fixed-point distances and retained IEEE differences with shared dyadic budgets.

- Add vector/matrix one and infinity norm ranges, logarithmic matrix measures
  and row/column diagonal-dominance margins using shared scalar accounting.

- Add bounded runtime affine chains, preserving exact maps and parameter-space
  restrictions through further operations and checked capacity-independent replay.

- Retain exact affine images and shared parameters through subsequent maps,
  parameter-space restrictions and validated replay. Enclosure queries compose
  maps before evaluating the source box and share scalar resource accounting.

- Add Cartesian interval vectors, matrices and boxes with checked scalar
  arithmetic, canonical empties, linear enclosures and validated serde.
- Supply an allocation-free Rust 1.88 dependency path while preserving
  Hyperlattice's existing Hyperreal API.
