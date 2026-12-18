// Check the actual argument stream independently of the driver's loop bounds.
// Each instance has 2,051 inputs and each input has 42 calls. Only the input
// order reverses. Check raw arguments before WebAssembly coerces them to i32.
import assert from "node:assert/strict";

const first = ["affine_correlation_probe", "interval_affine_probe"];
const last = ["interval_norm_probe", "interval_width_probe", "midpoint_radius_probe", "contraction_probe"];

export function checkCall(index, pass, input, name, args) {
  const row = Math.floor(index / 42);
  assert.equal(pass, Math.floor(row / 2051), "unexpected instance");
  const offset = row % 2051;
  const position = pass === 0 ? offset : 2050 - offset;
  const expected = position === 0 ? -(2 ** 31) : position === 2050 ? 2 ** 31 - 1 : position - 1025;
  assert.equal(input, expected, "unexpected fixed-lattice input");

  const slot = index % 42;
  if (slot < 2 || slot >= 38) {
    assert.equal(name, slot < 2 ? first[slot] : last[slot - 38]);
    assert.equal(args.length, 0);
  } else {
    assert.equal(name, "affine_chain_probe");
    assert.equal(args.length, 1);
    assert.equal(args[0], slot === 37 ? 2 ** 32 - 1 : slot === 36 ? 255 : slot - 2, "unexpected depth");
  }
}

export function checkCompletion(calls, memoryBytes) {
  assert.equal(calls, 2 * 2051 * 42, "incomplete fixed-lattice schedule");
  assert.equal(memoryBytes.length, 2);
}
