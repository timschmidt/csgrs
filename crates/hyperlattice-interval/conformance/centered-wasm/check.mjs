// Exercise the complete status and endpoint protocol of the linked centered guest.
// The host uses signed BigInt arithmetic even for the i32 cases.
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { instantiate, stdFunctions } from "../../../hyperinterval/conformance/wasm-float/instantiate.mjs";

const module = await WebAssembly.compile(await readFile(process.argv[2]));
const preview = process.argv.includes("--wasi-p1");
let calls = 0;
for (let pass = 0; pass < 2; pass++) {
  const { exports } = await instantiate(module, preview, stdFunctions);
  // This manifest deliberately leaves Preview 1 IEEE arithmetic unqualified.
  assert.equal(exports.empty_unit_and_qualification(), Number(preview));
  for (const bits of [32, 64]) {
    const limit = 1n << BigInt(bits - 1);
    // Include valid endpoints equal to each error code and adjacent grid extremes.
    const values = [-limit, 1n - limit, -99n, -3n, -2n, -1n, 0n, 1n, 2n, 3n, 99n, limit - 2n, limit - 1n];
    if (pass) values.reverse();
    for (const c of values) {
      for (const r of values) {
        const args = bits === 32 ? [Number(c), Number(r)] : [c, r];
        // Matrix multiplication must also represent the other row. Negating
        // the minimum lower endpoint overflows even when row zero would fit.
        function check(name, lo, hi, row) {
          const overflow = lo < -limit || hi >= limit || (row !== undefined && lo === -limit);
          const status = r < 0n ? -1n : overflow ? -2n : 1n;
          const endpoints = row === 1 ? [-hi, -lo] : [lo, hi];
          const inputs = row === undefined ? args : [...args, row];
          for (const selector of [0, 1, 2]) {
            const expected = selector === 0 || status < 0n ? status : endpoints[selector - 1];
            assert.equal(exports[name](...inputs, selector), expected, `${name}(${inputs},${selector})`);
            calls++;
          }
        }
        check(`vector_i${bits}`, c - r, c + r);
        if (bits === 32) {
          check("matrix", c - r, c + r, 0);
          check("matrix", c - r, c + r, 1);
          // Signed shifts round down. The center and symmetric offsets
          // are rounded separately before their two bounds are added.
          const radius = (r + 1n) >> 1n;
          check("translated_half", (c >> 1n) - radius, ((c + 1n) >> 1n) + radius);
        }
      }
    }
  }
}
assert.equal(calls, 2 * 13 * 13 * 5 * 3);
console.log(JSON.stringify({ instances: 2, numeric_calls: calls, unqualified: preview }));
